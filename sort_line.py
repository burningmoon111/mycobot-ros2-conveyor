"""Continuous three-block pickup and side-tray placement in Gazebo."""
import math
import subprocess
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from action_msgs.msg import GoalStatus
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.double_pb2 import Double
from kinematics import forward, solve, names

# Calibrated downward-facing grasp posture for the myCobot adaptive gripper.
REFERENCE = np.array([-1.29163926, -.59111019, -1.62354645, .64386018, 0, -1.29163925])
BLOCKS = [('coral', 1.09), ('gold', 1.39), ('blue', 1.69)]


BELT_SPEED = 0.0085  # m/s throughout the three-piece run


def elevated(height):
    xyz, rotation = forward(REFERENCE)
    result = solve(xyz + [0, 0, height], rotation, [REFERENCE])
    if result is None:
        raise RuntimeError('Requested posture is outside the workspace')
    return result


def run():
    rclpy.init()
    robot = rclpy.create_node('mycobot_sort_line')
    arm = ActionClient(robot, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    gripper = ActionClient(robot, GripperCommand, '/gripper_action_controller/gripper_cmd')
    sim = Node()
    drive = sim.advertise('/sorting/belt_speed', Double)
    samples = {name: deque(maxlen=20) for name, _ in BLOCKS}

    belt_history = []
    recording = False
    belt_y = deque(maxlen=1)

    def observe(message):
        stamp = message.header.stamp
        for p in message.pose:
            if p.name == 'belt_surface':
                belt_y.append(p.position.y)
                if recording:
                    t = stamp.sec + stamp.nsec * 1e-9
                    if not belt_history or t - belt_history[-1][0] >= 0.25:
                        belt_history.append((t, p.position.y))
            if p.name in samples:
                samples[p.name].append((stamp.sec + stamp.nsec * 1e-9, p.position.x, p.position.y, p.position.z))

    sim.subscribe(Pose_V, '/world/default/dynamic_pose/info', observe)

    def feed(speed):
        cmd = Double()
        cmd.data = speed
        drive.publish(cmd)

    def action(client, goal, allow_stall=False):
        if not client.wait_for_server(timeout_sec=15):
            raise RuntimeError('Controller unavailable')
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(robot, sent, timeout_sec=20)
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError('Goal rejected')
        handle = sent.result()
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(robot, result, timeout_sec=150)
        if not result.done():
            handle.cancel_goal_async()
            raise RuntimeError('Motion timed out')
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED and not (allow_stall and response.result.stalled):
            raise RuntimeError(f'Motion failed: {response.result}')

    def move(joints, sec=2):
        msg = FollowJointTrajectory.Goal()
        msg.trajectory.joint_names = names
        point = JointTrajectoryPoint()
        point.positions = joints.tolist()
        point.time_from_start = Duration(sec=sec)
        msg.trajectory.points = [point]
        action(arm, msg)

    def grip(position):
        msg = GripperCommand.Goal()
        msg.command.position = position
        msg.command.max_effort = 5.0
        action(gripper, msg, allow_stall=position < 0)

    def arrange():
        poses = []
        poses += [(name, -.045-i*.15, .0295) for i, (name, _) in enumerate(BLOCKS)]
        request = ' '.join(f'pose: {{name: "{name}" position: {{x: .22 y: {y} z: {z}}} orientation: {{w: 1}}}}' for name,y,z in poses)
        cmd = ['gz','service','-s','/world/default/set_pose_vector','--reqtype','gz.msgs.Pose_V',
               '--reptype','gz.msgs.Boolean','--timeout','10000','--req',request]
        reply = subprocess.run(cmd, capture_output=True, text=True, check=True, timeout=30)
        if 'data: true' not in reply.stdout:
            raise RuntimeError(f'Could not reset the sorting line: {reply.stdout}')

    def intercept(name):
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            recent = list(samples[name])
            if len(recent) >= 5:
                t, x, y, z = recent[-1]
                dt = t-recent[-5][0]
                velocity = (y-recent[-5][2])/dt if dt > 0 else 0
                if y > .008:
                    raise RuntimeError(f'{name} passed the pickup window')
                if velocity > BELT_SPEED * .5 and -y/velocity <= .30:
                    print(f'{name} intercept y={y:.4f} speed={velocity:.3f}')
                    return
            time.sleep(.008)
        raise RuntimeError(f'{name} did not enter pickup zone: {list(samples[name])[-1:]}')

    def verify(name, angle):
        _, x, y, z = samples[name][-1]
        distance = math.hypot(x-.22*math.cos(angle), y-.22*math.sin(angle))
        print(f'{name} released at x={x:.3f} y={y:.3f} z={z:.3f}, slot error={distance:.3f}')
        if distance > .035 or not .018 < z < .033:
            raise RuntimeError(f'{name} is outside its tray slot')

    up = elevated(.10)
    down = elevated(.014)
    place = elevated(.014)
    try:
        feed(0)
        grip(0.)
        move(up, 3)
        # Return the indexed belt to its mechanical home before loading the batch.
        feed(-.24)
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            if belt_y and belt_y[0] <= -.2899:
                break
            time.sleep(.02)
        else:
            raise RuntimeError('Belt did not return home')
        feed(0.)
        arrange()
        recording = True
        feed(BELT_SPEED)
        for index, (name, angle) in enumerate(BLOCKS):
            print(f'Waiting for {name} on the running belt')
            move(down)
            intercept(name)
            grip(-.50)
            following = BLOCKS[index+1][0] if index+1 < len(BLOCKS) else None
            start = samples[following][-1] if following else None
            move(up)
            if samples[name][-1][3] < .065:
                raise RuntimeError(f'{name} failed lift: {samples[name][-1]}')
            turned = up.copy()
            turned[0] += angle
            drop = place.copy()
            drop[0] += angle
            move(turned)
            move(drop)
            grip(0.)
            move(turned)
            verify(name, angle)
            if following:
                end = samples[following][-1]
                distance = end[2] - start[2]
                elapsed = end[0] - start[0]
                print(f'{following} advanced {distance:.4f} m in {elapsed:.3f} sim seconds during transfer')
                if elapsed <= 0 or abs(distance / elapsed - BELT_SPEED) > .001:
                    raise RuntimeError('Queued block did not travel at belt speed')
            move(up)
        for name, angle in BLOCKS:
            verify(name, angle)
        recording = False
        # Exclude the first sampling interval, which includes acceleration from rest.
        trace = list(belt_history)[1:]
        speeds = [(y2-y1)/(t2-t1) for (t1,y1),(t2,y2) in zip(trace,trace[1:])]
        print(f'Belt speed range: {min(speeds):.5f}..{max(speeds):.5f} m/s ({len(speeds)} intervals)')
        if any(abs(v-BELT_SPEED) > .001 for v in speeds):
            raise RuntimeError('Belt speed outside tolerance')
        print('PASS: continuous feed and three verified tray placements.')
    finally:
        recording = False
        feed(0)
        sim.unsubscribe('/world/default/dynamic_pose/info')
        robot.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    run()
