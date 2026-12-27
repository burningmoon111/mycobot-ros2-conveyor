# myCobot 280 · 传送带连续抓取与码放

**ROS 2 Jazzy / Gazebo Harmonic / Python / ros2_control**

Predictive pick-and-place on a moving conveyor. The gripper closes using estimated time to arrival, while the next block keeps moving.

<img src="gazebo.png" align="right" width="225" alt="Gazebo 仿真中的机械臂、传送带与侧方托盘">

### 方块还在移动，夹爪什么时候闭合？

控制程序从 Gazebo 获取带仿真时间戳的方块位姿，用最近五帧中首尾两帧估计速度。机械臂提前到达抓取位。当预计到达时间降到 **0.30 秒**，程序发出合爪指令。按 8.5 mm/s 的带速，提前量约为 **2.55 mm**。

程序用 URDF 关节链和带关节限位的非线性最小二乘法求解逆运动学。夹爪通过接触与摩擦提起方块，机械臂旋转到侧方托盘上方，再下降释放。搬运期间，程序还会检查下一块方块是否继续随传送带移动。

### 一次完整仿真记录

| 方块 | 发出合爪指令时的 y | 落盘中心 (x, y) | 平面误差 |
|---|---:|---:|---:|
| 红 | −2.5 mm | (104, 195) mm | 3 mm |
| 黄 | −2.5 mm | (42, 218) mm | 3 mm |
| 蓝 | −2.5 mm | (−24, 219) mm | 2 mm |

[查看原始日志](continuous-test.log) · [控制程序](sort_line.py) · [仿真场景](sorting.sdf)

<br clear="right">

这次运行记录了 202 个稳态带速区间。三个落点的误差按日志精度显示。数据来自单次仿真，无法据此推断重复成功率或实机精度。方块身份和位姿来自仿真器，放置顺序预先设定，未使用相机识别。

## 离线检查

在仓库目录中安装 NumPy 和 SciPy 后运行以下命令，检查场景模型、抓取和抬升姿态的逆解，以及记录的落点和带速。该检查不会启动 Gazebo。

~~~bash
python3 verify.py
~~~

## 运行仿真

原实验环境为 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。请使用独立的仿真工作区，确保已安装 ROS 2 Desktop、Gazebo Harmonic、colcon 和已初始化的 rosdep。脚本会向控制器发送运动指令，请与真实机器人隔离。

~~~bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/mycobot_ws/src
cd ~/mycobot_ws
git clone https://github.com/burningmoon111/mycobot-ros2-conveyor.git
git clone -b jazzy https://github.com/automaticaddison/mycobot_ros2.git src/mycobot_ros2
git -C src/mycobot_ros2 checkout a75c80dfbf60952b79093e026fa5a978fbe02e01
sudo apt install python3-numpy python3-scipy ros-jazzy-gz-transport-vendor ros-jazzy-gz-msgs-vendor ros-jazzy-ros-gz ros-jazzy-gz-ros2-control
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to mycobot_description mycobot_gazebo mycobot_moveit_config
~~~

在三个终端分别进入 ~/mycobot_ws/mycobot-ros2-conveyor，按顺序运行以下命令。第二个终端仅用于查看画面。等机械臂和夹爪控制器激活后，再启动第三个终端的抓取程序。

~~~bash
# 终端 1 · 物理仿真和控制器
./sort.sh server
# 终端 2 · Gazebo 可视化
./sort.sh gui
# 终端 3 · 连续送料、抓取、落盘与验收
./sort.sh run
~~~

启动器会依据模板在上游工作区的源码和安装目录生成或覆盖 ros2_controllers.yaml。使用默认的独立安装布局，保留仓库与 src、install 同级。实验通过后，终端会打印 PASS 和三块方块的落盘记录。

## 来源与复现范围

机械臂模型、控制器配置和启动文件基于 Automatic Addison 的 [mycobot_ros2](https://github.com/automaticaddison/mycobot_ros2/tree/a75c80dfbf60952b79093e026fa5a978fbe02e01)。派生的 robot.urdf、headless.launch.py 和 robot_state_publisher.launch.py 保留[上游 BSD 3-Clause 许可](LICENSE.mycobot_ros2)。

项目使用 Codex 辅助搭建场景、编写和调试控制脚本。整理仓库时提取了运动学模块，并改用相对工作区定位。截图和日志来自原 Ubuntu 仿真，整理后的版本已完成离线验证，尚未在全新 ROS 2 环境中端到端复跑。
