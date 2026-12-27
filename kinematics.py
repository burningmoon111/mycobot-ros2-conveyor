from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

root = ET.parse(Path(__file__).with_name('robot.urdf')).getroot()
by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
chain = []
link = 'link6_flange'
while link != 'base_link':
    joint = by_child[link]
    origin = joint.find('origin')
    xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
    rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
    axis = joint.find('axis')
    chain.insert(0, (joint, xyz, Rotation.from_euler('xyz', rpy),
                    None if axis is None else np.fromstring(axis.get('xyz'), sep=' ')))
    link = joint.find('parent').get('link')
joints = [j for j, _, _, axis in chain if j.get('type') == 'revolute']
names = [j.get('name') for j in joints]
limits = [[float(j.find('limit').get(key)) for j in joints] for key in ('lower', 'upper')]

def forward(angles):
    pos = np.zeros(3)
    rot = Rotation.identity()
    values = iter(angles)
    for joint, xyz, origin, axis in chain:
        pos += rot.apply(xyz)
        rot *= origin
        if joint.get('type') == 'revolute':
            rot *= Rotation.from_rotvec(next(values) * axis)
    return pos, rot

def solve(target, orientation, guesses):
    def residual(angles):
        pos, rot = forward(angles)
        return np.r_[pos - target, 0.12 * (orientation.inv() * rot).as_rotvec()]
    for guess in guesses:
        result = least_squares(residual, guess, bounds=limits, max_nfev=100)
        if np.linalg.norm(result.fun) < 0.0005:
            return result.x
    return None
