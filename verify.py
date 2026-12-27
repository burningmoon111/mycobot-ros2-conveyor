"""Offline checks for the scene, target poses and recorded trial."""
import ast
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from kinematics import forward, solve, names

base = Path(__file__).resolve().parent
tree = ast.parse((base / "sort_line.py").read_text())
values = {n.targets[0].id: n.value for n in tree.body if isinstance(n, ast.Assign)}
reference = np.array(ast.literal_eval(values["REFERENCE"].args[0]))
blocks = ast.literal_eval(values["BLOCKS"])
speed = ast.literal_eval(values["BELT_SPEED"])
world = ET.parse(base / "sorting.sdf").find("world")
assert world.get("name") == "default"
models = {m.get("name") for m in world.findall("model")}
assert "belt_surface" in models and len(names) == 6
xyz, rotation = forward(reference)
for height in (0.014, 0.10):
    target = xyz + [0, 0, height]
    joints = solve(target, rotation, [reference])
    assert joints is not None
    actual, rot = forward(joints)
    assert np.linalg.norm(actual - target) < 0.0005
    assert (rotation.inv() * rot).magnitude() < 0.005

log = (base / "continuous-test.log").read_text()
for name, angle in blocks:
    assert name in models
    rows = re.findall(name + r" released at x=(\S+) y=(\S+) z=([\d.]+), slot error=(\S+)", log)
    x, y, z, error = map(float, rows[-1])
    measured = np.hypot(x - .22*np.cos(angle), y - .22*np.sin(angle))
    assert abs(measured - error) < .0013  # rounded log coordinates
    assert measured <= .035 and .018 < z < .033
    print(f"{name}: recorded planar error {error*1000:.0f} mm")
lo, hi = map(float, re.search(r"Belt speed range: ([\d.]+)\.\.([\d.]+) m/s", log).groups())
assert max(abs(lo-speed), abs(hi-speed)) <= .001
print("Offline checks passed")
