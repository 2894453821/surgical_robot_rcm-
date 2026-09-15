"""Small offline check: validates that the visualizer can parse the bundled URDF."""

import math

from run_sim import JOINT_NAMES, ROOT, fk, load_chain


chain = load_chain(ROOT / "models" / "aubo_i5" / "aubo_i5.urdf")
assert len(chain) == len(JOINT_NAMES) == 6
points = fk((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), chain, [0.0] * 6, 0.1)
assert len(points) == 8
assert all(math.isfinite(component) for point in points for component in point)
print("PASS: URDF chain parsed; FK produced", len(points), "points")
