import sys
from pathlib import Path
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from nasal_channel import load_experiment_geometry, scene_margins


class ConstrainedIKGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _, scenes = load_experiment_geometry(
            ROOT / "configs" / "channels.json"
        )
        cls.channel, cls.workspace = scenes["C4"]

    def test_centerline_is_feasible(self):
        points = self.channel.centerline_points_world(9)
        self.assertTrue(np.all(
            scene_margins(points, self.channel, self.workspace) >= -1e-12
        ))

    def test_far_point_is_infeasible(self):
        point = self.channel.frame.channel_to_world([0.1, 0.0, 0.02])
        margin = scene_margins(
            point, self.channel, self.workspace
        )
        self.assertLess(float(margin[0]), 0.0)

    def test_ellipsoid_center_is_feasible(self):
        margin = scene_margins(
            self.workspace.center_world_m, self.channel, self.workspace
        )
        self.assertGreater(float(margin[0]), 0.0)


if __name__ == "__main__":
    unittest.main()
