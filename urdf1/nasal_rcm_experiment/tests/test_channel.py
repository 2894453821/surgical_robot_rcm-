from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from nasal_channel import ChannelFrame, load_experiment_geometry


class GeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rcm, scenes = load_experiment_geometry(
            ROOT / "configs" / "channels.json"
        )
        cls.channel, cls.workspace = scenes["C4"]

    def test_strict_rcm_axis_error(self):
        self.assertEqual(self.rcm.axis_error_m([0, 0, -1], [0, 0, 1]), 0.0)
        self.assertAlmostEqual(
            self.rcm.axis_error_m([0.001, 0, -1], [0, 0, 1]), 0.001
        )

    def test_c4_dimensions_and_strength(self):
        self.assertAlmostEqual(self.channel.entrance_radius_m, 0.008)
        self.assertAlmostEqual(self.channel.deep_radius_m, 0.013)
        self.assertAlmostEqual(self.channel.length_m, 0.040)
        self.assertAlmostEqual(self.channel.safety_distance_m, 0.0001)
        self.assertAlmostEqual(self.channel.constraint_strength, 0.2625)

    def test_conical_boundary(self):
        z = self.channel.length_m / 2
        radius = float(self.channel.radius_at(z))
        local = [radius - self.channel.required_radius_m, 0.0, z]
        result = self.channel.evaluate_world_points(
            self.channel.frame.channel_to_world(local)
        )
        self.assertAlmostEqual(result["clearance_m"], 0.0)
        self.assertTrue(result["inside"])

    def test_ellipsoid_center_and_boundaries(self):
        self.assertAlmostEqual(
            self.channel.length_m
            - (
                self.workspace.center_local_m[2]
                - self.workspace.semi_axes_m[2]
            ),
            0.003,
        )
        self.assertTrue(
            self.workspace.evaluate_world_points(
                self.workspace.center_world_m
            )["inside"]
        )
        for axis in range(3):
            point = self.workspace.center_local_m.copy()
            point[axis] += self.workspace.semi_axes_m[axis]
            result = self.workspace.evaluate_world_points(
                self.workspace.frame.channel_to_world(point)
            )
            self.assertAlmostEqual(result["normalized_squared"], 1.0)
            self.assertTrue(result["inside"])

    def test_ellipsoid_outside(self):
        point = self.workspace.center_local_m.copy()
        point[0] += self.workspace.semi_axes_m[0] + 0.001
        result = self.workspace.evaluate_world_points(
            self.workspace.frame.channel_to_world(point)
        )
        self.assertFalse(result["inside"])

    def test_frame_round_trip(self):
        angle = np.deg2rad(30.0)
        rotation = np.array([
            [np.cos(angle), -np.sin(angle), 0.0],
            [np.sin(angle), np.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ])
        frame = ChannelFrame([1.0, 2.0, 3.0], rotation)
        local = np.array([[0.1, 0.2, 0.3], [-0.2, 0.4, 0.5]])
        np.testing.assert_allclose(
            frame.world_to_channel(frame.channel_to_world(local)), local
        )


if __name__ == "__main__":
    unittest.main()
