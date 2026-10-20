"""Directional gain, independent limits and clutch rebasing without hardware."""
import json
from pathlib import Path
import sys
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from omega7_teleop import ForwardPoseMapper, OmegaTargets
from input_devices.omega7_reader import Omega7Sample


def sample(xyz, gap=.02, stamp=1.):
    return Omega7Sample(stamp, 0, np.array(xyz, dtype=float), np.eye(3),
                        gap, False, 1000., True)


class ForwardMappingTest(unittest.TestCase):
    def config(self):
        return json.loads((ROOT / "config/version2.json").read_text())

    def mapper(self):
        m = ForwardPoseMapper(self.config())
        m.update(sample([0, 0, 0]), np.zeros(3), np.eye(3), True)
        return m

    def test_forward_two_to_one_transverse_unchanged(self):
        for xyz, expected in (([.005, 0, 0], [0, -.01, 0]),
                              ([-.005, 0, 0], [0, .01, 0]),
                              ([0, .005, 0], [-.0005, 0, 0]),
                              ([0, 0, .005], [0, 0, .0005])):
            result = self.mapper().update(sample(xyz), np.zeros(3), np.eye(3), True)
            np.testing.assert_allclose(result.position_m, expected, atol=1e-12)

    def test_forward_saturation_does_not_shrink_transverse(self):
        m = self.mapper()
        for sign in (-1, 1):
            result = m.update(sample([sign, .1, .1]), np.zeros(3), np.eye(3), True)
            np.testing.assert_allclose(result.position_m, [-.01, -sign*.06, .01], atol=1e-12)
        result = m.update(sample([1, 1, 1]), np.zeros(3), np.eye(3), True)
        self.assertAlmostEqual(np.linalg.norm(result.position_m[[0, 2]]), .025)
        self.assertAlmostEqual(result.position_m[1], -.06)

    def test_global_limit_and_release_reengagement(self):
        cfg = self.config()
        cfg.update(master_translation_filter_tau_s=0., translation_step_m=1.,
                   translation_acceleration_step_m=1.)
        t = OmegaTargets(cfg, np.zeros(3), np.eye(3))
        def send(xyz, gap=.02):
            t.update(sample(xyz, gap), t.position.copy(), np.eye(3))
        send([0, 0, 0], .03)
        send([0, 0, 0])
        send([.1, .05, 0])
        np.testing.assert_allclose(t.position, [-.005, -.06, 0], atol=1e-12)
        send([.1, .05, 0], .03)
        anchor = t.position.copy()
        send([.2, .05, 0])
        np.testing.assert_allclose(t.position, anchor, atol=1e-12)
        send([.21, .05, 0])
        self.assertGreaterEqual(t.position[1], -.06-1e-12)
        send([.195, .05, 0])
        np.testing.assert_allclose(t.position, [-.005, -.05, 0], atol=1e-12)

    def test_default_direction_remains_positive(self):
        cfg = self.config()
        cfg.pop("forward_direction")
        mapper = ForwardPoseMapper(cfg)
        mapper.update(sample([0, 0, 0]), np.zeros(3), np.eye(3), True)
        result = mapper.update(sample([.005, 0, 0]), np.zeros(3), np.eye(3), True)
        np.testing.assert_allclose(result.position_m, [0, .01, 0], atol=1e-12)

    def test_invalid_directional_settings(self):
        for key in ("forward_position_scale", "max_forward_translation_m"):
            for value in (0, -1, float("inf"), float("nan")):
                cfg = self.config()
                cfg[key] = value
                with self.assertRaises(ValueError):
                    ForwardPoseMapper(cfg)


if __name__ == "__main__":
    unittest.main()
