"""Continuous master mapping with synthetic samples; no SDK or robot I/O."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from omega7_teleop import OmegaTargets
from input_devices.omega7_reader import Omega7Sample


class ContinuousTrackingTest(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT / "config/omega7_hardware_migration.json").read_text())
        self.targets = OmegaTargets(self.config, np.zeros(3), np.eye(3))
        self.clock = 0.
        self.time_patch = patch("omega7_teleop.time.monotonic", side_effect=lambda: self.clock)
        self.time_patch.start()
        self.addCleanup(self.time_patch.stop)
        self.update(0., gap=.03)
        self.update(0.)

    def update(self, x, gap=.02, paused=False, valid=True):
        self.clock += 1 / self.config["hardware_control_rate_hz"]
        sample = Omega7Sample(self.clock, 0, np.array([x, 0., 0.]), np.eye(3),
                              gap, False, 1000., valid)
        return self.targets.update(sample, self.targets.position.copy(), np.eye(3), paused)

    def test_slow_motion_and_slow_restart_never_latch(self):
        for i in range(1, 301):
            self.assertTrue(self.update(i * .00001))
            self.assertFalse(self.targets.translation_stop_latched)
            np.testing.assert_allclose(self.targets.position, [0, i * .0000025, 0], atol=1e-12)
        for _ in range(100):
            self.update(.003)
        self.update(.00301)
        np.testing.assert_allclose(self.targets.position, [0, .0007525, 0], atol=1e-12)

    def test_small_reversal_has_no_forced_neutral_tick(self):
        self.update(.0001)
        previous = self.targets.position.copy()
        self.update(0.)
        self.assertLess(self.targets.position[1], previous[1])
        np.testing.assert_allclose(self.targets.position, np.zeros(3), atol=1e-12)

    def test_fast_reversal_respects_step_change_and_settles(self):
        previous_position = self.targets.position.copy()
        previous_step = np.zeros(3)
        for x in [i * .002 for i in range(1, 16)] + [-.02] * 400:
            self.update(x)
            step = self.targets.position - previous_position
            self.assertLessEqual(np.linalg.norm(step), self.config["translation_step_m"] + 1e-12)
            self.assertLessEqual(np.linalg.norm(step - previous_step),
                                 self.config["translation_acceleration_step_m"] + 1e-12)
            previous_position, previous_step = self.targets.position.copy(), step
        np.testing.assert_allclose(self.targets.position, self.targets.requested_position, atol=1e-10)
        np.testing.assert_allclose(previous_step, np.zeros(3), atol=1e-10)

    def test_release_pause_and_invalid_input_require_reengagement(self):
        for kwargs in ({"gap": .03}, {"paused": True}, {"valid": False}):
            with self.subTest(kwargs=kwargs):
                self.update(0., gap=.03)
                self.update(0.)
                self.update(.001)
                self.assertFalse(self.update(.002, **kwargs))
                self.assertFalse(self.targets.engaged)
                self.update(.01, gap=.03)
                anchor = self.targets.position.copy()
                self.assertTrue(self.update(.01))
                np.testing.assert_allclose(self.targets.position, anchor, atol=1e-12)

    def test_hardware_defaults_disable_both_automatic_latches(self):
        self.assertIs(self.config["translation_stop_enabled"], False)
        self.assertIs(self.config["hardware_stationary_hold_enabled"], False)

    def test_stop_switch_rejects_non_boolean(self):
        with self.assertRaises(ValueError):
            OmegaTargets(dict(self.config, translation_stop_enabled="false"), np.zeros(3), np.eye(3))


if __name__ == "__main__":
    unittest.main()
