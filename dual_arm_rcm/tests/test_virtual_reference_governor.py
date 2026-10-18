"""Offline rate/lag tests; no devices, driver, or publishers are started."""
import unittest
import json
from pathlib import Path

import numpy as np

from test_hardware_runtime import runtime, scene


class VirtualReferenceGovernorTest(unittest.TestCase):
    def test_version1_config_matches_legacy_entry_and_selected_behavior(self):
        root = Path(__file__).resolve().parents[1]
        config = json.loads((root / "config/version1.json").read_text())
        legacy = json.loads((root / "analysis/velocity_feedforward_hardware_test/stationary_filter_config.json").read_text())
        self.assertEqual(config, legacy)
        governor = runtime.VirtualReferenceGovernor(config)
        self.assertEqual(governor.tracking_mode, "incremental")
        self.assertEqual((governor.speed_m_s, governor.acceleration_m_s2,
                          governor.joint_speed_rad_s, governor.insertion_speed_m_s),
                         (.005, .025, .1, .005))
        self.assertEqual((governor.slowdown_lead_rad, governor.hold_lead_rad), (.005, .015))
        self.assertEqual(config["decoupled_position_tracking_gain"], 0.)
        self.assertEqual(config["decoupled_rcm_correction_gain"], .02)
        self.assertIsNone(config["hardware_virtual_reference_max_lead_rad"])
        np.testing.assert_array_equal(governor.requested_increment(
            np.zeros(3), np.ones(3), np.zeros(3), .01), np.zeros(3))




    def test_translation_speed_acceleration_reversal_and_stop(self):
        root = Path(__file__).resolve().parents[1]
        selected = json.loads((root / "config/rcm_precision_tracking.json").read_text())
        for config in ({}, selected):
            with self.subTest(config=config.get("version_name", "defaults")):
                self.check_translation_transitions(config)

    def check_translation_transitions(self, config):
        governor = runtime.VirtualReferenceGovernor(config)
        q = np.zeros(7)
        previous = np.zeros(3)
        dt = .01
        for direction in (1., -1., 0.):
            for _ in range(100):
                increment = governor.limit_increment(np.array([direction, 0., 0.]), q, q, dt)
                velocity = increment / dt
                self.assertLessEqual(np.linalg.norm(velocity), governor.speed_m_s + 1e-12)
                self.assertLessEqual(np.linalg.norm(velocity - previous), governor.acceleration_m_s2 * dt + 1e-12)
                previous = velocity.copy()
        np.testing.assert_array_equal(previous, np.zeros(3))

    def test_lag_slows_then_holds_without_position_correction(self):
        governor = runtime.VirtualReferenceGovernor({})
        measured = np.zeros(7)
        factors = []
        for lead in (0., .005, .01, .015, .021):
            reference = np.full(7, lead)
            governor.limit_increment(np.ones(3), reference, measured, .01)
            factors.append(governor.lag_factor)
            result = governor.limit_target(reference, reference + .001, measured, .01)
            if lead >= .015:
                np.testing.assert_array_equal(result, reference)
                np.testing.assert_array_equal(governor.velocity, np.zeros(3))
        np.testing.assert_allclose(factors, [1., 1., .5, 0., 0.])
        # Catch-up does not replay any discarded master displacement.
        increment = governor.limit_increment(np.zeros(3), measured, measured, .01)
        np.testing.assert_array_equal(increment, np.zeros(3))

    def test_lag_recovery_smoothing_never_delays_protection(self):
        governor = runtime.VirtualReferenceGovernor({"hardware_virtual_reference_lag_recovery_tau_s": .03})
        legacy = runtime.VirtualReferenceGovernor({})
        q = np.zeros(7)
        for lead in (.01, .009, .011, .009, .015, .01, .008, .012, 0.):
            before = governor.lag_factor
            reference = np.full(7, lead)
            governor.limit_increment(np.ones(3), reference, q, .01)
            legacy.limit_increment(np.ones(3), reference, q, .01)
            raw = legacy.lag_factor
            expected = raw if raw <= before else before + (1-np.exp(-.01/.03))*(raw-before)
            self.assertAlmostEqual(governor.lag_factor, expected)
            self.assertLessEqual(governor.lag_factor, raw + 1e-12)
            limited = governor.limit_target(reference, reference+.01, q, .01)
            self.assertLessEqual(np.max(np.abs(limited[:6] - q[:6])), .015 + 1e-12)
            if lead >= .015:
                self.assertEqual(governor.lag_factor, 0.)
                np.testing.assert_array_equal(governor.velocity, np.zeros(3))
        governor.reset()
        self.assertEqual(governor.lag_factor, 1.)
        for invalid in (-.01, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                runtime.VirtualReferenceGovernor({"hardware_virtual_reference_lag_recovery_tau_s": invalid})

    def test_common_scale_bounds_joint_and_insertion_speeds(self):
        governor = runtime.VirtualReferenceGovernor({})
        q = np.zeros(12)
        desired = np.array([.1, -.2, .05, .03, -.04, .1, .003, .1, .2, .3, .4, .5])
        for dt in (.005, .01):
            governor.reset()
            governor.limit_increment(np.zeros(3), q, q, dt)
            result = governor.limit_target(q, desired, q, dt)
            self.assertLessEqual(np.max(np.abs(result[:6])) / dt, .1 + 1e-12)
            self.assertLessEqual(abs(result[6]) / dt, .005 + 1e-12)
            np.testing.assert_allclose(result[:7] / desired[:7], governor.step_factor)
            np.testing.assert_array_equal(result[7:], desired[7:])

    def test_stalled_plant_cannot_accumulate_reference_past_hold_limit(self):
        root = Path(__file__).resolve().parents[1]
        selected = json.loads((root / "config/rcm_precision_tracking.json").read_text())
        for config in ({}, selected):
            with self.subTest(config=config.get("version_name", "defaults")):
                self.check_stalled_plant(config)

    def check_stalled_plant(self, config):
        governor = runtime.VirtualReferenceGovernor(config)
        reference = np.zeros(7)
        measured = reference.copy()
        for _ in range(1000):
            governor.limit_increment(np.ones(3), reference, measured, .01)
            updated = governor.limit_target(reference, reference + .01, measured, .01)
            self.assertLessEqual(np.max(np.abs(updated[:6] - reference[:6])), governor.joint_speed_rad_s * .01 + 1e-12)
            self.assertLessEqual(np.max(np.abs(updated[:6] - measured[:6])), governor.hold_lead_rad + 1e-12)
            reference = updated
        self.assertGreater(np.max(reference[:6]), governor.slowdown_lead_rad)

    def test_reset_and_invalid_configuration(self):
        governor = runtime.VirtualReferenceGovernor({})
        q = np.zeros(7)
        governor.limit_increment(np.ones(3), q, q, .01)
        governor.reset()
        np.testing.assert_array_equal(governor.velocity, np.zeros(3))
        for key, value in (("speed_m_s", 0.), ("acceleration_m_s2", float("nan")),
                           ("tracking_mode", "invalid"), ("tracking_gain_s_inv", 0.),
                           ("joint_speed_rad_s", -1.), ("hold_lead_rad", .05),
                           ("slowdown_lead_rad", .02)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                runtime.VirtualReferenceGovernor({"hardware_virtual_reference_" + key: value})

    def test_governed_rcm_motion_preserves_virtual_geometry(self):
        _, _, controller, _ = scene()
        controller.hardware_virtual_reference = True
        controller.position_gain = 0.
        controller.rcm_gain = .02
        governor = runtime.VirtualReferenceGovernor({})
        measured = controller.read_q().copy()
        initial = measured.copy()
        for _ in range(300):
            reference = controller.read_q().copy()
            controller.reference_increment = governor.limit_increment(
                np.array([.0005, 0., 0.]), reference, measured, .01)
            result = controller.solve(controller.current_tip_pose()[0])
            self.assertTrue(result.success)
            limited = governor.limit_target(reference, result.q_target, measured, .01)
            self.assertLessEqual(np.max(np.abs(limited[:6] - reference[:6])), .001 + 1e-12)
            self.assertLessEqual(abs(limited[6] - reference[6]), .00005 + 1e-12)
            runtime.advance_virtual_joints(controller, limited, include_arm=True)
            self.assertLess(np.linalg.norm(controller.axis_error_vector()), .0001)
            # Deliberately lagging first-order plant, expressed in model joints.
            measured[:6] += .02 * (limited[:6] - measured[:6])
            self.assertLessEqual(np.max(np.abs(limited[:6] - measured[:6])), .015 + 1e-12)
        self.assertGreater(np.linalg.norm(controller.read_q() - initial), .001)


if __name__ == "__main__":
    unittest.main()
