"""Compare precision config with version1 using an artificial lagging plant.

No device I/O. Model errors are not measured physical trocar accuracy.
"""
import json
from pathlib import Path
import unittest

import numpy as np

from test_hardware_runtime import scene, runtime, DecoupledRCMController


ROOT = Path(__file__).resolve().parents[1]


def evaluate(config, goal_distance=None, moving=False):
    model, data, original, _ = scene()
    geometry = dict(shaft_bottom_site="right_ee_cyl_bottom",
                    shaft_top_site="right_ee_cyl_top",
                    point_world_m=original.rcm_point,
                    shaft_interpolation_mu=original.mu)
    controller = DecoupledRCMController(model, data, geometry,
                                        response_config=config, side="right")
    controller.hardware_virtual_reference = True
    governor = runtime.VirtualReferenceGovernor(config)
    measured = controller.read_q().copy()
    reference = measured.copy()
    initial = controller.current_tip_pose()[0].copy()
    errors = []
    virtual_errors = []
    tracking_errors = []
    filtered_offset = 0.
    dt = .01
    # Deliberately unequal axis lag, not an identified AUBO plant.
    response = 1 - np.exp(-dt / np.array([.03, .04, .06, .08, .05, .09]))
    for tick in range(900):
        runtime.advance_virtual_joints(controller, reference, include_arm=True)
        request = np.array([.00005, 0., 0.]) if tick < 600 else np.zeros(3)
        if goal_distance is not None:
            # Fixed master target: mapped increments are zero after the step.
            offset = goal_distance
            if moving:
                # Fixed synthetic mapped target at 20 mm/s, independent of scale.
                # +/-20 mm reversal, followed by rest. Preserve 50 ms LPF.
                t = tick * dt
                offset = (.02*t if t < 1 else .02-.02*(t-1) if t < 3
                          else -.02+.02*(t-3) if t < 4 else 0.)
                filtered_offset += -np.expm1(-dt/config["master_translation_filter_tau_s"]) * (offset-filtered_offset)
                offset = filtered_offset * np.sign(goal_distance)
            goal = initial + np.array([offset, 0., 0.])
            request = governor.requested_increment(
                np.zeros(3), goal, controller.current_tip_pose()[0], dt)
        controller.reference_increment = governor.limit_increment(
            request, reference, measured, dt)
        result = controller.solve(controller.current_tip_pose()[0])
        if not result.success:
            raise AssertionError("RCM solver failed")
        updated = governor.limit_target(reference, result.q_target, measured, dt)
        if np.max(np.abs(updated[:6] - reference[:6])) > governor.joint_speed_rad_s * dt + 1e-12:
            raise AssertionError("joint speed limit exceeded")
        if abs(updated[6] - reference[6]) > governor.insertion_speed_m_s * dt + 1e-12:
            raise AssertionError("insertion speed limit exceeded")
        reference = updated
        runtime.advance_virtual_joints(controller, reference, include_arm=True)
        virtual_errors.append(float(np.linalg.norm(controller.axis_error_vector()) * 1000))
        if np.max(np.abs(reference[:6] - measured[:6])) > governor.hold_lead_rad + 1e-12:
            raise AssertionError("reference lead limit exceeded")
        measured[:6] += response * (reference[:6] - measured[:6])
        measured[6:] = reference[6:]
        runtime.advance_virtual_joints(controller, measured, include_arm=True)
        errors.append(float(np.linalg.norm(controller.axis_error_vector()) * 1000))
        if goal_distance is not None:
            tracking_errors.append(float(np.linalg.norm(
                goal - controller.current_tip_pose()[0]) * 1000))
    return dict(peak_mm=max(errors), p95_mm=float(np.percentile(errors, 95)),
                virtual_rcm_peak_mm=max(virtual_errors),
                final_tracking_mm=tracking_errors[-1] if tracking_errors else None,
                after_one_second_mm=tracking_errors[99] if tracking_errors else None,
                moving_rms_mm=float(np.sqrt(np.mean(np.square(tracking_errors[:400])))) if tracking_errors else None,
                displacement_mm=float(np.linalg.norm(
                    controller.current_tip_pose()[0] - initial) * 1000))


class RcmPrecisionTest(unittest.TestCase):
    def test_fast_moving_target_reversal_and_stop_with_unchanged_filter(self):
        current = json.loads((ROOT / "config/rcm_precision_tracking.json").read_text())
        previous = dict(current, hardware_virtual_reference_speed_m_s=.024,
                        hardware_virtual_reference_acceleration_m_s2=.12,
                        hardware_virtual_reference_joint_speed_rad_s=.48,
                        hardware_virtual_reference_insertion_speed_m_s=.024,
                        hardware_virtual_reference_tracking_gain_s_inv=6.,
                        hardware_virtual_reference_slowdown_lead_rad=.005,
                        hardware_virtual_reference_hold_lead_rad=.015,
                        hardware_virtual_reference_lag_recovery_tau_s=0.)
        self.assertEqual(current["position_scale"], .1)
        self.assertEqual(current["master_translation_filter_tau_s"], .05)
        self.assertEqual(current["hardware_virtual_reference_slowdown_lead_rad"], .01)
        self.assertEqual(current["hardware_virtual_reference_hold_lead_rad"], .03)
        for sign in (-1., 1.):
            with self.subTest(direction=sign):
                old = evaluate(previous, sign*.01, moving=True)
                new = evaluate(current, sign*.01, moving=True)
                self.assertLess(new["moving_rms_mm"], old["moving_rms_mm"])
                self.assertLess(new["final_tracking_mm"], .05)
                # Historical precision criterion remains checked for the old profile.
                # Follow-priority profile reports geometry error, without this cap.
                self.assertLess(old["virtual_rcm_peak_mm"], .05)
                self.assertTrue(np.isfinite(new["virtual_rcm_peak_mm"]))
                print("Moving target, old/new:", sign, old, new)

    def test_tracking_catches_stationary_target_with_selected_limits(self):
        baseline = json.loads((ROOT / "config/version1.json").read_text())
        tracking = json.loads((ROOT / "config/rcm_precision_tracking.json").read_text())
        changed = {key for key in baseline.keys() | tracking.keys()
                   if baseline.get(key) != tracking.get(key)}
        self.assertEqual(changed, {"version_name",
            "decoupled_limit_rcm_segment",
            "hardware_virtual_reference_lag_recovery_tau_s",
            "hardware_virtual_reference_slowdown_lead_rad",
            "hardware_virtual_reference_hold_lead_rad",
            "position_scale",
            "max_target_translation_m",
            "decoupled_reference_mode",
            "decoupled_rcm_correction_gain",
            "hardware_virtual_reference_speed_m_s",
            "hardware_virtual_reference_acceleration_m_s2",
            "hardware_virtual_reference_joint_speed_rad_s",
            "hardware_virtual_reference_insertion_speed_m_s",
            "hardware_virtual_reference_tracking_mode",
            "hardware_virtual_reference_tracking_gain_s_inv"})
        self.assertEqual(tracking["hardware_virtual_reference_tracking_mode"], "target")
        self.assertEqual(tracking["decoupled_reference_mode"], "continuum_axis")
        self.assertEqual(tracking["hardware_virtual_reference_tracking_gain_s_inv"], 8.)
        self.assertEqual(tracking["position_scale"], .1)
        self.assertEqual(tracking["master_translation_filter_tau_s"], .05)
        self.assertEqual(tracking["max_target_translation_m"], .025)
        self.assertEqual(tracking["decoupled_rcm_correction_gain"], .05)
        governor = runtime.VirtualReferenceGovernor(tracking)
        self.assertEqual((governor.speed_m_s, governor.acceleration_m_s2,
                          governor.joint_speed_rad_s, governor.insertion_speed_m_s),
                         (.03, .15, .6, .03))
        for direction in (-1., 1.):
            with self.subTest(direction=direction):
                result = evaluate(tracking, goal_distance=direction * .01)
                previous = dict(tracking)
                for key, value in dict(speed_m_s=.01, acceleration_m_s2=.05,
                                       joint_speed_rad_s=.2, insertion_speed_m_s=.01,
                                       tracking_gain_s_inv=4.).items():
                    previous["hardware_virtual_reference_" + key] = value
                slower = evaluate(previous, goal_distance=direction * .01)
                self.assertLess(result["after_one_second_mm"], slower["after_one_second_mm"])
                self.assertLess(result["final_tracking_mm"], .05)
                self.assertTrue(np.isfinite(result["virtual_rcm_peak_mm"]))
                print("Fixed target with artificial lag:", direction, result)

    def test_precision_config_reduces_lag_error_at_cost_of_motion(self):
        baseline = json.loads((ROOT / "config/version1.json").read_text())
        precision = json.loads((ROOT / "config/rcm_precision.json").read_text())
        changed = {key for key in baseline.keys() | precision.keys()
                   if baseline.get(key) != precision.get(key)}
        self.assertEqual(changed, {"version_name",
            "hardware_virtual_reference_slowdown_lead_rad",
            "hardware_virtual_reference_hold_lead_rad"})
        original, candidate = evaluate(baseline), evaluate(precision)
        self.assertLess(candidate["peak_mm"], .65 * original["peak_mm"])
        self.assertLess(candidate["p95_mm"], .65 * original["p95_mm"])
        self.assertGreater(candidate["displacement_mm"], 5.)
        self.assertLess(candidate["displacement_mm"], original["displacement_mm"])
        print("Artificial lag comparison:", original, candidate)


if __name__ == "__main__":
    unittest.main()
