"""Real-model offline checks for line preference and unchanged constraints."""
import json
import unittest
from unittest.mock import patch
import numpy as np
import test_hardware_runtime as fixture
from left_rcm_controller import STEP_LIMITS


class LineMotionWeightTest(unittest.TestCase):
    def make(self, weight):
        original = fixture.DecoupledRCMController
        def construct(*args, **kwargs):
            config = json.loads((fixture.ROOT / "config/version2.json").read_text())
            if weight is None:
                config.pop("decoupled_line_motion_weight", None)
            else:
                config["decoupled_line_motion_weight"] = weight
            kwargs["response_config"] = config
            return original(*args, **kwargs)
        with patch.object(fixture, "DecoupledRCMController", construct):
            return fixture.scene()[2]

    def solve_step(self, weight, sign, distance):
        c = self.make(weight)
        c.hardware_virtual_reference = True
        q = c.read_q().copy()
        _, _, shaft = c.shaft_state()
        unit = shaft / np.linalg.norm(shaft)
        c.reference_increment = sign * distance * unit
        result = c.solve(c.current_tip_pose()[0] + c.reference_increment)
        self.assertTrue(result.success)
        step = result.q_target[:7] - q[:7]
        self.assertLessEqual(abs(step[6]), STEP_LIMITS[6] * c.rigid_step_scale + 1e-12)
        self.assertTrue(np.all(result.q_target[:7] >= c.bounds[:7, 0] - 1e-12))
        self.assertTrue(np.all(result.q_target[:7] <= c.bounds[:7, 1] + 1e-12))
        axis_jac = ((1-c.mu)*c.jac_bottom + c.mu*c.jac_top) @ c.rigid_map
        self.assertLess(np.linalg.norm((np.eye(3)-np.outer(unit, unit)) @ axis_jac @ step), 1e-9)
        factor = 1 + c.reference_extension_m / np.linalg.norm(shaft)
        jac = ((1-factor)*c.jac_bottom + factor*c.jac_top) @ c.rigid_map
        return step, jac @ step

    def test_more_line_for_same_axial_task_both_directions(self):
        for sign in (-1, 1):
            old, task_old = self.solve_step(1., sign, .0001)
            new, task_new = self.solve_step(5., sign, .0001)
            self.assertGreater(abs(new[6]), abs(old[6]))
            np.testing.assert_allclose(task_new, task_old, atol=1e-9)

    def test_physical_step_limit_is_not_enlarged(self):
        for sign in (-1, 1):
            self.solve_step(5., sign, .01)

    def test_default_and_validation(self):
        self.assertEqual(self.make(None).line_motion_weight, 1.)
        for value in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                self.make(value)


if __name__ == "__main__":
    unittest.main()
