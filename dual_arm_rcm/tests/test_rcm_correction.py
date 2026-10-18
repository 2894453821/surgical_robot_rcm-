"""RCM recovery toggle: real solver, offline model, no hardware."""
import unittest
from unittest.mock import patch
import numpy as np

import test_hardware_runtime as fixture


class RcmCorrectionTest(unittest.TestCase):
    def make(self, gain, position_gain=None):
        original = fixture.DecoupledRCMController
        def construct(*args, **kwargs):
            config = dict(kwargs['response_config'])
            if gain is not None:
                config['decoupled_rcm_correction_gain'] = gain
            if position_gain is not None:
                config['decoupled_position_tracking_gain'] = position_gain
            kwargs['response_config'] = config
            return original(*args, **kwargs)
        with patch.object(fixture, 'DecoupledRCMController', construct):
            return fixture.scene()[2]

    def test_configuration(self):
        self.assertEqual(self.make(None).rcm_gain, .2)
        self.assertEqual(self.make(0).rcm_gain, 0)
        for gain in (-.1, 1.1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                self.make(gain)

    def test_position_gain_configuration(self):
        self.assertEqual(self.make(None).position_gain, 1.)
        self.assertEqual(self.make(0., 0.).position_gain, 0.)
        for gain in (-.1, 1.1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                self.make(0., gain)

    def test_position_error_ignored_but_velocity_feedforward_remains(self):
        c = self.make(0., 0.)
        c.rcm_point += [.0001, 0, 0]
        q = c.read_q().copy()
        target = c.current_tip_pose()[0] + [.001, 0, 0]
        c.target_velocity_feedforward_s = .04
        for velocity, moving in ((0., False), (.002, True), (0., False)):
            c.target_velocity_m_s[:] = [velocity, 0, 0]
            result = c.solve(target)
            self.assertTrue(result.success)
            motion = np.linalg.norm(result.q_target[:7] - q[:7])
            if moving:
                self.assertGreater(motion, 1e-6)
            else:
                self.assertLess(motion, 1e-10)

    def test_zero_gain_removes_recovery_at_fixed_target(self):
        for gain in (0., .2):
            c = self.make(gain)
            c.rcm_point += [.0001, 0, 0]
            q = c.read_q().copy()
            result = c.solve(c.current_tip_pose()[0])
            self.assertTrue(result.success)
            motion = np.linalg.norm(result.q_target[:7] - q[:7])
            if gain == 0:
                self.assertLess(motion, 1e-10)
            else:
                self.assertGreater(motion, 1e-6)

    def test_zero_gain_preserves_local_axis_constraint_and_abort(self):
        c = self.make(0.)
        q = c.read_q().copy()
        result = c.solve(c.current_tip_pose()[0] + [.0001, 0, 0])
        self.assertTrue(result.success)
        step = result.q_target[:7] - q[:7]
        self.assertGreater(np.linalg.norm(step), 1e-6)
        _, _, shaft = c.shaft_state()
        unit = shaft / np.linalg.norm(shaft)
        axis_jac = ((1-c.mu)*c.jac_bottom + c.mu*c.jac_top) @ c.rigid_map
        transverse = (np.eye(3)-np.outer(unit, unit)) @ axis_jac @ step
        self.assertLess(np.linalg.norm(transverse), 1e-9)
        c.rcm_point += [.02, 0, 0]
        with self.assertRaisesRegex(RuntimeError, '模型轴线偏差'):
            fixture.runtime.assert_hardware_health(c, fixture.time.monotonic())
