"""Continuum-tip reference geometry and differential IK; no hardware I/O."""
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

import test_hardware_runtime as fixture


class ContinuumReferenceTest(unittest.TestCase):
    def test_right_reference_initial_tip_distance_is_80_mm(self):
        c = self.make('continuum_axis')
        self.assertAlmostEqual(np.linalg.norm(c.current_tip_pose()[0] - c.rcm_point), .08, places=9)
        self.assertAlmostEqual(np.linalg.norm(c.data.site('right_ee_ee_site').xpos - c.rcm_point), .08, places=9)
        bottom, top, segment = c.shaft_state()
        mu = float((c.rcm_point - bottom) @ segment / (segment @ segment))
        self.assertGreater(mu, .05)
        self.assertLess(mu, .95)
        self.assertAlmostEqual(mu, .10885125, places=9)

    def make(self, mode='continuum_tip', **overrides):
        original = fixture.DecoupledRCMController
        def construct(*args, **kwargs):
            config = dict(kwargs['response_config'])
            config.update(overrides)
            if mode is not None:
                config['decoupled_reference_mode'] = mode
            kwargs.update(response_config=config, reference_extension_m=.02)
            return original(*args, **kwargs)
        with patch.object(fixture, 'DecoupledRCMController', construct):
            return fixture.scene()[2]

    def test_optional_segment_bounds_allow_axial_motion_outside_markers(self):
        for mu in (-.1, .04, .96, 1.1):
            for limited in (True, False):
                with self.subTest(mu=mu, limited=limited):
                    c = self.make('continuum_axis', decoupled_limit_rcm_segment=limited)
                    bottom, _, segment = c.shaft_state()
                    c.rcm_point = bottom + mu * segment
                    c.hardware_virtual_reference = True
                    c.reference_increment = .0001 * segment / np.linalg.norm(segment)
                    before = c.current_tip_pose()[0].copy()
                    result = c.solve(before)
                    self.assertEqual(result.success, not limited)
                    if not limited:
                        self.assertTrue(np.all(result.q_target[:7] >= c.bounds[:7, 0] - 1e-10))
                        self.assertTrue(np.all(result.q_target[:7] <= c.bounds[:7, 1] + 1e-10))
                        fixture.runtime.advance_virtual_joints(c, result.q_target, include_arm=True)
                        self.assertGreater(np.dot(c.current_tip_pose()[0] - before, segment), 0.)
                        self.assertLess(np.linalg.norm(c.axis_error_vector()), 1e-6)

    def test_segment_limit_default_and_validation(self):
        self.assertTrue(self.make().limit_rcm_segment)
        with self.assertRaises(ValueError):
            self.make(decoupled_limit_rcm_segment='false')

    def bend(self, c):
        q = c.read_q()
        q[10:] = [.1, -.08]
        fixture.runtime.advance_virtual_joints(c, q)

    def test_default_reference_and_validation(self):
        c = self.make(None)
        _, top, axis = c.shaft_state()
        np.testing.assert_allclose(c.current_tip_pose()[0], top + .02*axis/np.linalg.norm(axis))
        with self.assertRaises(ValueError):
            self.make('unknown')

    def test_axis_reference_keeps_straight_length_when_bent(self):
        c = self.make('continuum_axis')
        q = c.read_q()
        q[7:] = 0
        fixture.runtime.advance_virtual_joints(c, q)
        straight = c.current_tip_pose()[0].copy()
        np.testing.assert_allclose(straight, c.data.site('right_ee_ee_site').xpos, atol=1e-9)
        self.assertAlmostEqual(c.reference_extension_m, .04435405, places=9)
        root = c.data.xpos[c.model.body('right_ee_sg1_Link').id]
        self.assertAlmostEqual(np.linalg.norm(straight-root), .03135405, places=9)
        self.bend(c)
        np.testing.assert_allclose(c.current_tip_pose()[0], straight, atol=1e-12)
        self.assertGreater(np.linalg.norm(c.data.site('right_ee_ee_site').xpos-straight), 1e-4)
        c.hardware_virtual_reference = True
        c.position_gain = 0
        c.reference_increment[:] = 0
        result = c.solve(straight)
        self.assertTrue(result.success)
        np.testing.assert_allclose(result.q_target[:7], c.read_q()[:7], atol=1e-10)

    def test_axis_reference_jacobian_at_bent_pose(self):
        c = self.make('continuum_axis')
        self.bend(c)
        c.solve(c.current_tip_pose()[0])
        _, _, axis = c.shaft_state()
        factor = 1 + c.reference_extension_m / np.linalg.norm(axis)
        analytic = ((1-factor)*c.jac_bottom + factor*c.jac_top) @ c.rigid_map
        saved = c.data.qpos.copy()
        numerical = np.zeros((3, 7))
        for j in range(7):
            points = []
            for sign in (1., -1.):
                c.data.qpos[:] = saved
                mujoco.mj_integratePos(c.model, c.data.qpos, c.rigid_map[:, j]*sign, 1e-6)
                fixture.runtime.forward_kinematics(c.model, c.data)
                points.append(c.current_tip_pose()[0])
            numerical[:, j] = (points[0]-points[1])/2e-6
        np.testing.assert_allclose(analytic, numerical, atol=1e-8, rtol=1e-6)

    def test_bent_tip_and_target_origin_use_model_site(self):
        c = self.make()
        straight = c.current_tip_pose()[0]
        self.bend(c)
        point = c.current_tip_pose()[0]
        np.testing.assert_allclose(point, c.data.site('right_ee_ee_site').xpos)
        self.assertGreater(np.linalg.norm(point-straight), 1e-4)
        _, top, axis = c.shaft_state()
        self.assertGreater(np.linalg.norm(point-(top+.02*axis/np.linalg.norm(axis))), 1e-4)
        _, _, _, config = fixture.scene()
        targets = fixture.DecoupledOmegaTargets(config, c)
        np.testing.assert_allclose(targets.position, point)
        c.reference_extension_m = .5  # Shaft extension has no effect in tip mode.
        np.testing.assert_allclose(c.current_tip_pose()[0], point)

    def test_bent_tip_rigid_jacobian_matches_finite_difference(self):
        c = self.make()
        self.bend(c)
        c.solve(c.current_tip_pose()[0])
        analytic = c.jac_tip_position @ c.rigid_map
        saved = c.data.qpos.copy()
        numerical = np.zeros((3, 7))
        eps = 1e-6
        for j in range(7):
            points = []
            for sign in (1., -1.):
                c.data.qpos[:] = saved
                mujoco.mj_integratePos(c.model, c.data.qpos, c.rigid_map[:, j]*sign, eps)
                fixture.runtime.forward_kinematics(c.model, c.data)
                points.append(c.current_tip_pose()[0])
            numerical[:, j] = (points[0]-points[1])/(2*eps)
        np.testing.assert_allclose(analytic, numerical, atol=1e-8, rtol=1e-6)

    def test_solver_moves_bent_tip_with_rcm_constraint(self):
        c = self.make()
        self.bend(c)
        before = c.current_tip_pose()[0]
        q = c.read_q()
        displacement = np.array([1e-5, -1e-5, 1e-5])
        result = c.solve(before+displacement)
        self.assertTrue(result.success)
        delta = result.q_target-q
        # Keep the bending shape fixed: verify the arm/insertion solve itself.
        delta[7:] = 0
        mujoco.mj_integratePos(c.model, c.data.qpos, c.velocity_map @ delta, 1.)
        fixture.runtime.forward_kinematics(c.model, c.data)
        self.assertLess(np.linalg.norm(c.current_tip_pose()[0]-before-displacement), 1e-7)
        self.assertLess(np.linalg.norm(c.axis_error_vector()), 1e-7)
