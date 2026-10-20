"""Stationary-target regressions with measured-noise injection and fake I/O."""
import unittest
from unittest.mock import Mock, patch

import numpy as np

from test_hardware_runtime import scene, runtime, DecoupledOmegaTargets, Omega7Sample
from left_rcm_controller import STEP_LIMITS


class StationaryHoldTest(unittest.TestCase):
    def latch(self):
        hold = runtime.StationaryTargetHold(dict(hardware_stationary_hold_enabled=True))
        for stamp in (0., .1, .2, .3):
            hold.update(stamp, True, True, np.zeros(3), np.zeros(3), 0.,
                        master_position=np.zeros(3))
        self.assertTrue(hold.holding)
        return hold

    def test_noise_is_held_but_cumulative_slow_motion_resumes(self):
        hold = self.latch()
        for index in range(1, 6):
            self.assertTrue(hold.update(.3 + .01 * index, True, True,
                                       [index * 1e-5, 0, 0], [0, 0, 0], 0.,
                                       master_position=[0, 0, 0]))
        self.assertFalse(hold.update(.4, True, True, [7e-5, 0, 0], [0, 0, 0], 0.,
                                    master_position=[.0003, 0, 0]))

    def test_large_intent_resumes_without_being_classed_as_robot_drift(self):
        hold = self.latch()
        self.assertFalse(hold.update(.4, True, True, [.005, 0, 0], [0, 0, 0], 0.))

    def test_small_raw_steps_accumulate_to_release_hold(self):
        hold = self.latch()
        for index in range(1, 25):
            self.assertTrue(hold.update(.3 + index * .01, True, True,
                                       [0, 0, 0], [0, 0, 0], 0.,
                                       master_position=[index * 1e-5, 0, 0]))
        self.assertFalse(hold.update(.56, True, True, [0, 0, 0], [0, 0, 0], 0.,
                                    master_position=[.00026, 0, 0]))

    def test_no_hold_before_convergence_or_without_new_feedback(self):
        hold = runtime.StationaryTargetHold(dict(hardware_stationary_hold_enabled=True))
        for index in range(100):
            self.assertFalse(hold.update(index * .01, True, True,
                                        [.005, 0, 0], [0, 0, 0], 0.))
        for index in range(100, 200):
            self.assertFalse(hold.update(index * .01, True, False,
                                        [.005, 0, 0], [.005, 0, 0], 0.))

    def test_drift_fails_closed_and_release_resets(self):
        for position, rcm in (([.002, 0, 0], 0.), ([0, 0, 0], .0006)):
            hold = self.latch()
            with self.assertRaisesRegex(RuntimeError, '静止保持偏差超限'):
                hold.update(.4, True, True, [0, 0, 0], position, rcm)
        hold = self.latch()
        self.assertFalse(hold.update(.4, False, True, [0, 0, 0], [0, 0, 0], 0.))
        self.assertFalse(hold.update(.5, True, True, [0, 0, 0], [0, 0, 0], 0.))

    def test_invalid_configuration_rejected(self):
        for config in ({'hardware_stationary_hold_enabled': 'true'},
                       {'hardware_stationary_hold_stable_s': float('nan')},
                       {'hardware_stationary_hold_resume_m': 1e-6},
                       {'hardware_stationary_hold_abort_rcm_m': .0001}):
            with self.assertRaises(ValueError):
                runtime.StationaryTargetHold(config)

    def run_loop(self, ramp=False, ending='move', hold_enabled=True):
        model, data, controller, config = scene()
        # Exercise the optional legacy hold explicitly; continuous hardware
        # tracking leaves it disabled in the shipped configuration.
        config = dict(config, hardware_stationary_hold_enabled=hold_enabled)
        targets = DecoupledOmegaTargets(config, controller)
        runtime.configure_hardware_response(controller, targets, 1., ramp)
        clock = [10.]
        commands, rows = [], []
        origin = controller.current_tip_pose()[0].copy()
        initial_q = controller.read_q().copy()
        output = Mock(events=[])
        output.record.side_effect = rows.append

        class Adapter:
            last_physical_target = None
            last_feedback_received = None
            def freeze_mapping(self): pass
            def start(self, *args, **kwargs): pass
            def sync_feedback(self, *args, **kwargs):
                self.last_feedback_received = clock[0]
                # Alternating measured noise used to generate alternating targets.
                data.qpos[controller.qpos_addresses[:6]] = initial_q[:6]
                data.qpos[controller.qpos_addresses[1]] += (1 if len(commands) % 2 else -1) * .0001
                runtime.forward_kinematics(model, data)
                if len(commands) >= 55:
                    if ending == 'stale':
                        self.last_feedback_received -= .11
                    elif ending == 'rcm':
                        controller.rcm_point[:] += [.002, 0, 0]
                return True
            def publish_target(self, q): commands.append(q.copy())
            def close(self, **kwargs): pass

        worker = Mock(error=None)
        def latest():
            master_position = np.array([.001, 0, 0]) if len(commands) >= 65 else np.zeros(3)
            return (Omega7Sample(clock[0], 0, master_position, np.eye(3), .02,
                                 True, 1000, True), clock[0], 1000, [])
        worker.latest.side_effect = latest
        context = Mock()
        context.__enter__ = Mock(return_value=worker)
        context.__exit__ = Mock(return_value=False)

        def update(*args, **kwargs):
            requested = origin.copy()
            if len(commands) >= 65 and ending == 'move':
                requested += [.001, 0, 0]
            targets.requested_position = requested
            targets.position = requested.copy()
            # Wrist commands must still advance during stationary rigid hold.
            if len(commands) >= 40:
                controller.endpoint_target[0] = initial_q[7] + .05
            return not (len(commands) >= 65 and ending == 'release')

        def sleep(dt): clock[0] += dt
        with patch.object(runtime, 'SceneOutput', return_value=output), \
                patch.object(runtime.ros, 'is_shutdown', side_effect=lambda: len(commands) >= 80), \
                patch.object(runtime.ros, 'logerr'), \
                patch.object(runtime.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(runtime.time, 'perf_counter', side_effect=lambda: clock[0]), \
                patch.object(runtime.time, 'sleep', side_effect=sleep), \
                patch.object(targets, 'update', side_effect=update), \
                patch.object(controller, 'solve', wraps=controller.solve) as solve:
            failure = None
            try:
                runtime.run_hardware_loop(model, data, controller, targets, config, None,
                                          Adapter(), worker_factory=lambda *a: context)
            except RuntimeError as exc:
                failure = str(exc)
            solves = solve.call_count
        return commands, rows, solves, failure

    def test_continuous_loop_keeps_solving_when_master_is_quiet(self):
        for ramp in (True, False):
            commands, rows, solves, failure = self.run_loop(ramp, hold_enabled=False)
            self.assertIsNone(failure)
            self.assertEqual(len(commands), 80)
            self.assertEqual(solves, 80)
            self.assertFalse(any(row['stationary_hold'] for row in rows))

    def test_real_loop_freezes_commands_and_insertion_but_not_wrist_then_resumes(self):
        for ramp in (True, False):
            with self.subTest(ramp=ramp):
                commands, rows, solves, failure = self.run_loop(ramp)
                self.assertIsNone(failure)
                held = [i for i, r in enumerate(rows) if r['stationary_hold']]
                self.assertGreater(len(held), 25)
                # Entry itself preserves the previous command exactly.
                np.testing.assert_array_equal(commands[held[0]], commands[held[0] - 1])
                for index in held:
                    np.testing.assert_array_equal(commands[index], commands[held[0]])
                    self.assertEqual(rows[index]['virtual_joint_target'][0],
                                     rows[held[0]]['virtual_joint_target'][0])
                self.assertNotEqual(rows[held[-1]]['virtual_joint_target'][1],
                                    rows[held[0]]['virtual_joint_target'][1])
                self.assertFalse(rows[65]['stationary_hold'])
                self.assertTrue(rows[65]['active'])
                self.assertEqual(solves, len(rows) - len(held))
                self.assertGreater(np.max(np.abs(commands[66] - commands[64])), 1e-6)
                for index in range(65, len(rows)):
                    self.assertTrue(np.all(np.abs(commands[index] - rows[index]['actual_joints'])
                                           <= (STEP_LIMITS[:6]
                                               * 3.0)
                                           + 1e-12))

    def test_health_checks_still_stop_publication_during_hold(self):
        for ending, message in (('stale', '反馈陈旧'), ('rcm', '静止保持偏差超限')):
            with self.subTest(ending=ending):
                commands, rows, _, failure = self.run_loop(ending=ending)
                self.assertIn(message, failure)
                self.assertEqual(len(commands), 55)
                self.assertTrue(rows[-1]['stationary_hold'])

    def test_clutch_release_leaves_hold_and_latches_measured_pose(self):
        commands, rows, _, failure = self.run_loop(ending='release')
        self.assertIsNone(failure)
        self.assertTrue(rows[64]['stationary_hold'])
        self.assertFalse(rows[65]['stationary_hold'])
        self.assertFalse(rows[65]['active'])
        for command in commands[66:]:
            np.testing.assert_array_equal(command, commands[65])


if __name__ == '__main__':
    unittest.main()
