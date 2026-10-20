"""Timing regressions using the real hardware loop with fake I/O."""
from builtin_interfaces.msg import Time

def make_stamp(value):
    if not np.isfinite(value):
        return Time()
    ns = round(value * 1e9)
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)

import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

from test_hardware_runtime import scene, runtime, DecoupledOmegaTargets, Omega7Sample
import run_pose_gated_rcm as gate


class FeedbackPacingTest(unittest.TestCase):
    def test_feedback_age_accepts_72ms_and_99ms_but_rejects_101ms(self):
        for age, accepted in ((.0722, True), (.099, True), (.101, False)):
            with self.subTest(age=age):
                buffer = gate.JointStateBuffer(["joint"])
                message = Mock(position=[.1])
                message.name = ["joint"]

                message.header.stamp = make_stamp(20. - age)
                with patch.object(gate.ros, "now") as now, \
                        patch.object(gate.time, "monotonic", return_value=100.), \
                        patch.object(gate.ros, "logwarn_throttle"):
                    now.return_value = make_stamp(20.)
                    buffer.callback(message)
                self.assertEqual(buffer.latest() is not None, accepted)
                if accepted:
                    self.assertAlmostEqual(buffer.latest()[1], 100. - age)

    def test_callback_processing_delay_cannot_refresh_source_age(self):
        buffer = gate.JointStateBuffer(["joint"])
        message = Mock(position=[.1])
        message.name = ["joint"]

        message.header.stamp = make_stamp(19.99)
        with patch.object(gate.ros, "now") as now, \
                patch.object(gate.time, "monotonic", side_effect=[100., 100.13]):
            now.return_value = make_stamp(20.)
            buffer.callback(message)
            self.assertAlmostEqual(buffer.latest()[1], 99.99)
            diagnostic = buffer.diagnostics()
        self.assertAlmostEqual(diagnostic["accepted_source_age_ms"], 140.)
        self.assertAlmostEqual(diagnostic["latest_callback"]["callback_age_ms"], 130.)

    def test_stale_callback_diagnostic_does_not_replace_valid_feedback(self):
        buffer = gate.JointStateBuffer(["joint"])
        message = Mock(position=[.1])
        message.name = ["joint"]

        message.header.stamp = make_stamp(19.99)
        with patch.object(gate.ros, "now") as now, \
                patch.object(gate.time, "monotonic", return_value=100.), \
                patch.object(gate.ros, "logwarn_throttle"):
            now.return_value = make_stamp(20.)
            buffer.callback(message)
            previous = buffer.latest()

            message.header.stamp = make_stamp(19.861)
            buffer.callback(message)
            diagnostic = buffer.diagnostics()
            self.assertEqual(buffer.latest()[1:], previous[1:])
            self.assertEqual(diagnostic["rejected_age_count"], 1)
            self.assertFalse(diagnostic["latest_callback"]["accepted"])
            self.assertAlmostEqual(diagnostic["latest_callback"]["source_age_ms"], 139.)

    def test_source_age_and_reordered_feedback_cannot_refresh_watchdog(self):
        buffer = gate.JointStateBuffer(["joint"])
        message = Mock(name=["joint"], position=[.1])
        message.name = ["joint"]

        with patch.object(gate.ros, "now") as now, \
                patch.object(gate.time, "monotonic", return_value=100.), \
                patch.object(gate.ros, "logwarn_throttle"):
            now.return_value = make_stamp(20.)
            message.header.stamp = make_stamp(19.96)
            buffer.callback(message)
            self.assertAlmostEqual(buffer.latest()[1], 99.96)
            sequence = buffer.latest()[2]
            for stamp in (19.96, 19.95, 19.8, 20.01, 0., float("nan")):
                message.header.stamp = make_stamp(stamp)
                buffer.callback(message)
                self.assertEqual(buffer.latest()[2], sequence)

    def test_ros2_new_source_stamp_is_new_frame_without_header_sequence(self):
        from sensor_msgs.msg import JointState
        buffer = gate.JointStateBuffer(["joint"])
        message = JointState(name=["joint"], position=[.1])
        with patch.object(gate.ros, "now", return_value=make_stamp(20.)), \
                patch.object(gate.time, "monotonic", return_value=100.):
            message.header.stamp = make_stamp(19.97)
            buffer.callback(message)
            first = buffer.latest()
            buffer.callback(message)
            self.assertEqual(buffer.latest()[1:], first[1:])
            message.header.stamp = make_stamp(19.98)
            buffer.callback(message)
            self.assertEqual(buffer.latest()[2], first[2] + 1)
            self.assertAlmostEqual(buffer.latest()[1], 99.98)

    def test_100hz_upper_loop_solves_once_per_50hz_feedback_and_releases_immediately(self):
        model, data, controller, config = scene()
        targets = DecoupledOmegaTargets(config, controller)
        clock = [1.0]
        commands, rows = [], []

        class Adapter:
            last_physical_target = None
            last_feedback_received = None
            def freeze_mapping(self): pass
            def start(self, *args, **kwargs): pass
            def sync_feedback(self, *args, **kwargs):
                self.last_feedback_received = time.monotonic()
                return len(commands) % 2 == 0
            def publish_target(self, values): commands.append(values.copy())
            def close(self, **kwargs): pass

        class Worker:
            error = None
            def __init__(self, *args): pass
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def latest(self):
                # Acquisition may occur after the control tick began. Its age
                # must be measured at consumption, not at that earlier tick.
                clock[0] += .002
                return (Omega7Sample(clock[0] - .0005, 0, np.zeros(3), np.eye(3),
                                     .02, True, 1000, True), clock[0], 1000, [])

        output = Mock(events=[])
        output.record.side_effect = rows.append
        def update(*args, **kwargs):
            # Release on an intervening tick without new feedback.
            return len(commands) < 7
        def sleep(dt): clock[0] += dt
        measured = controller.read_q()[:6].copy()
        with patch.object(runtime, "SceneOutput", return_value=output), \
                patch.object(runtime.ros, "is_shutdown", side_effect=lambda: len(commands) >= 10), \
                patch.object(runtime.time, "perf_counter", side_effect=lambda: clock[0]), \
                patch.object(runtime.time, "sleep", side_effect=sleep), \
                patch.object(targets, "update", side_effect=update), \
                patch.object(controller, "solve", wraps=controller.solve) as solve:
            targets.position += np.array([.001, 0, 0])
            runtime.run_hardware_loop(model, data, controller, targets, config,
                                      None, Adapter(), worker_factory=Worker, debug=True)
        self.assertEqual(solve.call_count, 4)
        for index in (1, 3, 5):
            np.testing.assert_array_equal(commands[index], commands[index - 1])
        np.testing.assert_array_equal(commands[7], measured)
        self.assertEqual([row["feedback_updated"] for row in rows], [True, False] * 5)
        self.assertEqual([row["solver_ran"] for row in rows],
                         [True, False, True, False, True, False, True, False, False, False])
        for row in rows:
            self.assertGreater(row["input_stamp"], row["stamp"])
            self.assertAlmostEqual(row["input_age_ms"], .5)
            self.assertLessEqual(row["input_read_stamp"], row["publish_start_stamp"])
            self.assertLessEqual(row["publish_start_stamp"], row["publish_end_stamp"])
            np.testing.assert_array_equal(row["solver_input_q"][:6], measured)
            if row["solver_ran"]:
                np.testing.assert_array_equal(row["solver_output_q"][:6], row["rcm_joint_target"])
                self.assertLessEqual(row["solver_start_stamp"], row["solver_end_stamp"])
                self.assertLessEqual(row["solver_end_stamp"], row["publish_start_stamp"])
            else:
                self.assertIsNone(row["solver_output_q"])
                self.assertIsNone(row["solver_start_stamp"])


if __name__ == "__main__":
    unittest.main()
