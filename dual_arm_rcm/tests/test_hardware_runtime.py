"""Offline tests: no ROS master, SDK, device, GUI or motion publisher is opened."""

from builtin_interfaces.msg import Time
import json
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import hardware_rcm_runtime as runtime
from decoupled_rcm_controller import DecoupledRCMController, DecoupledOmegaTargets
from input_devices.omega7_reader import Omega7Sample
from run_left_rcm_control import load_scene
from run_pose_gated_rcm import AuboRcmHardwareAdapter


def scene():
    model, data, _ = load_scene()
    reference = json.loads((ROOT / "config" / "right_rcm_reference.json").read_text())
    for index, value in enumerate(reference["joint_positions_rad"], 1):
        data.joint(f"right_j{index}").qpos[0] = value
    data.joint("right_ee_line").qpos[0] = reference["line_position_m"]
    runtime.forward_kinematics(model, data)
    bottom = data.site("right_ee_cyl_bottom").xpos.copy()
    top = data.site("right_ee_cyl_top").xpos.copy()
    config = json.loads((ROOT / "config" / "omega7_hardware_migration.json").read_text())
    rcm = dict(shaft_bottom_site="right_ee_cyl_bottom", shaft_top_site="right_ee_cyl_top",
               shaft_interpolation_mu=reference["shaft_interpolation_mu"],
               point_world_m=bottom + reference["shaft_interpolation_mu"] * (top - bottom))
    controller = DecoupledRCMController(model, data, rcm, response_config=config, side="right")
    return model, data, controller, config


class HardwareRuntimeTest(unittest.TestCase):
    def test_viewer_gets_latest_row_while_trace_keeps_all_rows(self):
        from collections import deque
        output = runtime.SceneOutput.__new__(runtime.SceneOutput)
        output.stop = Mock()
        output.stop.wait.side_effect = [False, True]
        output.stop.is_set.return_value = False
        output.latest = None
        output.rows = deque([{"stamp": 1., "sequence": 1},
                             {"stamp": 1.01, "sequence": 2},
                             {"stamp": 1.02, "sequence": 3}])
        output.signals = Mock()
        trace = Mock()
        with patch.object(runtime.ros, "is_shutdown", return_value=False), \
                patch.object(runtime.time, "monotonic", return_value=1.):
            output._publish_loop(trace)
        self.assertEqual(trace.handle.call_count, 3)
        output.signals.publish.assert_called_once()
        self.assertEqual(json.loads(output.signals.publish.call_args.args[0])["sequence"], 3)

    def test_ads_wait_does_not_block_aubo_and_ads_failure_stops_runtime(self):
        from line_ads import AsyncLineAds
        from test_line_ads_async import Sender, await_condition
        for fails in (False, True):
            with self.subTest(fails=fails):
                model, data, controller, config = scene()
                targets = DecoupledOmegaTargets(config, controller)
                sender = Sender()
                if fails:
                    sender.failure = RuntimeError("injected ADS timeout")
                ads = AsyncLineAds({}, sender=sender, clock=lambda: 10.)
                commands, closures, rows = [], [], []

                class Adapter:
                    last_physical_target = None
                    last_feedback_received = None
                    def freeze_mapping(self): pass
                    def start(self, *args, **kwargs): pass
                    def sync_feedback(self, *args, **kwargs):
                        self.last_feedback_received = time.monotonic()
                        return True
                    def publish_target(self, values):
                        commands.append(values.copy())
                        # AUBO publication is reached while the SDK write waits.
                        if not sender.entered.wait(1):
                            raise AssertionError("ADS writer did not start")
                        if len(commands) == 1 and fails:
                            sender.release.set()
                            await_condition(lambda: ads.error is not None)
                    def close(self, **kwargs):
                        closures.append(kwargs)
                        sender.release.set()

                class Worker:
                    error = None
                    def __init__(self, *args): pass
                    def __enter__(self): return self
                    def __exit__(self, *args): pass
                    def latest(self):
                        now = time.perf_counter()
                        return Omega7Sample(now, 0, np.zeros(3), np.eye(3), .02,
                                            False, 500, True), now, 500, [0]*16

                class Output:
                    events = []
                    def __init__(self, **kwargs): pass
                    def capture(self, *args): pass
                    def record(self, row): rows.append(row)
                    def close(self): pass

                try:
                    with patch.object(runtime, "create_line_ads", return_value=ads), \
                            patch.object(targets, "update", return_value=True), \
                            patch.object(runtime, "SceneOutput", Output), \
                            patch.object(runtime.ros, "logerr"), \
                            patch.object(runtime.ros, "is_shutdown",
                                         side_effect=lambda: len(commands) >= 3):
                        if fails:
                            with self.assertRaisesRegex(RuntimeError, "injected ADS timeout"):
                                runtime.run_hardware_loop(model, data, controller, targets,
                                    config, None, Adapter(), worker_factory=Worker)
                        else:
                            runtime.run_hardware_loop(model, data, controller, targets,
                                config, None, Adapter(), worker_factory=Worker)
                    self.assertEqual(len(commands), 1 if fails else 3)
                    self.assertEqual(len(sender.values), 1)  # Pending dropped on stop.
                    self.assertTrue(sender.closed)
                    self.assertFalse(ads.thread.is_alive())
                    self.assertEqual(bool(closures[0].get("fault_reason")), fails)
                    self.assertIn("aubo_publish_ms", rows[0])
                finally:
                    ads.stop()
                    sender.release.set()
                    ads.close()

    def test_virtual_increment_does_not_accumulate_velocity_lead(self):
        model, data, controller, _ = scene()
        controller.position_gain = 0
        controller.hardware_virtual_reference = True
        controller.reference_increment = np.array([0.00001, 0., 0.])
        controller.target_velocity_m_s[:] = [0.1, 0.2, 0.3]
        controller.target_velocity_feedforward_s = .04
        first = controller.solve(controller.current_tip_pose()[0])
        controller.target_velocity_feedforward_s = 0
        second = controller.solve(controller.current_tip_pose()[0])
        self.assertTrue(first.success and second.success)
        np.testing.assert_array_equal(first.q_target, second.q_target)
        before = controller.current_tip_pose()[0].copy()
        runtime.advance_virtual_joints(controller, first.q_target, include_arm=True)
        np.testing.assert_allclose(controller.current_tip_pose()[0] - before,
                                   controller.reference_increment, atol=1e-7)

    def test_virtual_reference_lead_guard(self):
        runtime.assert_reference_lead(np.full(6, .019), np.zeros(6), .02)
        for value in (.021, float("nan")):
            with self.assertRaisesRegex(RuntimeError, "虚拟参考"):
                runtime.assert_reference_lead(np.full(6, value), np.zeros(6), .02)
        self.assertAlmostEqual(runtime.assert_reference_lead(
            np.full(6, .021), np.zeros(6), None), .021)
        with self.assertRaisesRegex(RuntimeError, "非有限"):
            runtime.assert_reference_lead(np.full(6, float("nan")), np.zeros(6), None)

    def test_virtual_loop_isolates_feedback_and_realigns_after_release(self):
        self.check_virtual_loop("incremental")

    def test_target_loop_isolates_feedback_and_realigns_after_release(self):
        self.check_virtual_loop("target")

    def check_virtual_loop(self, tracking_mode):
        model, data, controller, config = scene()
        config = dict(config, hardware_solver_state_mode="virtual_reference",
                      hardware_virtual_reference_tracking_mode=tracking_mode,
                      hardware_stationary_hold_enabled=False,
                      hardware_virtual_reference_max_lead_rad=None)
        controller.position_gain = 0
        targets = DecoupledOmegaTargets(config, controller)
        commands, solver_inputs, rows, measurements = [], [], [], []
        origin = controller.read_q().copy()
        active_cycles = [True, True, False, False, True, True]
        original_solve = controller.solve

        def solve(*args):
            solver_inputs.append(controller.read_q().copy())
            return original_solve(*args)

        def update(*args, **kwargs):
            active = active_cycles[len(commands)]
            controller.reference_increment = np.array([1e-5, 0., 0.]) if active else np.zeros(3)
            return active

        class Adapter:
            last_physical_target = None
            last_feedback_received = None
            def freeze_mapping(self): pass
            def start(self, *args, **kwargs): pass
            def sync_feedback(self, *args, **kwargs):
                self.last_feedback_received = time.monotonic()
                data.qpos[controller.qpos_addresses[:6]] = origin[:6]
                data.qpos[controller.qpos_addresses[0]] += (len(commands) + 1) * 1e-5
                runtime.forward_kinematics(model, data)
                measurements.append(controller.read_q().copy())
                # Virtual integration is independent of fresh-frame gating.
                return len(commands) % 2 == 0
            def publish_target(self, values): commands.append(values.copy())
            def close(self, **kwargs): pass

        class Worker:
            error = None
            def __init__(self, *args): pass
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def latest(self):
                now = time.perf_counter()
                return Omega7Sample(now, 0, np.zeros(3), np.eye(3), .02,
                                    False, 1000, True), now, 1000, [0] * 16

        class Output:
            events = []
            def __init__(self, **kwargs): pass
            def capture(self, *args): pass
            def record(self, row): rows.append(row)
            def close(self): pass

        with patch.object(runtime, "SceneOutput", Output), \
                patch.object(runtime.ros, "is_shutdown", side_effect=lambda: len(commands) >= 6), \
                patch.object(targets, "update", side_effect=update), \
                patch.object(controller, "solve", side_effect=solve):
            runtime.run_hardware_loop(model, data, controller, targets, config,
                                      None, Adapter(), worker_factory=Worker)
        self.assertEqual(len(solver_inputs), 4)
        np.testing.assert_allclose(solver_inputs[1][:6], commands[0], atol=1e-14)
        np.testing.assert_allclose(solver_inputs[2][:6], measurements[5][:6], atol=1e-14)
        np.testing.assert_array_equal(commands[2], commands[3])
        for row, measured in zip(rows, measurements[1:]):
            np.testing.assert_array_equal(row["actual_joints"], measured[:6])
            self.assertEqual(row["solver_state_mode"], "virtual_reference")
            self.assertEqual(row["virtual_reference_tracking_mode"], tracking_mode)

        original_sync = Adapter.sync_feedback
        for fault in ("stale", "rcm"):
            with self.subTest(fault=fault):
                commands.clear()
                def bad_feedback(adapter, *args, **kwargs):
                    result = original_sync(adapter, *args, **kwargs)
                    # Inject only after a healthy startup and one command, so
                    # a healthy virtual reference already exists.
                    if commands:
                        if fault == "stale":
                            adapter.last_feedback_received -= 1.0
                        else:
                            data.qpos[controller.qpos_addresses[0]] += .5
                            runtime.forward_kinematics(model, data)
                    return result
                with patch.object(runtime, "SceneOutput", Output), \
                        patch.object(runtime.ros, "is_shutdown", side_effect=lambda: len(commands) >= 6), \
                        patch.object(runtime.ros, "logerr"), \
                        patch.object(targets, "update", side_effect=update), \
                        patch.object(Adapter, "sync_feedback", bad_feedback), \
                        self.assertRaisesRegex(RuntimeError, "RCM 保护退出"):
                    runtime.run_hardware_loop(model, data, controller, targets, config,
                                              None, Adapter(), worker_factory=Worker)
                self.assertEqual(len(commands), 1)

    def test_command_trace_preserves_wire_stamp_and_physical_coordinates(self):
        adapter = AuboRcmHardwareAdapter.__new__(AuboRcmHardwareAdapter)
        adapter._mode = "RCM ServoJ"
        adapter._frozen_mapping = (np.array([-1., 1., -1., 1., -1., 1.]),
                                   np.full(6, .1))
        adapter.feedback_joint_names = [f"joint_{i}" for i in range(6)]
        adapter.command_publisher = Mock()
        model_target = np.arange(6) * .01
        with patch("run_pose_gated_rcm.ros.now", return_value=Time(sec=42, nanosec=123)):
            adapter.publish_target(model_target)
        sent = adapter.command_publisher.publish.call_args.args[0]
        np.testing.assert_array_equal(sent.position, adapter._frozen_mapping[0] * (model_target - .1))
        np.testing.assert_array_equal(adapter.last_physical_target, sent.position)
        self.assertEqual(adapter.last_command_stamp_ros_s, runtime.ros.stamp_seconds(sent.header.stamp))

    def test_driver_timing_recorded_once_per_update(self):
        from collections import deque
        output = runtime.SceneOutput.__new__(runtime.SceneOutput)
        output.rows = deque(maxlen=3)
        output.record_sequence = 0
        output.servo_target = None
        output.driver_timing = output._last_recorded_driver_timing = None
        message = Mock(data='{"feedback_sequence": 123, "servo_rpc_ms": 1.2}')
        output._driver_timing_callback(message)
        output.record({"stamp": 1.})
        output.record({"stamp": 1.01})
        self.assertEqual(output.rows[0]["driver_timing_update"]["values"]["feedback_sequence"], 123)
        self.assertNotIn("driver_timing_update", output.rows[1])
        output._driver_timing_callback(Mock(data="invalid"))
        output.record({"stamp": 1.02})
        self.assertNotIn("driver_timing_update", output.rows[2])

    def test_trace_retains_servo_snapshot_from_control_cycle(self):
        from collections import deque
        output = runtime.SceneOutput.__new__(runtime.SceneOutput)
        output.rows = deque(maxlen=2)
        output.record_sequence = 0
        output.driver_timing = None
        output._last_recorded_driver_timing = None
        output.servo_target = {"position": [0.1] * 6, "received": 1.0}
        output.record({"stamp": 1.01})
        output.servo_target = {"position": [0.2] * 6, "received": 1.02}
        output.record({"stamp": 1.03})
        # Slow observation must not attach a future Servo target to an old row.
        self.assertEqual(output.rows[0]["servo_target_latest_at_record"]["received"], 1.0)
        output.record({"stamp": 1.04})
        self.assertEqual([row["sequence"] for row in output.rows], [2, 3])

    def test_source_guard_allows_observers_but_rejects_second_writer(self):
        adapter = AuboRcmHardwareAdapter.__new__(AuboRcmHardwareAdapter)
        endpoint = lambda name: Mock(node_namespace="/", node_name=name)
        node = Mock()
        node.get_fully_qualified_name.return_value = "/pose_gated_rcm"
        node.get_publishers_info_by_topic.side_effect = lambda topic: [
            endpoint("aubo_i5_joint_reader" if topic.endswith("joint_states") else "pose_gated_rcm")]
        node.get_subscriptions_info_by_topic.return_value = [
            endpoint("aubo_i5_joint_reader"), endpoint("observer")]
        with patch.object(runtime.ros, "_node", node):
            adapter._check_sources()
            adapter._assert_sources()
            # Two DDS endpoints with identical node names must still fail.
            node.get_publishers_info_by_topic.return_value = [endpoint("pose_gated_rcm")] * 2
            node.get_publishers_info_by_topic.side_effect = None
            adapter._check_sources()
            with self.assertRaisesRegex(RuntimeError, "competing command publisher"):
                adapter._assert_sources()

    def test_stale_feedback_fails_before_target_generation(self):
        adapter = AuboRcmHardwareAdapter.__new__(AuboRcmHardwareAdapter)
        adapter._started = False
        adapter.state_timeout_s = .25
        adapter.state_buffer = Mock()
        adapter.state_buffer.latest.return_value = (np.zeros(6), time.monotonic() - 1, 1)
        with self.assertRaisesRegex(RuntimeError, "反馈超时"):
            adapter.sync_feedback(None, None, None, kinematic=True)

    def test_blocked_observer_does_not_block_control(self):
        model, data, controller, config = scene()
        targets = DecoupledOmegaTargets(config, controller)
        blocked, release = threading.Event(), threading.Event()
        commands = []

        class Publisher:
            def __init__(self, *args, **kwargs): pass
            def publish(self, *args):
                blocked.set()
                release.wait(5)

        class Adapter:
            last_physical_target = None
            last_feedback_received = None
            closed = False
            def freeze_mapping(self): pass
            def start(self, *args, **kwargs): pass
            def sync_feedback(self, *args, **kwargs):
                self.last_feedback_received = time.monotonic()
                return True
            def publish_target(self, values): commands.append(time.perf_counter())
            def close(self): self.closed = True

        class Worker:
            error = None
            def __init__(self, *args): pass
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def latest(self):
                now = time.perf_counter()
                return Omega7Sample(now, 0, np.zeros(3), np.eye(3), .02,
                                    False, 1000, True), now, 1000, [0] * 16

        adapter = Adapter()
        begin = time.perf_counter()
        try:
            with patch.object(runtime.ros, "Publisher", Publisher), \
                    patch.object(runtime.ros, "Subscriber", return_value=Mock()), \
                    patch.object(runtime.ros, "is_shutdown", side_effect=lambda: len(commands) >= 40):
                runtime.run_hardware_loop(model, data, controller, targets, config,
                                          None, adapter, worker_factory=Worker)
                self.assertTrue(blocked.is_set())
                self.assertTrue(adapter.closed)
                self.assertEqual(len(commands), 40)
                self.assertLess(time.perf_counter() - begin, 2.0)
        finally:
            release.set()

    def test_measured_kinematics_converges_without_physics(self):
        model, data, controller, _ = scene()
        origin = controller.current_tip_pose()[0]
        desired = origin + np.array([.002, -.001, .001])
        previous = controller.read_q()
        maximum_rcm = 0.0
        with patch.object(mujoco, "mj_step", side_effect=AssertionError("physics entered control")):
            for index in range(200):
                # Emulate 50 Hz measured arm feedback for a 100 Hz solver.
                if index % 2 == 0:
                    data.qpos[controller.qpos_addresses[:6]] = previous[:6]
                    runtime.forward_kinematics(model, data)
                result = controller.solve(desired)
                self.assertTrue(result.success)
                measured = controller.read_q()[:6].copy()
                runtime.advance_virtual_joints(controller, result.q_target)
                np.testing.assert_array_equal(measured, controller.read_q()[:6])
                previous = result.q_target
                maximum_rcm = max(maximum_rcm, np.linalg.norm(controller.axis_error_vector()))
            self.assertLess(np.linalg.norm(controller.current_tip_pose()[0] - desired), 0.0001)
            self.assertLess(maximum_rcm, 0.0005)

    def test_control_runs_without_viewer_and_latches_hold(self):
        model, data, controller, config = scene()
        targets = DecoupledOmegaTargets(config, controller)
        runtime.configure_hardware_response(controller, targets, 2., False)
        clock = [1.0]
        commands, stamps = [], []

        class Adapter:
            last_physical_target = None
            last_feedback_received = None
            def freeze_mapping(self): pass
            def start(self, *args, **kwargs): pass
            def sync_feedback(self, *args, **kwargs):
                self.last_feedback_received = time.monotonic()
                # Idle measured noise must never become a new arm hold target.
                data.qpos[controller.qpos_addresses[0]] += 1e-6
                runtime.forward_kinematics(model, data)
                return True
            def publish_target(self, values):
                commands.append(values.copy())
                stamps.append(clock[0])
            def close(self): self.closed = True

        class Worker:
            error = None
            def __init__(self, *args): pass
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def latest(self):
                sample = Omega7Sample(clock[0], 0, np.zeros(3), np.eye(3),
                                      .02, False, 1000, True)
                return sample, clock[0], 1000, [0] * 16

        class Output:
            events = []
            def __init__(self, **kwargs): pass
            def capture(self, *args): pass
            def record(self, *args): pass
            def close(self): pass

        adapter = Adapter()
        def sleep(dt): clock[0] += dt
        with patch.object(runtime, "SceneOutput", Output), \
                patch.object(runtime.ros, "is_shutdown", side_effect=lambda: len(commands) >= 50), \
                patch.object(runtime.time, "perf_counter", side_effect=lambda: clock[0]), \
                patch.object(runtime.time, "sleep", side_effect=sleep), \
                patch.object(mujoco, "mj_step", side_effect=AssertionError("physics entered control")):
            runtime.run_hardware_loop(model, data, controller, targets, config,
                                      None, adapter, worker_factory=Worker)
        self.assertTrue(adapter.closed)
        self.assertEqual(len(commands), 50)
        np.testing.assert_allclose(
            np.diff(stamps), 1.0 / config["hardware_control_rate_hz"], atol=1e-12)
        np.testing.assert_array_equal(commands, np.repeat([commands[0]], 50, axis=0))


if __name__ == "__main__":
    unittest.main()
