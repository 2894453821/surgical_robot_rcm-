"""Protection tests with fake I/O; never enable or connect to a robot."""
import time
import json
import unittest
from unittest.mock import Mock, patch
import numpy as np
from test_hardware_runtime import scene, runtime, DecoupledOmegaTargets, Omega7Sample
from run_pose_gated_rcm import AuboRcmHardwareAdapter


class HardwareHealthTest(unittest.TestCase):
    def test_protective_close_requests_driver_fault_latch_once(self):
        adapter = AuboRcmHardwareAdapter.__new__(AuboRcmHardwareAdapter)
        adapter._closed = False
        adapter._source_timer = None
        adapter._mode = "RCM ServoJ"
        adapter.control_publisher = Mock()
        adapter._status_subscriber = Mock()
        with patch("run_pose_gated_rcm.time.sleep"):
            adapter.close(fault_reason="feedback stale")
            adapter.close(fault_reason="feedback stale")
        adapter.control_publisher.publish.assert_called_once_with("fault_rcm_control")
        self.assertFalse(adapter._started)

    def test_feedback_age_fails_closed(self):
        _, _, controller, _ = scene()
        with patch.object(runtime.time, "monotonic", return_value=100.):
            runtime.assert_hardware_health(controller, 99.98)
            runtime.assert_hardware_health(controller, 99.9278)  # 72.2 ms is now accepted.
            runtime.assert_hardware_health(controller, 99.901)
            for received in (None, 99.899, 99.786, float("nan"), 101.):
                with self.subTest(received=received), self.assertRaises(RuntimeError):
                    runtime.assert_hardware_health(controller, received)

    def test_rcm_abort_is_separate_from_recovery(self):
        controller = Mock()
        controller.axis_error_vector.return_value = np.array([.0006, 0, 0])
        runtime.assert_hardware_health(controller, time.monotonic())
        for error in (runtime.RCM_ABORT_ERROR_M * 1.01, .01559, float("nan")):
            controller.axis_error_vector.return_value = np.array([error, 0, 0])
            with self.subTest(error=error), self.assertRaisesRegex(RuntimeError, "模型轴线偏差"):
                runtime.assert_hardware_health(controller, time.monotonic())

    def test_abort_log_uses_configured_threshold(self):
        controller = Mock()
        controller.axis_error_vector.return_value = np.array([.011, 0, 0])
        with self.assertRaisesRegex(RuntimeError, "上限 10 mm"):
            runtime.assert_hardware_health(controller, time.monotonic())
        with patch.object(runtime, "RCM_ABORT_ERROR_M", .001):
            with self.assertRaisesRegex(RuntimeError, "上限 1 mm"):
                runtime.assert_hardware_health(controller, time.monotonic())

    def test_no_publish_after_post_mapping_health_failure(self):
        model, data, controller, config = scene()
        targets = DecoupledOmegaTargets(config, controller)
        adapter = Mock(last_feedback_received=None)
        adapter.sync_feedback.side_effect = lambda *a, **kw: setattr(adapter, "last_feedback_received", time.monotonic())
        output = Mock(events=[])
        worker = Mock(error=None)
        worker.latest.side_effect = lambda: (
            Omega7Sample(time.perf_counter(), 0, np.zeros(3), np.eye(3), .02, False, 1000, True),
            time.perf_counter(), 1000, [0] * 16)
        context = Mock()
        context.__enter__ = Mock(return_value=worker)
        cleanup_order = []
        adapter.close.side_effect = lambda **kwargs: cleanup_order.append("driver_stop")
        context.__exit__ = Mock(side_effect=lambda *args: cleanup_order.append("omega_cleanup") or False)

        def corrupt(*args, **kwargs):
            controller.rcm_point += np.array([2 * runtime.RCM_ABORT_ERROR_M, 0, 0])
            return False

        with patch.object(runtime, "SceneOutput", return_value=output), \
                patch.object(runtime.ros, "is_shutdown", return_value=False), \
                patch.object(runtime.ros, "logerr") as log, \
                patch.object(targets, "update", side_effect=corrupt):
            with self.assertRaisesRegex(RuntimeError, "模型轴线偏差"):
                runtime.run_hardware_loop(model, data, controller, targets, config,
                                          None, adapter, worker_factory=lambda *a: context)
        adapter.publish_target.assert_not_called()
        adapter.close.assert_called_once()
        output.close.assert_called_once()
        log.assert_called_once()
        self.assertEqual(cleanup_order, ["driver_stop", "omega_cleanup"])
        diagnostic = json.loads(log.call_args.args[2])
        self.assertEqual(diagnostic["stage"], "virtual_joints_and_health")
        self.assertIn("mapping_ms", diagnostic["completed_stage_ms"])


if __name__ == "__main__":
    unittest.main()
