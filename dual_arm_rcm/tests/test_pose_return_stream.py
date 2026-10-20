"""No hardware/GUI: fixed-goal refresh, watchdog, fault latch and kinematics."""
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from pose_return_stream import PoseReturnStream
from pose_alignment_panel import PoseAlignmentPanel
from run_pose_gated_rcm import apply_aubo_pose, AuboRcmHardwareAdapter
from test_line_ads_async import await_condition
from test_hardware_runtime import scene


class PoseReturnStreamTest(unittest.TestCase):
    def test_adapter_has_one_publisher_and_joins_it_before_mode_exit(self):
        import run_pose_gated_rcm as entry
        adapter = AuboRcmHardwareAdapter.__new__(AuboRcmHardwareAdapter)
        adapter._lock = threading.Lock()
        adapter._control_status = ""
        adapter._started = False
        adapter._mode = None
        adapter._pose_stream = None
        adapter._source_timer = Mock()
        adapter._check_sources = adapter._assert_sources = Mock()
        adapter._pose_stream_guard = Mock(return_value=True)
        adapter.control_publisher = Mock()
        sent = []
        adapter.publish_physical_target = lambda q: sent.append(
            (threading.get_ident(), q.copy()))
        def control(command):
            with adapter._lock:
                adapter._control_status = ("ACTIVE|pose_return_slow"
                    if command == "enable_pose_return" else "INACTIVE|operator_request")
        adapter.control_publisher.publish.side_effect = control
        goal = np.arange(6, dtype=float)*.01
        with patch.object(entry.ros, "is_shutdown", return_value=False), \
                patch.object(entry.ros, "sleep", side_effect=lambda _: time.sleep(.001)), \
                patch.object(entry.ros, "logwarn"):
            try:
                adapter._start_mode("enable_pose_return", "ACTIVE|pose_return_slow",
                                    goal, "慢速自动回位")
                goal[:] = 100
                await_condition(lambda: len(sent) >= 2)
                adapter.stop_pose_return()
                self.assertIsNone(adapter._pose_stream)
                self.assertFalse(adapter._started)
                self.assertEqual(len(set(t for t, q in sent)), 1)
                self.assertNotEqual(sent[0][0], threading.get_ident())
                for _, q in sent:
                    np.testing.assert_array_equal(q, np.arange(6)*.01)
            finally:
                adapter._stop_pose_stream()

    def test_publishes_while_ui_has_not_completed_next_frame(self):
        clock = [10.]
        publish, fault = Mock(), Mock()
        stream = PoseReturnStream(publish, lambda: True, period_s=.005,
                                  clock=lambda: clock[0], on_error=fault)
        stream.start()
        try:
            # No UI tick or new feedback frame is required to refresh a fixed goal.
            await_condition(lambda: publish.call_count >= 3)
            stream.stop()
            count = publish.call_count
            time.sleep(.015)
            self.assertEqual(publish.call_count, count)
            fault.assert_not_called()
        finally:
            stream.stop()

    def test_frozen_ui_cannot_refresh_old_lease(self):
        clock = [10.]
        publish, fault = Mock(), Mock()
        stream = PoseReturnStream(publish, lambda: True, period_s=.005,
                                  clock=lambda: clock[0], on_error=fault)
        stream.start()
        try:
            await_condition(lambda: publish.call_count >= 1)
            clock[0] += .081
            await_condition(lambda: stream.error is not None)
            stream.stop()
            fault.assert_called_once()
            with self.assertRaisesRegex(RuntimeError, "心跳超时"):
                stream.touch()
        finally:
            stream.stop()

    def test_bad_feedback_or_driver_fault_prevents_next_publication(self):
        publish, fault = Mock(), Mock()
        guard = Mock(side_effect=RuntimeError("FAULT|pose_return_command_stale"))
        stream = PoseReturnStream(publish, guard, on_error=fault)
        stream.start()
        await_condition(lambda: stream.error is not None)
        stream.stop()
        publish.assert_not_called()
        fault.assert_called_once()

    def test_completion_ends_refresh_without_fault(self):
        publish, fault = Mock(), Mock()
        stream = PoseReturnStream(publish, lambda: False, on_error=fault)
        stream.start()
        stream.thread.join(1)
        self.assertFalse(stream.thread.is_alive())
        self.assertIsNone(stream.error)
        publish.assert_not_called()
        fault.assert_not_called()

    def test_panel_latches_fault_and_prevents_motion_actions(self):
        panel = PoseAlignmentPanel.__new__(PoseAlignmentPanel)
        for attr in ("auto_return_button", "confirm_button", "line_zero_button",
                     "auto_return_button_text", "status_var", "line_zero_status"):
            setattr(panel, attr, Mock())
        panel.line_zero_callback = Mock()
        panel.set_hardware_fault("FAULT|pose_return_command_stale")
        panel._confirm()
        panel._request_auto_return()
        panel._clear_line_command()
        panel.line_zero_callback.assert_not_called()
        self.assertFalse(panel.confirm_requested)
        self.assertFalse(panel.auto_return_requested)
        panel.confirm_button.state.assert_called_with(["disabled"])
        panel.update_display(None, None, None, None, True, 1.)
        self.assertFalse(panel.ready)
        self.assertIn("pose_return_command_stale", panel.status_var.set.call_args.args[0])

    def test_placement_kinematics_matches_full_forward(self):
        model, data, controller, config = scene()
        names = [f"right_j{i}" for i in range(1, 7)]
        q = controller.read_q()[:6] + np.array([.01, -.02, .01, 0, 0, .01])
        apply_aubo_pose(model, data, names, q)
        sites, rotations, contacts = data.site_xpos.copy(), data.site_xmat.copy(), data.ncon
        with patch("mujoco.mj_forward", side_effect=AssertionError("full dynamics")):
            apply_aubo_pose(model, data, names, q, kinematic=True)
        np.testing.assert_allclose(data.site_xpos, sites, atol=1e-12)
        np.testing.assert_allclose(data.site_xmat, rotations, atol=1e-12)
        self.assertEqual(data.ncon, contacts)

    def test_pose_guard_checks_feedback_age_and_completion(self):
        adapter = AuboRcmHardwareAdapter.__new__(AuboRcmHardwareAdapter)
        adapter._assert_sources = Mock()
        adapter._status = Mock(return_value="ACTIVE|pose_return_slow")
        adapter._closed = False
        adapter.state_buffer = Mock()
        adapter.state_buffer.latest.return_value = (np.zeros(6), time.monotonic()-1, 1)
        with self.assertRaisesRegex(RuntimeError, "反馈超时"):
            adapter._pose_stream_guard()
        adapter.state_buffer.latest.return_value = (np.zeros(6), time.monotonic(), 1)
        self.assertTrue(adapter._pose_stream_guard())
        adapter._status.return_value = "INACTIVE|pose_return_complete"
        self.assertFalse(adapter._pose_stream_guard())


if __name__ == "__main__":
    unittest.main()
