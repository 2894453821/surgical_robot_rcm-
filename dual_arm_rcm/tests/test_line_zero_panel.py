"""Pre-start line clear contracts; no display, PLC or robot connection."""
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from line_ads import clear_line_command, create_line_zero_callback
from pose_alignment_panel import PoseAlignmentPanel


class LineZeroTest(unittest.TestCase):
    def test_selected_version2_enables_callback_without_connecting(self):
        path = Path(__file__).resolve().parents[1] / "config" / "version2.json"
        with patch("line_ads.clear_line_command") as clear:
            callback = create_line_zero_callback(path, True, False)
            self.assertIsNotNone(callback)
            clear.assert_not_called()
            self.pyads.Connection.assert_not_called()
            callback()
            self.assertEqual(clear.call_args.args[0]["ip"], "192.168.0.7")
            self.assertTrue(clear.call_args.args[0]["enabled"])

    def test_shadow_and_preflight_do_not_read_or_enable_ads(self):
        for hardware, preflight in ((False, False), (True, True)):
            self.assertIsNone(create_line_zero_callback(
                "/nonexistent/config.json", hardware, preflight))
        path = Path(__file__).resolve().parents[1] / "config" / "omega7_hardware_migration.json"
        self.assertIsNone(create_line_zero_callback(path, True, False))

    def setUp(self):
        self.plc = Mock()
        self.factory = Mock(return_value=self.plc)
        self.settings = dict(enabled=True, ip="test", ams_net_id="test")
        self.pyads = Mock(PLCTYPE_BOOL="BOOL", PLCTYPE_LREAL="LREAL")
        patcher = patch.dict(sys.modules, pyads=self.pyads)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_single_line_write_and_readback(self):
        self.plc.read_by_name.side_effect = [False, False, False, 0.]
        clear_line_command(self.settings, self.factory)
        self.plc.write_by_name.assert_called_once_with(
            "MAIN.JointDataArray[0]", 0., "LREAL")
        self.plc.read_by_name.assert_called_with("MAIN.JointDataArray[0]", "LREAL")
        self.plc.close.assert_called_once()

    def test_each_plc_active_flag_prevents_write(self):
        for active_index in range(3):
            self.plc.reset_mock()
            self.plc.read_by_name.side_effect = [False] * active_index + [True]
            with self.assertRaisesRegex(RuntimeError, "拒绝清零"):
                clear_line_command(self.settings, self.factory)
            self.plc.write_by_name.assert_not_called()
            self.plc.close.assert_called_once()

    def test_failed_state_read_prevents_write(self):
        self.plc.read_by_name.side_effect = RuntimeError("timeout")
        with self.assertRaisesRegex(RuntimeError, "timeout"):
            clear_line_command(self.settings, self.factory)
        self.plc.write_by_name.assert_not_called()
        self.plc.close.assert_called_once()

    def test_failed_readback_is_not_success(self):
        for value in (1., float("nan"), float("inf")):
            self.plc.read_by_name.side_effect = [False, False, False, value]
            with self.assertRaisesRegex(RuntimeError, "读回不为 0"):
                clear_line_command(self.settings, self.factory)

    def test_disabled_config_does_not_connect(self):
        with self.assertRaises(RuntimeError):
            clear_line_command(dict(enabled=False), self.factory)
        self.factory.assert_not_called()

    def panel(self):
        panel = PoseAlignmentPanel.__new__(PoseAlignmentPanel)
        for name in ("closed", "confirm_requested", "auto_return_active",
                     "auto_return_requested"):
            setattr(panel, name, False)
        panel.root = Mock()
        panel.line_zero_callback = Mock()
        panel.line_zero_status = Mock()
        panel.line_zero_button = Mock()
        return panel

    @patch("pose_alignment_panel.messagebox.askyesno", return_value=True)
    def test_panel_blocks_after_rcm_confirm_and_during_return(self, confirm):
        for flag in ("closed", "confirm_requested", "auto_return_active",
                     "auto_return_requested"):
            panel = self.panel()
            setattr(panel, flag, True)
            panel._clear_line_command()
            panel.line_zero_callback.assert_not_called()
        confirm.assert_not_called()

    @patch("pose_alignment_panel.messagebox.askyesno", return_value=False)
    def test_cancel_does_not_write(self, confirm):
        panel = self.panel()
        panel._clear_line_command()
        panel.line_zero_callback.assert_not_called()

    @patch("pose_alignment_panel.messagebox.askyesno", return_value=True)
    def test_panel_displays_confirmed_success_or_error(self, confirm):
        panel = self.panel()
        panel._clear_line_command()
        panel.line_zero_callback.assert_called_once()
        panel.line_zero_status.set.assert_called_with("line发送值已清零（读回0）")
        panel.line_zero_callback.side_effect = RuntimeError("timeout")
        panel._clear_line_command()
        panel.line_zero_status.set.assert_called_with("line 清零失败：timeout")
        panel.line_zero_button.state.assert_called_with(["!disabled"])


if __name__ == "__main__":
    unittest.main()
