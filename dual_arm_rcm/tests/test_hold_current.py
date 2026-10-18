from builtin_interfaces.msg import Time
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

path = Path(__file__).resolve().parents[2] / "aubo_rcm_driver_v1/scripts/hold_current_test.py"
spec = importlib.util.spec_from_file_location("hold_current", path)
hold = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hold)


class HoldCurrentTest(unittest.TestCase):
    def make_tester(self):
        with patch.object(hold.ros, "Publisher"), patch.object(hold.ros, "Subscriber"):
            return hold.HoldCurrent()

    def test_holds_fixed_pose_even_when_feedback_changes(self):
        tester = self.make_tester()
        tester.latest = [.1] * 6
        tester.last_rx = 100.
        with patch.object(hold.time, "monotonic", return_value=100.01), \
                patch.object(hold.ros, "now", return_value=Time(sec=10)):
            self.assertTrue(tester.publish_target())
            tester.latest = [.2] * 6
            self.assertTrue(tester.publish_target())
        sent = tester.target_pub.publish.call_args_list
        self.assertEqual(list(sent[0].args[0].position), [.1] * 6)
        self.assertEqual(list(sent[1].args[0].position), [.1] * 6)

    def test_competing_writer_rejected_before_any_command(self):
        tester = self.make_tester()
        master = Mock()
        master.getSystemState.return_value = (1, "ok", [[], [], []])
        with patch.object(hold.ros, "assert_command_sources", side_effect=RuntimeError("only publisher")), patch.object(hold.ros, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "only publisher"):
                tester.run()
        tester.target_pub.publish.assert_not_called()
        tester.control_pub.publish.assert_not_called()
        self.assertFalse(tester.enable_requested)


if __name__ == "__main__":
    unittest.main()
