"""ADS contract tests using a fake PLC; never connect to hardware."""
import sys
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from line_ads import LineAds, create_line_ads
from line_ads_display import line_ads_text


class LineAdsTest(unittest.TestCase):
    def test_clutch_rebases_without_zeroing_or_replaying_released_motion(self):
        self.sender.start(.084)  # Actual PLC position: 12 mm.
        self.sender.rebase(.090)
        self.plc.write_by_name.assert_not_called()
        self.sender.publish(.090)
        self.assertAlmostEqual(self.sender.last_write["raw_value"], .24)
        self.sender.publish(.091)
        self.assertAlmostEqual(self.sender.last_write["raw_value"], .26)
        # New model origin does not replay the motion made while released.
        self.sender.rebase(.110)
        self.assertEqual(self.plc.write_by_name.call_count, 2)
        self.sender.publish(.110)
        self.assertAlmostEqual(self.sender.last_write["raw_value"], .26)
        self.sender.publish(.109)
        self.assertAlmostEqual(self.sender.last_write["raw_value"], .24)
        self.assertEqual(self.plc.read_by_name.call_count, 2)

    def test_multiplier_scales_entire_write_and_display(self):
        self.sender.config["output_multiplier"] = 20.
        self.sender.start(.084)
        self.sender.publish(.084)
        self.assertAlmostEqual(self.plc.write_by_name.call_args.args[1], 4.8)
        self.sender.publish(.085)
        self.assertAlmostEqual(self.plc.write_by_name.call_args.args[1], 5.2)
        self.assertAlmostEqual(self.sender.last_write["raw_value"], 5.2)
        self.assertAlmostEqual(self.sender.last_write["plc_target_mm"], 260.)
        self.assertAlmostEqual(self.sender.last_write["model_line_mm"], 85.)

    def test_invalid_multiplier_never_connects(self):
        for value in (0., -1., float("nan"), float("inf")):
            self.sender.config["output_multiplier"] = value
            with self.assertRaises(ValueError):
                self.sender.start(.084)
        self.sender.connection_factory.assert_not_called()

    def setUp(self):
        self.pyads = Mock(PLCTYPE_LREAL="LREAL")
        self.patch = patch.dict(sys.modules, pyads=self.pyads)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        self.plc = Mock()
        self.plc.get_handle.return_value = 123
        self.plc.read_by_name.side_effect = [50., 12.]
        self.sender = LineAds(dict(ip="test", ams_net_id="test", position_units_per_m=1000),
                              connection_factory=Mock(return_value=self.plc))

    def test_only_line_written_with_plc_gain_and_start_origin(self):
        self.sender.start(.084)
        self.plc.write_by_name.assert_not_called()
        self.sender.publish(.084)
        self.plc.write_by_name.assert_called_with("MAIN.JointDataArray[0]", .24, "LREAL", handle=123)
        self.sender.publish(.085)
        name, value, datatype = self.plc.write_by_name.call_args.args
        self.assertEqual((name, datatype), ("MAIN.JointDataArray[0]", "LREAL"))
        self.assertAlmostEqual(value, .26)  # +1 mm / K_line=50
        self.assertEqual(self.plc.write_by_name.call_args.kwargs, {"handle": 123})
        self.plc.get_handle.assert_called_once_with("MAIN.JointDataArray[0]")
        self.plc.release_handle.assert_not_called()
        self.sender.close()
        self.plc.release_handle.assert_called_once_with(123)
        self.assertEqual(self.plc.write_by_name.call_count, 2)
        self.plc.close.assert_called_once()

    def test_invalid_targets_never_write(self):
        self.sender.start(.084)
        for value in (float("nan"), float("inf"), -.001, .151):
            with self.assertRaises(ValueError):
                self.sender.publish(value)
        self.plc.write_by_name.assert_not_called()

    def test_ads_failure_propagates_without_retry(self):
        self.sender.start(.084)
        self.plc.write_by_name.side_effect = RuntimeError("ADS timeout")
        with self.assertRaisesRegex(RuntimeError, "ADS timeout"):
            self.sender.publish(.085)
        self.assertEqual(self.plc.write_by_name.call_count, 1)
        self.assertIsNone(self.sender.last_write)
        self.assertEqual(self.sender.write_sequence, 0)

    def test_ui_telemetry_matches_successful_write_and_stales(self):
        self.sender.start(.084)
        self.sender.publish(.085)
        record = self.sender.last_write
        self.assertAlmostEqual(record["raw_value"], .26)
        self.assertAlmostEqual(record["plc_target_mm"], 13.)
        self.assertAlmostEqual(record["model_line_mm"], 85.)
        self.assertEqual(record["sequence"], 1)
        labels, text = line_ads_text(record, record["sent_monotonic_s"]+.01)
        self.assertIn("ADS raw value", labels)
        self.assertIn("0.26000000", text)
        self.assertIn("13.000", text)
        self.assertIn("OK", text)
        self.assertIn("STALE", line_ads_text(record, record["sent_monotonic_s"]+1)[1])
        self.plc.write_by_name.side_effect = RuntimeError("write failed")
        with self.assertRaises(RuntimeError):
            self.sender.publish(.09)
        self.assertIs(self.sender.last_write, record)
        self.assertEqual(self.sender.write_sequence, 1)
        self.assertIn("Waiting", line_ads_text(None, 0)[1])

    def test_invalid_gain_closes_connection(self):
        self.plc.read_by_name.side_effect = [0., 12.]
        with self.assertRaises(ValueError):
            self.sender.start(.084)
        self.plc.close.assert_called_once()
        self.plc.write_by_name.assert_not_called()

    def test_other_configs_do_not_enable_ads(self):
        self.assertIsNone(create_line_ads({}))
        self.assertIsNone(create_line_ads({"line_ads": {"enabled": False}}))

    def test_startup_and_runtime_timeouts_are_separate(self):
        self.sender.start(.084)
        self.assertEqual([c.args[0] for c in self.plc.set_timeout.call_args_list],
                         [1000, 20])

    def test_handle_acquisition_failure_closes_without_writing(self):
        self.plc.get_handle.side_effect = RuntimeError("handle timeout")
        with self.assertRaisesRegex(RuntimeError, "handle timeout"):
            self.sender.start(.084)
        self.plc.write_by_name.assert_not_called()
        self.plc.close.assert_called_once()

    def test_release_failure_still_closes_and_close_is_idempotent(self):
        self.sender.start(.084)
        self.plc.release_handle.side_effect = RuntimeError("release timeout")
        with self.assertLogs("line_ads", level="WARNING"):
            self.sender.close()
        self.sender.close()
        self.plc.release_handle.assert_called_once_with(123)
        self.plc.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
