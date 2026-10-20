"""Real acquisition subprocess and startup adapter, fake SDK/ADS/ROS only."""
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from test_hardware_runtime import scene, runtime, AuboRcmHardwareAdapter
from decoupled_rcm_controller import DecoupledOmegaTargets
from omega7_process import ProcessOmegaWorker
from line_ads import AsyncLineAds
import run_pose_gated_rcm as pose


class ProcessHardwareFlowTests(unittest.TestCase):
    def test_startup_running_and_fault_cleanup(self):
        for fault in (None, "startup_stale", "stale", "crash", "ads", "enable", "setup"):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as root:
                model, data, controller, config = scene()
                config = dict(config, device_index=2 if fault == "crash" else 3,
                              expected_serial=123,
                              gravity_compensation=False, sample_rate_hz=500,
                              consumer_timeout_s=.15, input_timeout_s=.05)
                targets = DecoupledOmegaTargets(config, controller)
                commands, closures, workers, rows = [], [], [], []
                origin = controller.read_q()[:6].copy()

                class Sender:
                    last_write = None
                    closed = False
                    writes = 0
                    def start(self, origin):
                        self_test.assertFalse((Path(root) / "opened").exists())
                        time.sleep(.3)  # Exceeds master lease; master isn't open yet.
                        if fault == "setup":
                            self.close()  # Match LineAds.start's failure cleanup.
                            raise RuntimeError("injected setup failure")
                    def rebase(self, origin):
                        self.origin = origin
                        self.base = self.last_write["value"] if self.last_write else 0.
                    def publish(self, value):
                        if fault == "ads" and len(commands) >= 5:
                            raise RuntimeError("injected ADS failure")
                        self.writes += 1
                        self.last_write = {"value": self.base + value - self.origin}
                        return self.last_write
                    def close(self): self.closed = True

                class Adapter(AuboRcmHardwareAdapter):
                    def __init__(self):
                        self._started = False
                        self._lock = threading.Lock()
                        self._source_timer = object()
                        self.control_publisher = Mock()
                        self.state_buffer = Mock()
                        self.state_buffer.latest.side_effect = lambda: (
                            origin.copy(), time.monotonic(), 1)
                        self.enabled_at = None
                        self.last_physical_target = None
                        self.last_feedback_received = None
                    def freeze_mapping(self): pass
                    def _check_sources(self): pass
                    def _assert_sources(self): pass
                    def sync_feedback(self, *args, **kwargs):
                        self.last_feedback_received = time.monotonic()
                        return True
                    def publish_physical_target(self, values):
                        if self.enabled_at is None:
                            self.enabled_at = time.monotonic()
                        if fault == "startup_stale":
                            (Path(root) / "stale").touch()
                    def _status(self):
                        if fault == "enable":
                            return "FAULT|injected enable failure"
                        if self.enabled_at is not None and time.monotonic() - self.enabled_at > .3:
                            return "ACTIVE|rcm_six_axis_unlimited"
                        return ""
                    def publish_target(self, values):
                        commands.append(values.copy())
                        if len(commands) == 1:
                            self_test.assertEqual(sender.writes, 0)
                        if fault == "ads" and len(commands) == 2:
                            (Path(root) / "engaged").touch()
                        if fault is None:
                            if len(commands) % 100 == 20:
                                (Path(root) / "engaged").touch()
                            elif len(commands) % 100 == 60:
                                (Path(root) / "engaged").unlink(missing_ok=True)
                        if len(commands) == 5 and fault in ("stale", "crash"):
                            (Path(root) / fault).touch()
                    def close(self, **kwargs):
                        if fault is None:
                            self_test.assertFalse((Path(root) / "closed").exists())
                        closures.append(kwargs)

                class Output:
                    events = []
                    def __init__(self, **kwargs): pass
                    def capture(self, *args): pass
                    def record(self, row): rows.append(row)
                    def close(self): pass

                def factory(config, sdk_root):
                    worker = ProcessOmegaWorker(config, root, _entry=str(
                        Path(__file__).with_name("omega_process_fixture.py")))
                    workers.append(worker)
                    return worker

                self_test = self
                sender = Sender()
                ads = AsyncLineAds({}, sender=sender)
                target_cycles = 3000 if fault is None else 50
                deadline = time.monotonic() + 45
                with patch.object(runtime, "create_line_ads", return_value=ads), \
                        patch.object(runtime, "SceneOutput", Output), \
                        patch.object(runtime.ros, "is_shutdown",
                                     side_effect=lambda: len(commands) >= target_cycles or time.monotonic() > deadline), \
                        patch.object(runtime.ros, "logerr"), \
                        patch.object(pose.ros, "logwarn"), \
                        patch.object(pose.ros, "sleep", side_effect=time.sleep):
                    def run():
                        runtime.run_hardware_loop(model, data, controller, targets,
                            config, root, Adapter(), worker_factory=factory)
                    if fault:
                        expected = {
                            "stale": "主手样本超时",
                            "startup_stale": "启动期间主手样本超时",
                            "crash": "主手.*(退出|关闭)",
                            "ads": "injected ADS failure",
                            "enable": "injected enable failure",
                            "setup": "injected setup failure",
                        }[fault]
                        with self.assertRaisesRegex(Exception, expected):
                            run()
                    else:
                        run()
                        self.assertEqual(len(commands), target_cycles)
                        self.assertTrue(rows)
                        self.assertEqual({row["active"] for row in rows}, {False, True})
                        self.assertTrue(sender.writes)
                        for row in rows:
                            self.assertEqual(row["line_command_sequence"] is not None,
                                             row["active"])
                self.assertTrue(sender.closed)
                self.assertFalse(ads.thread and ads.thread.is_alive())
                self.assertTrue(closures)
                self.assertEqual(bool(closures[-1].get("fault_reason")), bool(fault))
                for worker in workers:
                    self.assertIsNotNone(worker.process.poll())
                    self.assertIsNone(worker.samples)
                if fault not in ("setup", "crash"):
                    self.assertTrue((Path(root) / "closed").exists())
                if fault in ("setup", "enable", "startup_stale"):
                    self.assertFalse(commands)


if __name__ == "__main__":
    unittest.main()
