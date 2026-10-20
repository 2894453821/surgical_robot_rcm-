import os
from pathlib import Path
import sys
import subprocess
import tempfile
import time
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from omega7_process import ProcessOmegaWorker, Omega7Error, LatestSample


class ProcessTests(unittest.TestCase):
    def test_shared_slot_contention_never_blocks_or_reads_partial_data(self):
        with tempfile.TemporaryFile() as handle:
            handle.truncate(LatestSample.SIZE)
            slot = LatestSample(handle.fileno())
            try:
                slot.write({"value": 1})
                code = ("import fcntl,sys; "
                        "fcntl.lockf(int(sys.argv[1]), fcntl.LOCK_EX); "
                        "print('locked', flush=True); sys.stdin.readline()")
                with subprocess.Popen([sys.executable, "-c", code, str(handle.fileno())],
                                      pass_fds=(handle.fileno(),), stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE, text=True) as child:
                    try:
                        self.assertEqual(child.stdout.readline().strip(), "locked")
                        started = time.perf_counter()
                        self.assertIsNone(slot.read())
                        slot.write({"value": 2})
                        self.assertLess(time.perf_counter() - started, .05)
                    finally:
                        child.communicate("\n", timeout=2)
                self.assertEqual(slot.read(), {"value": 1})
                slot.write({"value": 3})
                self.assertEqual(slot.read(), {"value": 3})
            finally:
                slot.close()

    def test_channel_closed_before_process_exit_is_reported(self):
        for failure in (b"", ConnectionResetError(104, "Connection reset by peer")):
            with self.subTest(failure=failure):
                worker = ProcessOmegaWorker({})
                worker.channel = Mock()
                worker.process = Mock()
                worker.process.poll.return_value = None
                if isinstance(failure, Exception):
                    worker.channel.recv.side_effect = failure
                else:
                    worker.channel.recv.return_value = failure
                self.assertIsNone(worker.latest())
                self.assertIsInstance(worker.error, Omega7Error)

    def worker(self, root, index=0):
        return ProcessOmegaWorker(dict(device_index=index, gravity_compensation=False,
                                      sample_rate_hz=500, consumer_timeout_s=.15),
                                  root, _entry=str(Path(__file__).with_name("omega_process_fixture.py")))

    def test_separate_process_latest_and_cooperative_close(self):
        with tempfile.TemporaryDirectory() as root:
            with self.worker(root) as worker:
                self.assertNotEqual(int((Path(root)/"opened").read_text()), os.getpid())
                stamp = worker.latest()[0].timestamp_s
                for _ in range(20):
                    time.sleep(.005)
                    worker.latest()
                self.assertGreater(worker.latest()[0].timestamp_s, stamp)
                self.assertIsNone(worker.error)
            self.assertTrue((Path(root)/"closed").exists())

    def test_slow_initialization_does_not_replay_old_heartbeats(self):
        with tempfile.TemporaryDirectory() as root:
            worker = self.worker(root, 3).__enter__()
            try:
                self.assertIsNotNone(worker.latest())
                self.assertIsNone(worker.error)
                # Initialization must not disable the ongoing consumer watchdog.
                time.sleep(.35)
                self.assertTrue((Path(root)/"closed").exists())
                worker.process.wait(timeout=2)
                worker.latest()
                self.assertIsInstance(worker.error, Omega7Error)
            finally:
                worker.__exit__(RuntimeError, None, None)

    def test_consumer_stall_closes_sdk_without_parent_help(self):
        with tempfile.TemporaryDirectory() as root:
            worker = self.worker(root).__enter__()
            try:
                time.sleep(.35)
                self.assertTrue((Path(root)/"closed").exists())
                worker.process.wait(timeout=2)
                worker.latest()
                self.assertIsNotNone(worker.error)
                self.assertGreater(time.perf_counter()-worker.snapshot[0].timestamp_s, .15)
            finally:
                worker.__exit__(RuntimeError, None, None)

    def test_startup_error_propagates_and_closes(self):
        with tempfile.TemporaryDirectory() as root:
            with self.assertRaisesRegex(Omega7Error, "fake startup failure"):
                self.worker(root, 1).__enter__()
            self.assertTrue((Path(root)/"closed").exists())

    def test_child_crash_detected(self):
        with tempfile.TemporaryDirectory() as root:
            worker = self.worker(root, 2).__enter__()
            try:
                (Path(root)/"crash").touch()
                worker.process.wait(timeout=2)
                worker.latest()
                self.assertIsNotNone(worker.error)
            finally:
                worker.__exit__(RuntimeError, None, None)

    def test_unread_samples_do_not_block_shutdown(self):
        with tempfile.TemporaryDirectory() as root:
            with self.worker(root) as worker:
                # The producer must keep overwriting the slot without a reader.
                time.sleep(.06)
                self.assertIsNone(worker.process.poll())
                worker.latest()
                self.assertIsNone(worker.error)
            self.assertTrue((Path(root)/"closed").exists())

    def test_first_read_after_startup_wait_returns_recent_sample(self):
        with tempfile.TemporaryDirectory() as root:
            worker = self.worker(root)
            worker.config["consumer_timeout_s"] = 1.
            with worker:
                time.sleep(.3)  # ADS/driver setup while acquisition continues.
                snapshot = worker.latest()
                self.assertIsNone(worker.error)
                self.assertLess(time.perf_counter() - snapshot[0].timestamp_s, .05)


if __name__ == "__main__":
    unittest.main()
