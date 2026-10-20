"""Deterministic fake PLC tests; no SDK, network or hardware."""
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from line_ads import AsyncLineAds


def await_condition(predicate):
    deadline = time.perf_counter() + 2.
    while not predicate():
        if time.perf_counter() > deadline:
            raise AssertionError("worker condition timed out")
        time.sleep(.001)


class Sender:
    def __init__(self):
        self.entered = threading.Event()
        self.release = threading.Event()
        self.values = []
        self.last_write = None
        self.closed = False
        self.failure = None
        self.threads = []
        self.rebases = []

    def start(self, origin):
        self.origin = origin

    def rebase(self, origin):
        self.rebases.append((origin, self.last_write))

    def publish(self, value):
        self.threads.append(threading.get_ident())
        self.values.append(value)
        self.entered.set()
        if not self.release.wait(2):
            raise RuntimeError("fake write unreleased")
        if self.failure:
            raise self.failure
        self.last_write = dict(sequence=len(self.values), raw_value=value,
                               sent_monotonic_s=time.monotonic())

    def close(self):
        self.closed = True


class AsyncLineAdsTest(unittest.TestCase):
    def test_release_discards_pending_and_regrip_uses_completed_inflight(self):
        self.worker.begin_clutch(.084)
        self.worker.publish(.084)
        self.assertTrue(self.sender.entered.wait(1))
        self.worker.publish(.085)
        self.worker.release_clutch()
        self.assertIsNone(self.worker.pending)
        self.assertIsNotNone(self.worker.diagnostics()["outstanding_age_ms"])
        self.worker.begin_clutch(.100)
        self.worker.publish(.100)
        self.sender.release.set()
        await_condition(lambda: self.worker.last_write is not None
                        and self.worker.last_write["command_sequence"] == 3)
        self.assertEqual(self.sender.values, [.084, .100])
        self.assertEqual([x[0] for x in self.sender.rebases], [.084, .100])
        self.assertIsNone(self.sender.rebases[0][1])
        self.assertEqual(self.sender.rebases[1][1]["raw_value"], .084)
        self.worker.release_clutch()
        self.now[0] += 1.
        self.worker.check_health()
        self.assertIsNone(self.worker.diagnostics()["outstanding_age_ms"])

    def test_release_does_not_disable_inflight_timeout(self):
        self.worker.publish(.084)
        self.assertTrue(self.sender.entered.wait(1))
        self.worker.publish(.085)
        self.worker.release_clutch()
        self.now[0] += .051
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.worker.check_health()

    def setUp(self):
        self.now = [10.]
        self.sender = Sender()
        self.worker = AsyncLineAds({}, sender=self.sender, clock=lambda: self.now[0])
        self.worker.start(.084)
        self.addCleanup(self.cleanup)

    def cleanup(self):
        self.worker.stop()
        self.sender.release.set()
        self.worker.close()

    def test_slow_write_does_not_block_submit_and_only_latest_is_sent(self):
        self.worker.publish(.084)
        self.assertTrue(self.sender.entered.wait(1))
        # The first SDK write is still blocked. These must finish regardless.
        for value in (.085, .086, .087):
            self.worker.publish(value)
        self.assertEqual(self.sender.values, [.084])
        self.assertIsNone(self.worker.last_write)
        self.assertEqual(self.worker.diagnostics()["overwritten"], 2)
        self.sender.release.set()
        await_condition(lambda: self.worker.last_write is not None
                        and self.worker.last_write["command_sequence"] == 4)
        self.assertEqual(self.sender.values, [.084, .087])
        self.assertNotIn(threading.get_ident(), self.sender.threads)

    def test_failed_write_propagates_and_drops_pending_without_retry(self):
        self.sender.failure = RuntimeError("ADS timeout")
        self.worker.publish(.084)
        self.assertTrue(self.sender.entered.wait(1))
        self.worker.publish(.085)
        self.sender.release.set()
        await_condition(lambda: self.worker.error is not None)
        with self.assertRaisesRegex(RuntimeError, "ADS timeout"):
            self.worker.check_health()
        with self.assertRaises(RuntimeError):
            self.worker.publish(.086)
        self.assertEqual(self.sender.values, [.084])
        self.assertIsNone(self.worker.last_write)

    def test_age_guard_stops_even_when_sdk_is_still_blocked(self):
        self.worker.publish(.084)
        self.assertTrue(self.sender.entered.wait(1))
        self.now[0] += .051
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.worker.check_health()
        self.worker.stop()
        self.sender.release.set()
        self.worker.close()
        self.assertEqual(self.sender.values, [.084])

    def test_late_success_is_not_treated_as_fresh_command(self):
        self.worker.publish(.084)
        self.assertTrue(self.sender.entered.wait(1))
        self.worker.publish(.085)
        self.now[0] += .051
        self.sender.release.set()
        await_condition(lambda: self.worker.error is not None)
        self.assertIn("expired", str(self.worker.error))
        self.assertEqual(self.sender.values, [.084])
        self.assertGreater(self.worker.last_write["command_age_ms"], 50)

    def test_shutdown_discards_pending_and_closes_after_inflight(self):
        self.worker.publish(.084)
        self.assertTrue(self.sender.entered.wait(1))
        self.worker.publish(.085)
        self.worker.stop()
        self.assertFalse(self.sender.closed)
        self.sender.release.set()
        self.worker.close()
        self.assertTrue(self.sender.closed)
        self.assertEqual(self.sender.values, [.084])

    def test_invalid_age_bounds(self):
        for value in (0, -.1, .081, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                AsyncLineAds({"max_command_age_s": value})

    def test_completed_command_does_not_expire_during_producer_pause(self):
        self.sender.release.set()
        self.worker.publish(.084)
        await_condition(lambda: self.worker.last_write is not None
                        and self.worker.diagnostics()["outstanding_age_ms"] is None)
        self.now[0] += .060  # Reproduce the field's ~59.8 ms old successful command.
        self.worker.check_health()
        self.assertIsNone(self.worker.error)
        self.assertGreater(self.worker.diagnostics()["acknowledged_command_age_ms"], 50)
        self.worker.publish(.085)
        await_condition(lambda: self.worker.last_write["command_sequence"] == 2)
        self.assertEqual(self.sender.values, [.084, .085])

    def test_overwriting_pending_does_not_renew_unacknowledged_deadline(self):
        self.worker.publish(.084)
        self.assertTrue(self.sender.entered.wait(1))
        self.now[0] += .030
        self.worker.publish(.085)
        self.now[0] += .021
        with self.assertRaisesRegex(RuntimeError, "unacknowledged"):
            self.worker.publish(.086)
        self.assertEqual(self.sender.values, [.084])

    def test_pending_after_success_is_still_guarded(self):
        # Freeze the sender after its first completed write before it can take
        # the next mailbox entry, to test the queue-age boundary deterministically.
        from unittest.mock import patch
        self.worker.publish(.084)
        self.assertTrue(self.sender.entered.wait(1))
        self.now[0] += .020
        self.worker.publish(.085)
        original_check = self.worker._check_locked
        def check(now):
            if self.worker.last_write is not None:
                self.now[0] = 10.080
            return original_check(self.now[0])
        with patch.object(self.worker, "_check_locked", side_effect=check):
            self.sender.release.set()
            await_condition(lambda: self.worker.error is not None)
        self.assertEqual(self.sender.values, [.084])
        self.assertIn("unacknowledged", str(self.worker.error))


if __name__ == "__main__":
    unittest.main()
