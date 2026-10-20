"""Synthetic 20 ms ADS delay; never imports SDKs or connects hardware."""
import json
from pathlib import Path
import statistics
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from line_ads import AsyncLineAds


class DelayedSender:
    last_write = None
    def start(self, origin): pass
    def close(self): pass
    def publish(self, target):
        time.sleep(.020)
        self.last_write = dict(raw_value=target, sent_monotonic_s=time.monotonic())


def run(asynchronous):
    sender = DelayedSender()
    writer = AsyncLineAds({}, sender=sender) if asynchronous else sender
    writer.start(.084)
    deadline = time.perf_counter()
    aubo_publication_stamps = []
    submit_ms = []
    try:
        for index in range(60):
            time.sleep(max(0., deadline-time.perf_counter()))
            begin = time.perf_counter()
            writer.publish(.084 + index*1e-6)
            aubo_publication_stamps.append(time.perf_counter())
            submit_ms.append(1000*(time.perf_counter()-begin))
            deadline += .010
            now = time.perf_counter()
            if now >= deadline:
                deadline += (int((now-deadline)/.010)+1)*.010
        intervals = [1000*(b-a) for a, b in zip(
            aubo_publication_stamps, aubo_publication_stamps[1:])]
        return dict(control_hz=1000/statistics.mean(intervals),
                    mean_interval_ms=statistics.mean(intervals),
                    max_interval_ms=max(intervals),
                    mean_submit_ms=statistics.mean(submit_ms),
                    max_submit_ms=max(submit_ms),
                    ads=writer.diagnostics() if asynchronous else None)
    finally:
        writer.close()


if __name__ == "__main__":
    result = dict(kind="synthetic; 20 ms fake ADS delay; no hardware",
                  synchronous=run(False), asynchronous=run(True))
    destination = Path(__file__).with_name("benchmark_result.json")
    destination.write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result, indent=2))
