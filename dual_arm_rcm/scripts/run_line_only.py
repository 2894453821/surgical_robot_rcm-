#!/usr/bin/env python3
"""Standalone line-only master test. No ROS, AUBO driver or flexible-axis writes."""
import argparse
import json
import math
from pathlib import Path
import signal
import time

from line_ads import LineAds
from omega7_process import ProcessOmegaWorker
from omega7_teleop import DEFAULT_SDK_ROOT, GripperClutch, Omega7Error


class LineOnlyMapping:
    def __init__(self, config, origin, travel, speed):
        if not all(math.isfinite(x) for x in (origin, travel, speed)):
            raise ValueError("line test limits must be finite")
        if not 0 <= origin <= .15 or not 0 < travel <= .01 or not 0 < speed <= .005:
            raise ValueError("line test requires travel <= 10 mm and speed <= 5 mm/s")
        self.origin = self.target = origin
        self.minimum, self.maximum = max(0., origin-travel), min(.15, origin+travel)
        self.speed = speed
        self.scale = float(config["forward_position_scale"]) * float(config["forward_direction"])
        if not math.isfinite(self.scale):
            raise ValueError("invalid master scale")
        self.clutch = GripperClutch(config["engage_travel_m"], config["release_travel_m"])
        self.active = False

    def update(self, sample, dt):
        position = float(sample.position_m[0])
        if not math.isfinite(position) or not sample.valid:
            raise Omega7Error("主手数据无效")
        active = self.clutch.update(sample.gripper_gap_m)
        entered = active and not self.active
        if entered:
            self.master_origin, self.line_origin = position, self.target
        if active:
            requested = self.line_origin + self.scale * (position-self.master_origin)
            requested = max(self.minimum, min(self.maximum, requested))
            step = self.speed * max(0., min(dt, .01))
            self.target += max(-step, min(step, requested-self.target))
        self.active = active
        return active, entered, self.target


def run(config, sdk_root, origin=.084, travel=.010, speed=.005, *,
        worker_factory=ProcessOmegaWorker, sender_factory=LineAds,
        stop=lambda: False, report=print):
    if not config.get("line_ads", {}).get("enabled"):
        raise ValueError("line ADS is not enabled")
    if config.get("clutch_source") != "gripper":
        raise ValueError("line-only test requires the existing gripper clutch")
    if config["line_ads"].get("output_multiplier", 1.) != 1.:
        raise ValueError("line-only test requires output_multiplier=1")
    mapping = LineOnlyMapping(config, origin, travel, speed)
    sender = sender_factory(config["line_ads"])
    period = .01
    try:
        sender.start(origin)  # Connect/read/alignment only; no position write.
        report("LINE ONLY：PLC已连接；等待主手。未启动AUBO或柔性关节控制。")
        with worker_factory(config, sdk_root) as worker:
            report("主手就绪：先张开夹爪，握合后前后移动；松开停发；Ctrl+C退出。")
            deadline = previous = time.perf_counter()
            next_report = deadline
            previous_active = False
            while not stop():
                time.sleep(max(0., deadline-time.perf_counter()))
                now = time.perf_counter()
                snapshot = worker.latest()
                if worker.error:
                    raise Omega7Error(str(worker.error))
                if snapshot is None or time.perf_counter()-snapshot[0].timestamp_s > config["input_timeout_s"]:
                    raise Omega7Error("主手样本超时，停止line发送")
                active, entered, target = mapping.update(snapshot[0], now-previous)
                previous = now
                if active:
                    if entered:
                        sender.rebase(target)
                    # This isolated test has no AUBO deadline to block. One
                    # synchronous bounded ADS call means no queued release work.
                    sender.publish(target)
                if now >= next_report or active != previous_active:
                    last = sender.last_write
                    value = (f"ADS={last['raw_value']:.6f}，PLC目标={last['plc_target_mm']:.3f} mm"
                             if last else "尚未发送")
                    report(f"离合={'握合/发送' if active else '松开/停发'}；{value}")
                    next_report = now + 1.
                previous_active = active
                deadline = max(deadline+period, time.perf_counter())
    finally:
        sender.close()


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=root / "config" / "version2.json")
    parser.add_argument("--sdk-root", type=Path, default=DEFAULT_SDK_ROOT)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    reference = json.loads((root / "config" / "right_rcm_reference.json").read_text())
    def interrupt(*args):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    print("仅line测试：主手前后比例及方向沿用版本2；范围±10 mm，限速5 mm/s。", flush=True)
    try:
        run(config, args.sdk_root, origin=reference["line_position_m"],
            report=lambda message: print(message, flush=True))
    except KeyboardInterrupt:
        print("已退出line测试。", flush=True)


if __name__ == "__main__":
    main()
