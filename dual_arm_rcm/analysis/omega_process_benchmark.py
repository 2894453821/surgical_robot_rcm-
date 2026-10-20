"""Offline same fake SDK workload, threaded vs isolated; never opens hardware."""
import json
from pathlib import Path
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
from test_hardware_runtime import scene
from hardware_rcm_runtime import forward_kinematics
from omega_process_fixture import Reader
from omega7_teleop import SingleOmegaWorker
from omega7_process import ProcessOmegaWorker


def run():
    results = {}
    for mode in ("thread", "process"):
        model, data, controller, _ = scene()
        goal = controller.current_tip_pose()[0].copy()
        config = dict(device_index=0, gravity_compensation=False,
                      sample_rate_hz=500, consumer_timeout_s=.5)
        durations, ages = [], []
        with tempfile.TemporaryDirectory() as root:
            worker = (SingleOmegaWorker(config, root, Reader) if mode == "thread"
                      else ProcessOmegaWorker(config, root, _entry=str(
                          ROOT / "tests" / "omega_process_fixture.py")))
            with worker:
                for _ in range(300):
                    start = time.perf_counter()
                    snapshot = worker.latest()
                    if worker.error:
                        raise worker.error
                    if snapshot:
                        ages.append(1000*(start-snapshot[0].timestamp_s))
                    forward_kinematics(model, data)
                    controller.solve(goal)
                    for _ in range(3):
                        forward_kinematics(model, data)
                    durations.append(1000*(time.perf_counter()-start))
                    time.sleep(max(0, .01-(time.perf_counter()-start)))
        results[mode] = dict(cycles=len(durations),
                             work_mean_ms=sum(durations)/len(durations),
                             work_max_ms=max(durations),
                             sample_age_max_ms=max(ages))
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    run()
