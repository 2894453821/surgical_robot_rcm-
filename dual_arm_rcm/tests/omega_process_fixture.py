"""Subprocess fake SDK; never loads hardware libraries."""
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from omega7_process import serve
from input_devices.omega7_reader import Omega7Sample
import numpy as np


class Reader:
    def __init__(self, root, index):
        self.root, self.index = Path(root), index

    def open(self):
        (self.root / "opened").write_text(str(os.getpid()))
        if self.index == 1:
            raise RuntimeError("fake startup failure")
        if self.index == 3:
            # Device initialization can outlast both the lease and IPC capacity.
            time.sleep(.6)

    def serial_number(self): return 123
    def system_name(self): return "omega.7 fake"
    def has_gripper(self): return True
    def status(self): return (1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1)

    def read(self):
        if self.index == 2 and (self.root / "crash").exists():
            os._exit(7)
        # Deliberate Python CPU work in the SDK process.
        start = time.perf_counter()
        while time.perf_counter() - start < .001:
            sum(range(100))
        if not (self.root / "stale").exists():
            self.sample_stamp = time.perf_counter()
        gap = .004 if (self.root / "engaged").exists() else .01
        return Omega7Sample(self.sample_stamp, 0, np.zeros(3), np.eye(3),
                            gap, False, 500., True)

    def close(self):
        (self.root / "closed").write_text("closed")


if __name__ == "__main__":
    sys.exit(serve(int(sys.argv[1]), int(sys.argv[2]), Reader))
