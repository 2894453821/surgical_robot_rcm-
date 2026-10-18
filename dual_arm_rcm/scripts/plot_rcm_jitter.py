#!/usr/bin/env python3
"""Plot saved replay data in an environment with matplotlib; no solver import."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="Directory containing cycles.csv")
    args = parser.parse_args()
    with (args.output / "cycles.csv").open() as handle:
        rows = list(csv.DictReader(handle))
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True, sharey=True)
    for axis, mode, title in zip(axes, ("fixed_arm", "fixed_target", "both"),
        ("1. Fixed target + fixed arm feedback (virtual insertion evolves)",
         "2. Fixed target + recorded arm feedback", "3. Recorded target + recorded arm feedback")):
        selected = [r for r in rows if r["mode"] == mode]
        time = np.array([float(r["stamp"]) for r in selected])
        time -= time[0]
        commands = np.array([[float(r[f"command{j+1}"]) for j in range(6)] for r in selected])
        for joint in range(6):
            axis.plot(time, (commands[:, joint]-commands[0, joint])*1000, label=f"J{joint+1}", lw=1)
        axis.set_title(title)
        axis.set_ylabel("Command delta (mrad)")
        axis.grid(alpha=.25)
    axes[0].legend(ncol=6, fontsize=8)
    axes[-1].set_xlabel("Recorded elapsed time (s)")
    fig.tight_layout()
    fig.savefig(args.output / "comparison.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
