#!/usr/bin/env python3
"""绘制全12自由度与自适应子集的方向覆盖网格。"""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / "data" / "raw" / "orientation_coverage.csv"
OUTPUT = ROOT / "figures" / "orientation_coverage.png"
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
font_manager.fontManager.addfont(FONT_PATH)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT_PATH).get_name()
plt.rcParams["axes.unicode_minus"] = False


def main():
    with INPUT.open("r", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    strategies = ("full12", "selected")
    figure, axes = plt.subplots(1, 2, figsize=(10, 4), constrained_layout=True)
    for axis, strategy in zip(axes, strategies):
        selected = [row for row in rows if row["strategy"] == strategy]
        pitches = sorted({float(row["pitch_deg"]) for row in selected})
        yaws = sorted({float(row["yaw_deg"]) for row in selected})
        matrix = np.zeros((len(pitches), len(yaws)))
        for row in selected:
            i = pitches.index(float(row["pitch_deg"]))
            j = yaws.index(float(row["yaw_deg"]))
            matrix[i, j] = int(row["reachable"])
        coverage = matrix.mean()
        image = axis.imshow(
            matrix, origin="lower", cmap="RdYlGn", vmin=0, vmax=1,
            extent=[min(yaws), max(yaws), min(pitches), max(pitches)],
            aspect="equal",
        )
        title = "全12自由度" if strategy == "full12" else "路径中心自适应子集"
        axis.set_title(f"{title}\n方向覆盖率 Ω={coverage:.3f}")
        axis.set_xlabel("偏航角 (°)")
        axis.set_ylabel("俯仰角 (°)")
        axis.set_xticks(yaws)
        axis.set_yticks(pitches)
        for i, pitch in enumerate(pitches):
            for j, yaw in enumerate(yaws):
                axis.text(
                    yaw, pitch, "可达" if matrix[i, j] else "不可达",
                    ha="center", va="center", fontsize=9,
                )
    colorbar = figure.colorbar(image, ax=axes, ticks=[0, 1], shrink=0.85)
    colorbar.ax.set_yticklabels(["不可达", "可达"])
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT, dpi=200)
    print(f"已生成: {OUTPUT}")


if __name__ == "__main__":
    main()
