#!/usr/bin/env python3
"""根据路径实验CSV绘制自由度激活热图和数量曲线。"""

from pathlib import Path
import csv
import sys

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from nasal_channel import INDEPENDENT_DOF_NAMES

FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
font_manager.fontManager.addfont(FONT_PATH)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT_PATH).get_name()
plt.rcParams["axes.unicode_minus"] = False

INPUT = ROOT / "data" / "raw" / "dof_selection_path.csv"
OUTPUT = ROOT / "figures" / "activation_heatmap.png"


def main():
    with INPUT.open("r", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    path_s = np.array([float(row["path_s"]) for row in rows])
    active_counts = np.array([
        int(row["active_dof_count"]) for row in rows
    ])
    masks = np.array([
        [int(value) for value in row["active_mask"].zfill(12)]
        for row in rows
    ]).T
    figure, (heatmap_axis, count_axis) = plt.subplots(
        2, 1, figsize=(10, 7), sharex=True,
        gridspec_kw={"height_ratios": [4, 1]},
    )
    image = heatmap_axis.imshow(
        masks, aspect="auto", interpolation="nearest",
        cmap="Blues", vmin=0, vmax=1,
        extent=[path_s.min(), path_s.max(), 11.5, -0.5],
    )
    heatmap_axis.set_yticks(range(12))
    heatmap_axis.set_yticklabels(INDEPENDENT_DOF_NAMES)
    heatmap_axis.set_ylabel("独立自由度")
    heatmap_axis.set_title("C4路径自由度激活热图")
    colorbar = figure.colorbar(image, ax=heatmap_axis, ticks=[0, 1], pad=0.02)
    colorbar.ax.set_yticklabels(["锁定", "激活"])

    count_axis.plot(
        path_s, active_counts,
        marker="o", color="#d62728",
    )
    count_axis.set_ylim(0, 12.5)
    count_axis.set_ylabel("激活数")
    count_axis.set_xlabel("归一化路径位置 s")
    count_axis.grid(alpha=0.3)
    figure.tight_layout()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT, dpi=200)
    print(f"已生成: {OUTPUT}")


if __name__ == "__main__":
    main()
