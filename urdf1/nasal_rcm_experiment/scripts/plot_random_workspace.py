#!/usr/bin/env python3
"""绘制随机位置姿态实验结果。"""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / "data" / "raw" / "random_workspace_200.csv"
OUTPUT = ROOT / "figures" / "random_workspace_200.png"
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def main():
    font_manager.fontManager.addfont(FONT_PATH)
    plt.rcParams["font.family"] = font_manager.FontProperties(
        fname=FONT_PATH
    ).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    with INPUT.open("r", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))

    figure = plt.figure(figsize=(12, 5), constrained_layout=True)
    axes = [
        figure.add_subplot(1, 2, 1, projection="3d"),
        figure.add_subplot(1, 2, 2, projection="3d"),
    ]
    for axis, strategy, title in zip(
        axes,
        ("full12", "fixed6"),
        ("全12自由度", "固定6自由度"),
    ):
        selected = [row for row in rows if row["strategy"] == strategy]
        for reachable, color, label in (
            (1, "#2ca02c", "可达"),
            (0, "#d62728", "不可达"),
        ):
            points = [
                row for row in selected
                if int(row["reachable"]) == reachable
            ]
            if not points:
                continue
            xyz = np.array([
                [
                    float(row["local_x_m"]) * 1000,
                    float(row["local_y_m"]) * 1000,
                    float(row["local_z_m"]) * 1000,
                ]
                for row in points
            ])
            axis.scatter(
                xyz[:, 0], xyz[:, 1], xyz[:, 2],
                s=18, c=color, alpha=0.75, label=label,
            )
        coverage = sum(
            int(row["reachable"]) for row in selected
        ) / len(selected)
        axis.set_title(f"{title}：覆盖率 {coverage:.1%}")
        axis.set_xlabel("局部 x (mm)")
        axis.set_ylabel("局部 y (mm)")
        axis.set_zlabel("局部 z (mm)")
        axis.legend()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT, dpi=200)
    print(f"已生成: {OUTPUT}")


if __name__ == "__main__":
    main()
