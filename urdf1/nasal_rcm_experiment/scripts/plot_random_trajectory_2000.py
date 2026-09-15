#!/usr/bin/env python3
"""绘制2000点可达随机轨迹的跟踪结果。"""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / "data" / "raw" / "random_trajectory_2000.csv"
OUTPUT = ROOT / "figures" / "random_trajectory_2000.png"
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def main():
    font_manager.fontManager.addfont(FONT_PATH)
    plt.rcParams["font.family"] = font_manager.FontProperties(
        fname=FONT_PATH
    ).get_name()
    with INPUT.open("r", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    xyz = np.array([
        [
            float(row["local_x_m"]) * 1000,
            float(row["local_y_m"]) * 1000,
            float(row["local_z_m"]) * 1000,
        ]
        for row in rows
    ])
    success = np.array([bool(int(row["success"])) for row in rows])
    cumulative = np.cumsum(success) / np.arange(1, len(rows) + 1)

    figure = plt.figure(figsize=(12, 5), constrained_layout=True)
    axis3d = figure.add_subplot(1, 2, 1, projection="3d")
    axis3d.plot(
        xyz[:, 0], xyz[:, 1], xyz[:, 2],
        color="#999999", alpha=0.35, linewidth=0.6,
    )
    axis3d.scatter(
        xyz[success, 0], xyz[success, 1], xyz[success, 2],
        c="#2ca02c", s=5, alpha=0.65, label="成功",
    )
    axis3d.scatter(
        xyz[~success, 0], xyz[~success, 1], xyz[~success, 2],
        c="#d62728", s=12, alpha=0.9, label="失败",
    )
    axis3d.set_xlabel("局部 x (mm)")
    axis3d.set_ylabel("局部 y (mm)")
    axis3d.set_zlabel("局部 z (mm)")
    axis3d.set_title("2000点可达随机轨迹")
    axis3d.legend()

    axis = figure.add_subplot(1, 2, 2)
    axis.plot(np.arange(1, len(rows) + 1), cumulative, linewidth=1.5)
    axis.axhline(0.90, color="#d62728", linestyle="--", label="90%目标")
    axis.set_ylim(0.85, 1.005)
    axis.set_xlabel("轨迹点序号")
    axis.set_ylabel("累计成功率")
    axis.set_title(f"最终成功率 {success.mean():.2%}")
    axis.grid(alpha=0.3)
    axis.legend()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT, dpi=200)
    print(f"已生成: {OUTPUT}")


if __name__ == "__main__":
    main()
