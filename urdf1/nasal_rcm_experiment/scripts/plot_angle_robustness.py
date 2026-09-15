#!/usr/bin/env python3
"""绘制姿态扰动幅度与路径总体方向覆盖率。"""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data" / "raw"
OUTPUT = ROOT / "figures" / "angle_robustness.png"
ANGLES = (5, 10, 15)
STRATEGIES = {
    "full12": "全12自由度",
    "dexterous_fixed": "固定6自由度",
    "point_minimal": "逐点最小子集",
}
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def main():
    font_manager.fontManager.addfont(FONT_PATH)
    plt.rcParams["font.family"] = font_manager.FontProperties(
        fname=FONT_PATH
    ).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    coverage = {strategy: [] for strategy in STRATEGIES}
    for angle in ANGLES:
        path = DATA / f"path_dexterity_{angle}deg.csv"
        with path.open("r", encoding="utf-8", newline="") as stream:
            rows = list(csv.DictReader(stream))
        for strategy in STRATEGIES:
            selected = [row for row in rows if row["strategy"] == strategy]
            coverage[strategy].append(
                sum(int(row["reachable"]) for row in selected) / len(selected)
            )

    figure, axis = plt.subplots(figsize=(8, 5))
    for strategy, label in STRATEGIES.items():
        axis.plot(
            ANGLES, coverage[strategy], marker="o", linewidth=2, label=label
        )
    axis.set_xlabel("俯仰/偏航扰动范围 (±°)")
    axis.set_ylabel("全部路径点的方向覆盖率 Ω")
    axis.set_title("自由度策略的姿态范围鲁棒性")
    axis.set_xticks(ANGLES)
    axis.set_ylim(-0.02, 1.05)
    axis.grid(alpha=0.3)
    axis.legend()
    figure.tight_layout()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT, dpi=200)
    print(f"已生成: {OUTPUT}")


if __name__ == "__main__":
    main()
