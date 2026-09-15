#!/usr/bin/env python3
"""绘制三种自由度策略沿路径的方向覆盖率。"""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / "data" / "raw" / "path_dexterity.csv"
OUTPUT = ROOT / "figures" / "path_dexterity.png"
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def main():
    font_manager.fontManager.addfont(FONT_PATH)
    plt.rcParams["font.family"] = font_manager.FontProperties(
        fname=FONT_PATH
    ).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    with INPUT.open("r", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))

    labels = {
        "full12": "全12自由度",
        "point_minimal": "逐点最小子集",
        "dexterous_fixed": "固定灵巧度子集",
    }
    styles = {
        "full12": {"linestyle": "-", "marker": "o", "linewidth": 4},
        "point_minimal": {"linestyle": "-", "marker": "o", "linewidth": 2},
        "dexterous_fixed": {
            "linestyle": "--", "marker": "s", "linewidth": 2,
        },
    }
    figure, axis = plt.subplots(figsize=(8, 5))
    for strategy, label in labels.items():
        selected = [row for row in rows if row["strategy"] == strategy]
        path_values = sorted({float(row["path_s"]) for row in selected})
        coverage = [
            sum(
                int(row["reachable"]) for row in selected
                if float(row["path_s"]) == path_s
            ) / sum(
                1 for row in selected if float(row["path_s"]) == path_s
            )
            for path_s in path_values
        ]
        axis.plot(path_values, coverage, label=label, **styles[strategy])

    axis.set_xlabel("归一化路径位置 s")
    axis.set_ylabel("局部方向覆盖率 Ω")
    axis.set_title("自由度策略的路径方向灵巧度")
    axis.set_xticks(sorted({float(row["path_s"]) for row in rows}))
    axis.set_ylim(-0.02, 1.05)
    axis.grid(alpha=0.3)
    axis.legend()
    figure.tight_layout()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT, dpi=200)
    print(f"已生成: {OUTPUT}")


if __name__ == "__main__":
    main()
