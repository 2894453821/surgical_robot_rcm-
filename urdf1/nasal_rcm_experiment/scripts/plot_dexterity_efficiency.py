#!/usr/bin/env python3
"""绘制参与自由度数量与方向覆盖率。"""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / "data" / "raw" / "dexterous_subset.csv"
OUTPUT = ROOT / "figures" / "dexterity_efficiency.png"
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
font_manager.fontManager.addfont(FONT_PATH)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT_PATH).get_name()
plt.rcParams["axes.unicode_minus"] = False


def main():
    with INPUT.open("r", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    rows.sort(key=lambda row: int(row["active_dof_count"]))
    counts = [int(row["active_dof_count"]) for row in rows]
    coverage = [float(row["orientation_coverage"]) for row in rows]
    full = coverage[-1]
    threshold = 0.95 * full
    qualified = [
        count for count, value in zip(counts, coverage)
        if value >= threshold
    ]
    k_star = min(qualified)

    figure, axis = plt.subplots(figsize=(8, 5))
    axis.plot(counts, coverage, marker="o", linewidth=2)
    axis.axhline(
        threshold, color="#d62728", linestyle="--",
        label=f"95%全自由度覆盖率 ({threshold:.2f})",
    )
    axis.axvline(
        k_star, color="#2ca02c", linestyle=":",
        label=f"最小高效自由度 k*={k_star}",
    )
    axis.set_xlim(0.5, 12.5)
    axis.set_ylim(-0.02, 1.05)
    axis.set_xlabel("激活自由度数量")
    axis.set_ylabel("局部方向覆盖率 Ω")
    axis.set_title("自由度数量与方向灵巧度")
    axis.grid(alpha=0.3)
    axis.legend()
    figure.tight_layout()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(OUTPUT, dpi=200)
    print(f"已生成: {OUTPUT}")


if __name__ == "__main__":
    main()
