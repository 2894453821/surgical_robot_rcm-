#!/usr/bin/env python3
"""绘制经鼻速度屏障优化控制算法流程图。"""

from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Polygon


OUTPUT_DIR = (
    Path(__file__).resolve().parent
    / "experiment_outputs"
    / "algorithm_flowchart"
)
CHINESE_FONT_PATH = (
    "/usr/share/fonts/opentype/noto/NotoSerifCJK-Regular.ttc"
)

NAVY = "#16324F"
BLUE = "#DCEAF4"
CYAN = "#E4F2F0"
ORANGE = "#F7E8D3"
GREEN = "#E3EFE2"
GRAY = "#F2F3F4"
RED = "#F4DEDE"
LINE = "#263238"


def add_box(
    axis, center_x, center_y, width, height, title, lines,
    facecolor, title_color=NAVY, fontsize=8.2,
):
    left = center_x - width / 2
    bottom = center_y - height / 2
    patch = FancyBboxPatch(
        (left, bottom), width, height,
        boxstyle="round,pad=0.012,rounding_size=0.018",
        linewidth=1.05, edgecolor=LINE, facecolor=facecolor,
        mutation_aspect=1,
    )
    axis.add_patch(patch)
    axis.text(
        center_x, center_y + height * 0.25, title,
        ha="center", va="center", fontsize=fontsize + 0.5,
        color=title_color, fontweight="bold",
    )
    axis.text(
        center_x, center_y - height * 0.08, lines,
        ha="center", va="center", fontsize=fontsize,
        color="#202124", linespacing=1.25,
    )
    return patch


def add_diamond(axis, center_x, center_y, width, height, text):
    vertices = [
        (center_x, center_y + height / 2),
        (center_x + width / 2, center_y),
        (center_x, center_y - height / 2),
        (center_x - width / 2, center_y),
    ]
    patch = Polygon(
        vertices, closed=True, edgecolor=LINE,
        facecolor=ORANGE, linewidth=1.05,
    )
    axis.add_patch(patch)
    axis.text(
        center_x, center_y, text, ha="center", va="center",
        fontsize=8.2, color="#202124", fontweight="bold",
        linespacing=1.15,
    )
    return patch


def arrow(axis, start, end, label=None, connectionstyle="arc3"):
    patch = FancyArrowPatch(
        start, end, arrowstyle="-|>", mutation_scale=10,
        linewidth=1.05, color=LINE,
        connectionstyle=connectionstyle,
        shrinkA=1.5, shrinkB=1.5,
    )
    axis.add_patch(patch)
    if label:
        midpoint = (
            (start[0] + end[0]) / 2,
            (start[1] + end[1]) / 2,
        )
        axis.text(
            midpoint[0] + 0.02, midpoint[1], label,
            fontsize=7.5, color=LINE, ha="left", va="center",
            bbox={"facecolor": "white", "edgecolor": "none", "pad": 0.8},
        )


def main():
    font_manager.fontManager.addfont(CHINESE_FONT_PATH)
    chinese_family = font_manager.FontProperties(
        fname=CHINESE_FONT_PATH
    ).get_name()
    plt.rcParams.update({
        "font.family": chinese_family,
        "mathtext.fontset": "stix",
        "mathtext.default": "regular",
        "font.size": 8,
        "axes.unicode_minus": False,
        "savefig.dpi": 600,
    })

    figure, axis = plt.subplots(figsize=(7.2, 9.2), facecolor="white")
    axis.set_xlim(0, 1)
    axis.set_ylim(0, 1)
    axis.axis("off")

    axis.text(
        0.5, 0.982,
        "经鼻区域约束控制算法流程",
        ha="center", va="top", fontsize=12, color=NAVY,
        fontweight="bold",
    )
    axis.text(
        0.5, 0.958,
        "基于多检测点速度屏障的迭代关节增量优化",
        ha="center", va="top", fontsize=8.3, color="#4D5B66",
    )

    x = 0.50
    width = 0.64
    height = 0.075
    positions = [0.885, 0.775, 0.658, 0.525, 0.390, 0.255]

    add_box(
        axis, x, positions[0], width, height,
        "1. 状态与目标获取",
        r"读取当前状态 $\mathbf{q}_k$ 与目标位姿 "
        r"$(\mathbf{p}_d,\mathbf{R}_d)$"
        "\n执行目标平滑与单步限幅",
        BLUE,
    )
    add_box(
        axis, x, positions[1], width, height,
        "2. 微分运动学计算",
        r"执行正运动学，计算 $\mathbf{J}_{tip}$ 与 "
        r"$\mathbf{J}^{\omega}_{shaft}$"
        "\n生成有界的六维末端期望增量",
        CYAN,
    )
    add_box(
        axis, x, positions[2], width, height + 0.012,
        "3. 多检测点几何约束",
        r"计算圆台—球体联合区域余量 $g_i(\mathbf{q}_k)$"
        "\n激活满足 "
        r"$g_i\leq g_{act}=2\,\mathrm{mm}$ 的检测点并估计 $\mathbf{G}_i$",
        GREEN,
    )
    add_box(
        axis, x, positions[3], width + 0.09, height + 0.035,
        "4. 关节增量优化建模",
        r"$\min_{\Delta\mathbf{q}}\ "
        r"O_{tip}+O_{axis}+O_{clearance}+O_q+O_{drift}$"
        "\n"
        r"约束：$\,0.8(g_i+d_c)+\mathbf{G}_i\Delta\mathbf{q}\geq0$；"
        "关节位置与速度边界",
        ORANGE, fontsize=8.0,
    )
    add_box(
        axis, x, positions[4], width, height,
        "5. 约束数值求解",
        r"以上一周期接受的增量为初值，求解 $\Delta\mathbf{q}^{*}$"
        "\n采用序列最小二乘二次规划方法，每周期最多迭代 25 次",
        GRAY,
    )
    add_box(
        axis, x, positions[5], width, height + 0.012,
        "6. 非线性几何验收",
        r"依次测试 $\alpha\Delta\mathbf{q}^{*}$，"
        r"$\alpha\in\{1,0.5,0.25,0.125\}$"
        "\n仅当 "
        r"$\min_i g_i(\mathbf{q}_{candidate})\geq-0.1\,\mathrm{mm}$",
        RED,
    )

    for y_top, y_bottom in zip(positions[:-1], positions[1:]):
        top_height = height
        if y_top == positions[2]:
            top_height += 0.012
        if y_top == positions[3]:
            top_height += 0.035
        bottom_height = height
        if y_bottom == positions[2]:
            bottom_height += 0.012
        if y_bottom == positions[3]:
            bottom_height += 0.035
        arrow(
            axis,
            (x, y_top - top_height / 2 - 0.005),
            (x, y_bottom + bottom_height / 2 + 0.005),
        )

    diamond_y = 0.142
    add_diamond(
        axis, x, diamond_y, 0.34, 0.085,
        "是否存在可行的\n候选状态？",
    )
    arrow(
        axis,
        (x, positions[5] - (height + 0.012) / 2 - 0.005),
        (x, diamond_y + 0.085 / 2 + 0.005),
    )

    update_y = 0.047
    add_box(
        axis, x, update_y, 0.56, 0.060,
        "7. 状态更新与反馈循环",
        r"更新 $\mathbf{q}_{k+1}=\mathbf{q}_k+\alpha"
        r"\Delta\mathbf{q}^{*}$，并保存已接受增量",
        BLUE, fontsize=7.8,
    )
    arrow(
        axis, (x, diamond_y - 0.085 / 2 - 0.004),
        (x, update_y + 0.060 / 2 + 0.004), label="是",
    )

    # 无可行候选步时保持当前状态，仍进入下一周期。
    arrow(
        axis, (x - 0.17, diamond_y),
        (0.12, diamond_y),
        label="否",
    )
    axis.text(
        0.105, 0.118, r"保持 $\mathbf{q}_{k+1}=\mathbf{q}_k$",
        fontsize=7.6, color=LINE, ha="center", va="center",
    )
    arrow(
        axis, (0.105, 0.105), (0.22, update_y),
        connectionstyle="arc3,rad=0.12",
    )

    # 滚动循环返回第一步。
    axis.plot(
        [x + 0.28, 0.91, 0.91],
        [update_y, update_y, positions[0]],
        color=LINE, linewidth=1.05, solid_capstyle="round",
    )
    axis.text(
        0.925, 0.46, r"$k\leftarrow k+1$",
        fontsize=7.5, color=LINE, rotation=90,
        ha="left", va="center",
    )
    arrow(
        axis, (0.91, positions[0]),
        (x + width / 2 + 0.006, positions[0]),
        connectionstyle="arc3",
    )

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    stem = OUTPUT_DIR / "new_algorithm_flowchart"
    for suffix in (".png", ".pdf", ".svg"):
        figure.savefig(
            stem.with_suffix(suffix), bbox_inches="tight",
            facecolor="white", transparent=False,
        )
    plt.close(figure)
    print(f"已生成: {stem}.png")
    print(f"已生成: {stem}.pdf")
    print(f"已生成: {stem}.svg")


if __name__ == "__main__":
    main()
