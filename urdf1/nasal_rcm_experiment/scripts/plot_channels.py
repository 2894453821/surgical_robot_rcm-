#!/usr/bin/env python3
"""绘制严格RCM与C4圆台-椭球场景的轴向剖面。"""

from pathlib import Path
import sys

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from nasal_channel import load_experiment_geometry

FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
font_manager.fontManager.addfont(FONT_PATH)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT_PATH).get_name()
plt.rcParams["axes.unicode_minus"] = False


def main() -> None:
    rcm, scenes = load_experiment_geometry(ROOT / "configs" / "channels.json")
    channel, workspace = scenes["C4"]
    figure, axes = plt.subplots(1, 2, figsize=(12, 5))

    axes[0].scatter([0], [0], s=100, color="#d62728", zorder=3)
    axes[0].axvline(0, color="#d62728", linestyle="--", alpha=0.6)
    axes[0].set_title(f"{rcm.name}：{rcm.description}")
    axes[0].set_xlabel("器械横向运动示意")
    axes[0].set_ylabel("RCM轴向位置")
    axes[0].text(0.02, 0.05, "器械轴线必须通过固定点", transform=axes[0].transAxes)
    axes[0].set_xlim(-1, 1)
    axes[0].set_ylim(-1, 1)
    axes[0].grid(alpha=0.25)

    z = np.linspace(0.0, channel.length_m, 200)
    radius = channel.radius_at(z)
    axes[1].fill_between(z * 1000, -radius * 1000, radius * 1000,
                         color="#2678b8", alpha=0.22, label="C4圆台")
    axes[1].plot(z * 1000, radius * 1000, color="#2678b8")
    axes[1].plot(z * 1000, -radius * 1000, color="#2678b8")

    center_z = workspace.center_local_m[2]
    axial = np.linspace(-workspace.semi_axes_m[2], workspace.semi_axes_m[2], 200)
    lateral = workspace.semi_axes_m[0] * np.sqrt(
        np.maximum(0.0, 1.0 - (axial / workspace.semi_axes_m[2]) ** 2)
    )
    ellipsoid_z = (center_z + axial) * 1000
    axes[1].fill_between(ellipsoid_z, -lateral * 1000, lateral * 1000,
                         color="#f28e2b", alpha=0.28, label="椭球工作区")
    axes[1].set_aspect("equal", adjustable="box")
    axes[1].set_title("C4：40 mm圆台 + 半轴13×11×11 mm椭球")
    axes[1].set_xlabel("轴向位置 z (mm)")
    axes[1].set_ylabel("横向范围 (mm)")
    axes[1].grid(alpha=0.25)
    axes[1].legend()

    figure.tight_layout()
    output = ROOT / "figures" / "channel_profiles.png"
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=200)
    print(f"已生成: {output}")


if __name__ == "__main__":
    main()
