#!/usr/bin/env python3
"""生成C4圆台与蝶窦等效椭球工作区的三维图。"""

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
    _, scenes = load_experiment_geometry(ROOT / "configs" / "channels.json")
    channel, workspace = scenes["C4"]
    figure = plt.figure(figsize=(9, 8))
    axis = figure.add_subplot(111, projection="3d")

    theta = np.linspace(0.0, 2.0 * np.pi, 100)
    z = np.linspace(0.0, channel.length_m, 80)
    theta_grid, z_grid = np.meshgrid(theta, z)
    radius = channel.entrance_radius_m + z_grid / channel.length_m * (
        channel.deep_radius_m - channel.entrance_radius_m
    )
    axis.plot_surface(radius * np.cos(theta_grid) * 1000,
                      radius * np.sin(theta_grid) * 1000, z_grid * 1000,
                      color="#2678b8", alpha=0.25, linewidth=0)

    u, v = np.meshgrid(theta, np.linspace(0.0, np.pi, 80))
    a, b, c = workspace.semi_axes_m
    cx, cy, cz = workspace.center_local_m
    axis.plot_surface((cx + a*np.cos(u)*np.sin(v)) * 1000,
                      (cy + b*np.sin(u)*np.sin(v)) * 1000,
                      (cz + c*np.cos(v)) * 1000,
                      color="#f28e2b", alpha=0.30, linewidth=0)
    axis.plot([0, 0], [0, 0], [0, (cz+c)*1000],
              color="black", linestyle=":", linewidth=1)
    axis.set_xlabel("x (mm)")
    axis.set_ylabel("y (mm)")
    axis.set_zlabel("z (mm)")
    axis.set_title(
        "C4 经鼻等效场景\n"
        "圆台：入口半径10 mm、出口半径15 mm、高40 mm\n"
        "椭球工作区：半轴13×11×11 mm，轴向重合3 mm"
    )
    axis.set_box_aspect((1, 1, 2.2))
    axis.view_init(elev=20, azim=-55)
    figure.tight_layout()
    output = ROOT / "figures" / "channel_profiles_3d.png"
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=200)
    print(f"已生成: {output}")


if __name__ == "__main__":
    main()
