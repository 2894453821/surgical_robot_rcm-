#!/usr/bin/env python3
"""生成用于汇报的圆台+球体联合约束尺寸总图。"""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from plot_rcm_workspace_comparison import (
    DEFAULT_DIR,
    DEFAULT_INPUT,
    configure_3d,
    draw_union_surface,
    geometry,
    set_style,
    set_union_limits,
)


def dimension_arrow(axis, start, end, text, offset=(0, 0)):
    axis.annotate(
        "", xy=end, xytext=start,
        arrowprops={"arrowstyle": "<->", "color": "#222222", "lw": 0.9},
    )
    midpoint = (
        (start[0] + end[0]) / 2 + offset[0],
        (start[1] + end[1]) / 2 + offset[1],
    )
    axis.text(
        midpoint[0], midpoint[1], text,
        ha="center", va="center", fontsize=8,
        bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.8},
    )


def draw_section(axis, geom):
    z = np.linspace(
        min(0.0, geom["center"][2] - geom["sphere_radius"]) - 3,
        max(geom["length"], geom["center"][2] + geom["sphere_radius"]) + 3,
        700,
    )
    x = np.linspace(-24, 24, 500)
    zz, xx = np.meshgrid(z, x)
    cone_radius = geom["r0"] + zz / geom["length"] * (
        geom["r1"] - geom["r0"]
    )
    cone = (
        (zz >= 0) & (zz <= geom["length"])
        & (np.abs(xx) <= cone_radius)
    )
    sphere = (
        (xx - geom["center"][0]) ** 2
        + (zz - geom["center"][2]) ** 2
        <= geom["sphere_radius"] ** 2
    )
    union = cone | sphere
    axis.contourf(
        zz, xx, union.astype(float), levels=(0.5, 1.5),
        colors=("#D9EAF2",), alpha=0.9,
    )
    axis.contour(
        zz, xx, union.astype(float), levels=(0.5,),
        colors=("#24566F",), linewidths=1.4,
    )

    axis.plot(
        geom["center"][2], geom["center"][0], marker="+",
        color="#3A7D44", ms=8, mew=1.2,
    )
    axis.plot(0, 0, marker="o", color="#B2182B", ms=4)
    axis.text(1.0, 1.3, "RCM", color="#B2182B", fontsize=8)

    dimension_arrow(
        axis, (0, -18), (geom["length"], -18),
        f"Cone length $L={geom['length']:.0f}$ mm",
    )
    dimension_arrow(
        axis, (2.0, -geom["r0"]), (2.0, geom["r0"]),
        f"$D_{{in}}={2*geom['r0']:.0f}$ mm", offset=(5.0, 0),
    )
    dimension_arrow(
        axis, (37.0, -geom["r1"]), (37.0, geom["r1"]),
        f"$D_{{out}}={2*geom['r1']:.0f}$ mm", offset=(-4.0, 0),
    )
    dimension_arrow(
        axis, (geom["center"][2], geom["center"][0]),
        (
            geom["center"][2],
            geom["center"][0] + geom["sphere_radius"],
        ),
        f"$R_s={geom['sphere_radius']:.0f}$ mm", offset=(5.5, 0),
    )
    dimension_arrow(
        axis, (0, 22), (geom["center"][2], 22),
        f"Sphere center $z_s={geom['center'][2]:.0f}$ mm",
    )

    axis.text(
        52, -15.5, "Overlap is internal,\nnot a boundary",
        ha="center", va="center", fontsize=7, color="#555555",
    )
    axis.set_xlabel(r"Channel axis $z_c$ (mm)")
    axis.set_ylabel(r"Radial coordinate (mm)")
    axis.set_title("(a) Longitudinal section and dimensions")
    axis.set_xlim(z.min(), z.max())
    axis.set_ylim(-24, 26)
    axis.set_aspect("equal", adjustable="box")


def main():
    set_style()
    data = np.load(DEFAULT_INPUT)
    geom = geometry(data)
    figure = plt.figure(
        figsize=(10.0, 4.8), constrained_layout=True, facecolor="white"
    )
    section = figure.add_subplot(1, 2, 1)
    view = figure.add_subplot(1, 2, 2, projection="3d")
    section.set_facecolor("white")
    view.set_facecolor("white")

    draw_section(section, geom)
    draw_union_surface(view, geom)
    configure_3d(view, "(b) External surface of the union")
    set_union_limits(view, geom)

    output = Path(DEFAULT_DIR) / "constraint_geometry_overview"
    figure.savefig(
        output.with_suffix(".png"), dpi=600, bbox_inches="tight",
        facecolor="white", transparent=False,
    )
    figure.savefig(
        output.with_suffix(".pdf"), bbox_inches="tight",
        facecolor="white", transparent=False,
    )
    print(f"已生成: {output.with_suffix('.png')}")
    print(f"已生成: {output.with_suffix('.pdf')}")


if __name__ == "__main__":
    main()
