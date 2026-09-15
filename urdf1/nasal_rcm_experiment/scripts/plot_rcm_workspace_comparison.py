#!/usr/bin/env python3
"""绘制RCM工作空间覆盖与全自由度灵巧度热力图。"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import gaussian_filter

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DIR = (
    ROOT / "scripts" / "experiment_outputs"
    / "rcm_workspace_comparison_boundary"
)
DEFAULT_INPUT = DEFAULT_DIR / "rcm_workspace_comparison_boundary.npz"


def parse_args():
    parser = argparse.ArgumentParser(description="绘制RCM工作空间对比图")
    parser.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_DIR)
    return parser.parse_args()


def set_style():
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "Times", "Liberation Serif"],
        "mathtext.fontset": "stix",
        "font.size": 9,
        "axes.labelsize": 10,
        "axes.titlesize": 10,
        "axes.linewidth": 0.8,
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.top": True,
        "ytick.right": True,
        "legend.frameon": False,
        "figure.dpi": 150,
        "savefig.dpi": 600,
    })


def set_union_limits(axis, geom):
    center = geom["center"]
    radial = max(
        geom["r0"], geom["r1"],
        abs(center[0]) + geom["sphere_radius"],
        abs(center[1]) + geom["sphere_radius"],
    )
    z_min = min(0.0, center[2] - geom["sphere_radius"])
    z_max = max(geom["length"], center[2] + geom["sphere_radius"])
    axis.set_xlim(-radial, radial)
    axis.set_ylim(-radial, radial)
    axis.set_zlim(z_min, z_max)
    axis.set_box_aspect((2 * radial, 2 * radial, z_max - z_min))


def configure_3d(axis, title):
    axis.set_title(title, pad=2)
    axis.set_xlabel(r"$x_c$ (mm)", labelpad=0)
    axis.set_ylabel(r"$y_c$ (mm)", labelpad=0)
    axis.set_zlabel(r"$z_c$ (mm)", labelpad=0)
    axis.grid(False)
    axis.view_init(elev=22, azim=-52)
    for pane in (axis.xaxis.pane, axis.yaxis.pane, axis.zaxis.pane):
        pane.set_alpha(0.02)


def geometry(data):
    return {
        "length": float(data["channel_length_m"]) * 1000,
        "r0": float(data["channel_entrance_radius_m"]) * 1000,
        "r1": float(data["channel_deep_radius_m"]) * 1000,
        "center": data["workspace_center_local_m"] * 1000,
        "sphere_radius": float(data["sphere_radius_mm"]),
    }


def inside_cone(x, y, z, geom):
    radius = geom["r0"] + z / geom["length"] * (
        geom["r1"] - geom["r0"]
    )
    return (
        (z >= 0) & (z <= geom["length"])
        & (x * x + y * y <= radius * radius)
    )


def inside_sphere(x, y, z, geom):
    center = geom["center"]
    return (
        (x - center[0]) ** 2
        + (y - center[1]) ** 2
        + (z - center[2]) ** 2
        <= geom["sphere_radius"] ** 2
    )


def draw_union_surface(axis, geom):
    theta = np.linspace(0, 2 * np.pi, 100)
    z = np.linspace(0, geom["length"], 90)
    theta_grid, z_grid = np.meshgrid(theta, z)
    radius = geom["r0"] + z_grid / geom["length"] * (
        geom["r1"] - geom["r0"]
    )
    cone_x = radius * np.cos(theta_grid)
    cone_y = radius * np.sin(theta_grid)
    cone_hidden = inside_sphere(cone_x, cone_y, z_grid, geom)
    cone_x = np.where(cone_hidden, np.nan, cone_x)
    cone_y = np.where(cone_hidden, np.nan, cone_y)
    cone_z = np.where(cone_hidden, np.nan, z_grid)
    axis.plot_surface(
        cone_x, cone_y, cone_z, color="#A6CEE3", alpha=0.12,
        linewidth=0, antialiased=False, shade=False,
    )

    phi = np.linspace(0, np.pi, 80)
    theta_grid, phi_grid = np.meshgrid(theta, phi)
    radius = geom["sphere_radius"]
    center = geom["center"]
    sphere_x = center[0] + radius * np.sin(phi_grid) * np.cos(theta_grid)
    sphere_y = center[1] + radius * np.sin(phi_grid) * np.sin(theta_grid)
    sphere_z = center[2] + radius * np.cos(phi_grid)
    sphere_hidden = inside_cone(
        sphere_x, sphere_y, sphere_z, geom
    )
    sphere_x = np.where(sphere_hidden, np.nan, sphere_x)
    sphere_y = np.where(sphere_hidden, np.nan, sphere_y)
    sphere_z = np.where(sphere_hidden, np.nan, sphere_z)
    axis.plot_surface(
        sphere_x, sphere_y, sphere_z, color="#B2DF8A", alpha=0.12,
        linewidth=0, antialiased=False, shade=False,
    )


def save_both(figure, stem):
    figure.savefig(stem.with_suffix(".png"), bbox_inches="tight")
    figure.savefig(stem.with_suffix(".pdf"), bbox_inches="tight")


def plot_cloud(points, color, title, output, geom):
    figure = plt.figure(figsize=(3.5, 3.2))
    axis = figure.add_subplot(111, projection="3d")
    axis.scatter(
        points[:, 0], points[:, 1], points[:, 2],
        c=color, s=1.0, alpha=0.18, linewidths=0, rasterized=True,
    )
    draw_union_surface(axis, geom)
    configure_3d(axis, title)
    set_union_limits(axis, geom)
    save_both(figure, output)
    plt.close(figure)


def unique_voxel_points(points, voxel_mm=1.0, excluded_voxels=None):
    excluded_voxels = excluded_voxels or set()
    selected = {}
    for point, index in zip(
        points, np.floor(points / voxel_mm).astype(int)
    ):
        key = tuple(index)
        if key not in excluded_voxels and key not in selected:
            selected[key] = point
    if not selected:
        return np.empty((0, 3)), set()
    return np.asarray(list(selected.values())), set(selected)


def plot_overlay(rigid, expanded, output, geom):
    figure = plt.figure(figsize=(3.8, 3.4))
    axis = figure.add_subplot(111, projection="3d")
    rigid_unique, rigid_voxels = unique_voxel_points(rigid)
    expanded_unique, expanded_voxels = unique_voxel_points(
        expanded, excluded_voxels=rigid_voxels
    )
    axis.scatter(
        rigid_unique[:, 0], rigid_unique[:, 1], rigid_unique[:, 2],
        c="#B2182B", s=2.0, alpha=0.35, linewidths=0,
        label=f"Shared workspace ({len(rigid_voxels):,} voxels)",
        rasterized=True,
    )
    draw_union_surface(axis, geom)
    if len(expanded_unique):
        axis.scatter(
            expanded_unique[:, 0], expanded_unique[:, 1],
            expanded_unique[:, 2], c="#2166AC",
            s=2.0, alpha=0.45, linewidths=0,
            label=(
                "Additional all-joint workspace "
                f"({len(expanded_voxels):,} voxels)"
            ),
            rasterized=True,
        )
    configure_3d(axis, "RCM-constrained workspace overlap")
    set_union_limits(axis, geom)
    axis.legend(
        loc="upper left", fontsize=7, markerscale=4,
        handletextpad=0.4, borderaxespad=0.2,
    )
    save_both(figure, output)
    plt.close(figure)


def draw_projected_union(axis, geom, projection, extent):
    x_grid = np.linspace(extent[0], extent[1], 500)
    y_grid = np.linspace(extent[2], extent[3], 500)
    xx, yy = np.meshgrid(x_grid, y_grid)
    if projection == "sagittal":
        # 横轴z、纵轴x；投影内存在某个y即可。
        z, x = xx, yy
        cone_radius = geom["r0"] + z / geom["length"] * (
            geom["r1"] - geom["r0"]
        )
        cone = (
            (z >= 0) & (z <= geom["length"])
            & (np.abs(x) <= cone_radius)
        )
        center = geom["center"]
        sphere = (
            (x - center[0]) ** 2 + (z - center[2]) ** 2
            <= geom["sphere_radius"] ** 2
        )
    else:
        # 横轴x、纵轴y；圆台投影是最大端半径圆盘。
        x, y = xx, yy
        cone_radius = max(geom["r0"], geom["r1"])
        cone = x * x + y * y <= cone_radius * cone_radius
        center = geom["center"]
        sphere = (
            (x - center[0]) ** 2 + (y - center[1]) ** 2
            <= geom["sphere_radius"] ** 2
        )
    union = cone | sphere
    axis.contourf(
        xx, yy, union.astype(float), levels=(0.5, 1.5),
        colors=("#DCEAF2",), alpha=0.28, zorder=0,
    )
    axis.contour(
        xx, yy, union.astype(float), levels=(0.5,),
        colors=("#456A7D",), linewidths=0.9, zorder=3,
    )


def heatmap(
    axis, x, y, values, sample_weights, xlabel, ylabel, title, geom,
    projection,
):
    bins = 180
    if projection == "sagittal":
        radial = max(geom["r0"], geom["r1"])
        extent = (
            min(0.0, geom["center"][2] - geom["sphere_radius"]),
            max(geom["length"], geom["center"][2] + geom["sphere_radius"]),
            min(-radial, geom["center"][0] - geom["sphere_radius"]),
            max(radial, geom["center"][0] + geom["sphere_radius"]),
        )
    else:
        radial = max(geom["r0"], geom["r1"])
        extent = (
            min(-radial, geom["center"][0] - geom["sphere_radius"]),
            max(radial, geom["center"][0] + geom["sphere_radius"]),
            min(-radial, geom["center"][1] - geom["sphere_radius"]),
            max(radial, geom["center"][1] + geom["sphere_radius"]),
        )
    weighted, x_edges, y_edges = np.histogram2d(
        x, y, bins=bins, range=((extent[0], extent[1]), (extent[2], extent[3])),
        weights=values * sample_weights,
    )
    counts, _, _ = np.histogram2d(
        x, y, bins=bins,
        range=((extent[0], extent[1]), (extent[2], extent[3])),
        weights=sample_weights,
    )
    smooth_weighted = gaussian_filter(weighted, sigma=2.0)
    smooth_counts = gaussian_filter(counts, sigma=2.0)
    statistic = np.divide(
        smooth_weighted, smooth_counts,
        out=np.full_like(smooth_weighted, np.nan),
        where=smooth_counts > 0.08,
    )
    draw_projected_union(axis, geom, projection, extent)
    image = axis.pcolormesh(
        x_edges, y_edges, statistic.T, shading="auto",
        cmap="inferno", rasterized=True, zorder=1,
    )
    axis.set_xlabel(xlabel)
    axis.set_ylabel(ylabel)
    axis.set_title(title)
    axis.set_aspect("equal", adjustable="box")
    return image


def plot_dexterity(points, sigma_min, sample_weights, output, geom):
    figure, axes = plt.subplots(
        1, 2, figsize=(7.1, 3.0), constrained_layout=True
    )
    image = heatmap(
        axes[0], points[:, 2], points[:, 0], sigma_min, sample_weights,
        r"$z_c$ (mm)", r"$x_c$ (mm)", "(a) Sagittal projection",
        geom, "sagittal",
    )
    heatmap(
        axes[1], points[:, 0], points[:, 1], sigma_min, sample_weights,
        r"$x_c$ (mm)", r"$y_c$ (mm)", "(b) Axial projection",
        geom, "axial",
    )
    colorbar = figure.colorbar(image, ax=axes, shrink=0.86, pad=0.02)
    colorbar.set_label(r"Median constrained $\sigma_{\min}$")
    save_both(figure, output)
    plt.close(figure)


def main():
    args = parse_args()
    set_style()
    data = np.load(args.input)
    rigid = data["rigid_position_local_m"] * 1000
    expanded = data["full_position_local_m"] * 1000
    full = data["all_workspace_position_local_m"] * 1000
    sigma_min = data["all_workspace_sigma_min"]
    sample_weights = (
        data["all_workspace_importance_weight"]
        if "all_workspace_importance_weight" in data
        else np.ones(len(full))
    )
    geom = geometry(data)
    args.output_dir.mkdir(parents=True, exist_ok=True)

    plot_cloud(
        rigid, "#B2182B",
        f"Rigid-tip baseline (RCM, n={len(rigid):,})",
        args.output_dir / "workspace_rigid_rcm", geom,
    )
    plot_cloud(
        full, "#2166AC", f"All joints (RCM, n={len(full):,})",
        args.output_dir / "workspace_all_joints_rcm", geom,
    )
    plot_overlay(
        rigid, expanded, args.output_dir / "workspace_overlay_rcm", geom,
    )
    plot_dexterity(
        full, sigma_min, sample_weights,
        args.output_dir / "dexterity_heatmap_rcm", geom,
    )
    print(f"图件已保存至: {args.output_dir}")


if __name__ == "__main__":
    main()
