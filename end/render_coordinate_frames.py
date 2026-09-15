#!/usr/bin/env python3
"""Export local coordinate frames from the compiled MuJoCo model to a PNG."""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("MPLCONFIGDIR", "/tmp/end_coordinate_frames_mpl")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parent
COLORS = ("#e53935", "#18a558", "#246bfd")


def draw_meshes(ax, model, data, low, high, alpha):
    for geom in range(model.ngeom):
        if model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mesh = model.geom_dataid[geom]
        start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
        vertices = (model.mesh_vert[start:start + count]
                    @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]) * 1000
        start, count = model.mesh_faceadr[mesh], model.mesh_facenum[mesh]
        triangles = vertices[model.mesh_face[start:start + count]]
        triangles = triangles[(triangles[:, :, 2].min(axis=1) >= low)
                              & (triangles[:, :, 2].max(axis=1) <= high)]
        if len(triangles):
            normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
            normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-15)
            shade = 0.60 + 0.25 * np.abs(normals @ np.array([0.4, -0.5, 0.768]))
            rgba = np.column_stack([shade * 0.88, shade * 0.94, shade, np.full(len(shade), alpha)])
            ax.add_collection3d(Poly3DCollection(triangles, facecolors=rgba, linewidth=0, zorder=1))


def draw_frame(ax, data, name, label_axes, show_name=True):
    body = data.body(name + "_Link")
    draw_axes(ax, body.xpos * 1000, body.xmat.reshape(3, 3), name, label_axes, show_name)


def draw_axes(ax, origin, rotation, name, label_axes, show_name=True):
    ax.scatter(*origin, s=10, c="#233247", depthshade=False, zorder=12)
    for axis, color in enumerate(COLORS):
        direction = rotation[:, axis] * 3.0
        ax.quiver(*origin, *direction, color=color, linewidth=1.8,
                  arrow_length_ratio=0.18, normalize=False, zorder=10)
        if label_axes:
            tip = origin + direction * 1.10
            # Offset the collinear X labels slightly for readable adjacent frames.
            if axis == 0:
                tip += rotation[:, 1] * 0.35
            ax.text(*tip, "XYZ"[axis], color=color, fontsize=11, weight="bold", zorder=15)
    if show_name:
        label = origin + np.array([0, 5, 0])
        ax.text(*label, name, fontsize=10, color="#233247", zorder=15)


def draw_shaft_panels(figure, grid, model, data):
    # The corrected URDF defines base_link at the world origin. At q_xz=0,
    # its frame and xz_Link coincide; do not draw fictitiously separated frames.
    source = ET.parse(ROOT / "urdf" / "xz_sg1_corrected.urdf").getroot()
    joint = source.find("joint[@name='xz']")
    assert joint.find("parent").get("link") == "base_link"
    assert joint.find("child").get("link") == "xz_Link"
    for attribute in ("xyz", "rpy"):
        np.testing.assert_allclose(np.fromstring(joint.find("origin").get(attribute), sep=" "), 0)
    np.testing.assert_allclose(data.body("xz_Link").xpos, 0, atol=1e-12)
    np.testing.assert_allclose(data.body("xz_Link").xmat.reshape(3, 3), np.eye(3), atol=1e-12)

    ax = figure.add_subplot(grid[0, 0], projection="3d", computed_zorder=False)
    ax.set_proj_type("ortho")
    draw_meshes(ax, model, data, -0.01, 385, 0.45)
    draw_frame(ax, data, "xz", False, show_name=False)
    for name, label, offset in (
        ("xz", "base_link / xz_Link 原点\nZ = 0 mm", [0, 22, 0]),
        ("sg1", "sg1 原点\nZ = 353 mm", [0, 22, 0]),
    ):
        point = data.body(name + "_Link").xpos * 1000
        ax.scatter(*point, c="#233247", s=12, depthshade=False, zorder=12)
        ax.text(*(point + offset), label, fontsize=10, color="#233247", zorder=15)
    ax.text(0, 22, 175, "xz_Link 长杆\n沿自身 +Z 延伸", fontsize=11, color="#233247")
    ax.set(xlim=(-35, 35), ylim=(-35, 35), zlim=(-12, 395))
    ax.set_box_aspect((70, 70, 407))
    ax.view_init(elev=10, azim=40)
    ax.set_axis_off()
    ax.set_title("长杆整体与坐标原点", fontsize=15, pad=8, color="#233247")

    ax = figure.add_subplot(grid[1, 0], projection="3d", computed_zorder=False)
    ax.set_proj_type("ortho")
    draw_meshes(ax, model, data, -0.01, 5, 0.14)
    draw_axes(ax, np.zeros(3), np.eye(3), "base_link / xz_Link", True, show_name=False)
    ax.set(xlim=(-4, 4), ylim=(-4, 4), zlim=(-1, 5))
    ax.set_box_aspect((8, 8, 6))
    ax.view_init(elev=16, azim=40)
    ax.set_axis_off()
    ax.set_title("杆尾放大：base_link / xz_Link", fontsize=14, pad=5, color="#233247")
    ax.text2D(0.5, -0.01, "零位时两套坐标系完全重合\nbase_link 固定；xz_Link 绕共同的 Z 轴转动",
              transform=ax.transAxes, ha="center", fontsize=10, color="#586579")


def main():
    plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False})
    model = mujoco.MjModel.from_xml_path(str(ROOT / "urdf" / "mjmodel.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    figure = plt.figure(figsize=(19, 11), facecolor="white")
    figure.suptitle("长杆与蛇骨坐标系 · 零位姿态", fontsize=23, weight="bold", y=0.97)
    figure.text(0.5, 0.925, "根据当前修正模型绘制 · base_link 采用配套 URDF 的固定参考系 · 每根坐标轴长 3 mm",
                ha="center", fontsize=11, color="#586579")
    grid = figure.add_gridspec(2, 3, height_ratios=[1.45, 1], hspace=0.16)
    draw_shaft_panels(figure, grid, model, data)
    panels = [([f"sg{i}" for i in range(1, 17)], 350, 385, "蛇骨整体：sg1–sg16", False),
              (["sg1", "sg2", "sg3"], 351, 360, "局部放大：sg1、sg2、sg3", True)]
    for panel, (names, low, high, title, labels) in enumerate(panels, 1):
        ax = figure.add_subplot(grid[:, panel], projection="3d", computed_zorder=False)
        ax.set_proj_type("ortho")
        draw_meshes(ax, model, data, low, high, 0.16 if labels else 0.28)
        for name in names:
            draw_frame(ax, data, name, labels)
        ax.set(xlim=(-4.5, 5.5), ylim=(-4.5, 5.5), zlim=(low, high))
        ax.set_box_aspect((10, 10, high - low))
        ax.view_init(elev=16, azim=40)
        ax.set_axis_off()
        ax.set_title(title, fontsize=15, pad=8, color="#233247")
    figure.legend([Line2D([0], [0], color=color, lw=3) for color in COLORS],
                  ["局部 +X", "局部 +Y", "局部 +Z"], loc="lower center", ncol=3,
                  frameon=False, bbox_to_anchor=(0.5, 0.085), fontsize=13)
    figure.text(0.5, 0.055, "黑点为连杆坐标原点；箭头表示正方向。网格淡化显示，坐标轴置于前景便于辨认。",
                ha="center", fontsize=10, color="#586579")
    figure.text(0.5, 0.025, "蛇骨沿局部 X 方向连接，相邻弯曲轴交替；实际关节转轴为局部 −Z。",
                ha="center", fontsize=11, color="#233247")
    figure.subplots_adjust(left=0.02, right=0.98, top=0.86, bottom=0.16, wspace=0.07)
    output = ROOT / "coordinate_frames.png"
    figure.savefig(output, dpi=180, facecolor="white")
    plt.close(figure)
    print(output)


if __name__ == "__main__":
    main()
