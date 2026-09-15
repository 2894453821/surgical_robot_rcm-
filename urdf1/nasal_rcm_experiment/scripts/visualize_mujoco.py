#!/usr/bin/env python3
"""在原始机器人模型上显示固定RCM或圆台-椭球约束场景。"""

from __future__ import annotations

import argparse
from dataclasses import replace
from pathlib import Path
import sys
import time

import mujoco
from mujoco import viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PROJECT_ROOT = ROOT.parent
sys.path.insert(0, str(ROOT / "src"))
from nasal_channel import ChannelFrame, load_experiment_geometry

MODEL_PATH = ROOT / "models" / "mjmodel_12dof.xml"
CONFIG_PATH = ROOT / "configs" / "channels.json"
JOINT_NAMES = [
    "uR1", "uR2", "uR3", "uR4", "uR5", "uR6",
    "line", "xz", "sg1", "sg2", "sg3", "sg4", "sg5", "sg6",
]
INITIAL_Q = np.array([
    0.0314, -0.88, -0.628, 0.314, -1.51, 0.0,
    0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
])


def object_id(model, object_type, name):
    result = mujoco.mj_name2id(model, object_type, name)
    if result == -1:
        raise RuntimeError(f"模型缺少对象: {name}")
    return result


def set_initial_pose(model, data):
    for name, value in zip(JOINT_NAMES, INITIAL_Q):
        joint_id = object_id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        data.qpos[model.jnt_qposadr[joint_id]] = value
    mujoco.mj_forward(model, data)


def channel_rotation(axis_world):
    """构造局部z轴沿器械方向的右手正交坐标系。"""
    z_axis = np.asarray(axis_world, dtype=float)
    z_axis /= np.linalg.norm(z_axis)
    reference = np.array([0.0, 0.0, 1.0])
    if abs(np.dot(z_axis, reference)) > 0.95:
        reference = np.array([0.0, 1.0, 0.0])
    x_axis = np.cross(reference, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    return np.column_stack((x_axis, y_axis, z_axis))


def fixed_geometry_from_initial_pose(model, data):
    bottom_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "cyl_bottom")
    top_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "cyl_top")
    rcm, scenes = load_experiment_geometry(CONFIG_PATH)
    channel, workspace = scenes["C4"]
    tip_site_id = object_id(
        model, mujoco.mjtObj.mjOBJ_SITE, "ee_site"
    )
    nominal_axis = data.site_xpos[top_id] - data.site_xpos[bottom_id]
    nominal_axis /= np.linalg.norm(nominal_axis)
    # 令通道中心轴严格通过初始器械入口和末端，消除由模型标记点
    # 数值偏差造成的径向初始偏置。
    nominal_origin = (
        data.site_xpos[tip_site_id].copy()
        - workspace.center_local_m[2] * nominal_axis
    )
    axis = data.site_xpos[tip_site_id] - nominal_origin
    axis /= np.linalg.norm(axis)
    # 初始末端位于工作区中心；工作区与圆台末端轴向重合3 mm。
    origin = (
        data.site_xpos[tip_site_id].copy()
        - workspace.center_local_m[2] * axis
    )
    rotation = channel_rotation(axis)
    frame = ChannelFrame(origin, rotation)
    site_span = np.linalg.norm(data.site_xpos[top_id] - data.site_xpos[bottom_id])
    origin_ratio = np.dot(
        origin - data.site_xpos[bottom_id], axis
    ) / site_span
    return (
        replace(rcm, frame=frame),
        replace(channel, frame=frame),
        replace(workspace, frame=frame),
        bottom_id,
        top_id,
        origin_ratio,
    )


def detection_points(model, data, bottom_id, top_id, origin_ratio):
    """返回沿直杆、六节蛇骨和真实尖端分布的14个检测点。"""
    bottom = data.site_xpos[bottom_id]
    top = data.site_xpos[top_id]
    moving_entrance_point = bottom + origin_ratio * (top - bottom)
    sg1_id = object_id(model, mujoco.mjtObj.mjOBJ_BODY, "sg1_Link")
    shaft = np.linspace(moving_entrance_point, data.xpos[sg1_id], 7)
    snake = []
    for index in range(1, 7):
        body_id = object_id(
            model, mujoco.mjtObj.mjOBJ_BODY, f"sg{index}_Link"
        )
        snake.append(data.xpos[body_id].copy())
    tip_site_id = object_id(
        model, mujoco.mjtObj.mjOBJ_SITE, "ee_site"
    )
    return np.vstack((shaft, snake, data.site_xpos[tip_site_id].copy()))


def add_geom(scene, geom_type, size, pos, mat, rgba):
    if scene.ngeom >= scene.maxgeom:
        raise RuntimeError("MuJoCo用户场景几何数量不足")
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom,
        type=geom_type,
        size=np.asarray(size, dtype=float),
        pos=np.asarray(pos, dtype=float),
        mat=np.asarray(mat, dtype=float).reshape(9),
        rgba=np.asarray(rgba, dtype=np.float32),
    )
    scene.ngeom += 1


def draw_c4(scene, channel, workspace):
    rotation = channel.frame.rotation_world_from_channel
    segment_count = 18
    dz = channel.length_m / segment_count
    for index in range(segment_count):
        z_mid = (index + 0.5) * dz
        radius = float(channel.radius_at(z_mid))
        center = channel.frame.channel_to_world([0.0, 0.0, z_mid])
        add_geom(
            scene, mujoco.mjtGeom.mjGEOM_CYLINDER,
            [radius, dz / 2.0, 0.0], center, rotation,
            [0.15, 0.55, 1.0, 0.055],
        )
    add_geom(
        scene, mujoco.mjtGeom.mjGEOM_ELLIPSOID,
        workspace.semi_axes_m, workspace.center_world_m, rotation,
        [1.0, 0.55, 0.12, 0.12],
    )


def draw_rcm(scene, rcm):
    add_geom(
        scene, mujoco.mjtGeom.mjGEOM_SPHERE,
        [0.003, 0.0, 0.0], rcm.pivot_world_m, np.eye(3),
        [1.0, 0.1, 0.1, 0.9],
    )


def evaluate_scene_points(points, channel, workspace):
    channel_result = channel.evaluate_world_points(points)
    workspace_result = workspace.evaluate_world_points(points)
    inside = channel_result["inside"] | workspace_result["inside"]
    return channel_result, workspace_result, inside


def draw_detection_points(scene, points, channel, workspace):
    channel_result, _, inside_scene = evaluate_scene_points(
        points, channel, workspace
    )
    for point, inside in zip(points, inside_scene):
        color = [0.1, 1.0, 0.2, 0.9] if inside else [1.0, 0.1, 0.1, 0.9]
        add_geom(
            scene, mujoco.mjtGeom.mjGEOM_SPHERE,
            [0.0012, 0.0, 0.0], point, np.eye(3), color,
        )
    return channel_result, inside_scene


def parse_args():
    parser = argparse.ArgumentParser(description="RCM与圆台-椭球MuJoCo可视化")
    parser.add_argument("--validate-only", action="store_true")
    return parser.parse_args()


def main():
    args = parse_args()
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    (
        rcm, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    points = detection_points(
        model, data, bottom_id, top_id, origin_ratio
    )
    result, _, inside_scene = evaluate_scene_points(points, channel, workspace)
    print(f"模型: {MODEL_PATH}")
    print(f"固定通道入口: {np.round(channel.frame.origin_world_m, 6)} m")
    print(
        f"检测点: {len(points)}, 圆台或椭球内: {np.count_nonzero(inside_scene)}, "
        f"最小径向余量: {result['minimum_clearance_m']*1000:.3f} mm"
    )
    if args.validate_only:
        return

    mode = {"name": "C4"}

    def key_callback(keycode):
        if keycode in (49,):  # 1
            mode["name"] = "C1"
            print("切换至 C1 严格RCM")
        elif keycode in (52,):  # 4
            mode["name"] = "C4"
            print("切换至 C4 圆台-椭球")

    with viewer.launch_passive(
        model, data, key_callback=key_callback
    ) as handle:
        handle.cam.lookat[:] = workspace.center_world_m
        handle.cam.distance = 0.18
        handle.cam.azimuth = 135
        handle.cam.elevation = -18
        print("按 1 显示C1严格RCM，按 4 显示C4圆台-椭球。")
        while handle.is_running():
            mujoco.mj_forward(model, data)
            handle.user_scn.ngeom = 0
            if mode["name"] == "C1":
                draw_rcm(handle.user_scn, rcm)
            else:
                draw_c4(handle.user_scn, channel, workspace)
                points = detection_points(
                    model, data, bottom_id, top_id, origin_ratio
                )
                draw_detection_points(
                    handle.user_scn, points, channel, workspace
                )
            handle.sync()
            time.sleep(0.016)


if __name__ == "__main__":
    main()
