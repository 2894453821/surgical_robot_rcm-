#!/usr/bin/env python3
"""在MuJoCo中显示5–12岁等效经鼻通道与机器人初始姿态。"""

from dataclasses import replace
from pathlib import Path
import sys
import time

import mujoco
from mujoco import viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from nasal_channel import ChannelFrame
from visualize_mujoco import (
    MODEL_PATH,
    add_geom,
    channel_rotation,
    detection_points,
    draw_c4,
    draw_detection_points,
    draw_rcm,
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)


ENTRANCE_RADIUS_M = 0.01976 / 2.0
DEEP_RADIUS_M = 0.013
CHANNEL_LENGTH_M = 0.058
WORKSPACE_CENTER_Z_M = 0.068
WORKSPACE_SEMI_AXES_M = np.array([0.014665, 0.010, 0.012])


def optimized_geometry(model, data):
    (
        rcm, channel, workspace, bottom_id, top_id, _
    ) = fixed_geometry_from_initial_pose(model, data)
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    axis = data.site_xpos[top_id] - data.site_xpos[bottom_id]
    axis /= np.linalg.norm(axis)
    rotation = channel_rotation(axis)
    # 将初始末端放在深部椭球中心，入口沿器械轴向前移动68 mm。
    origin = (
        data.site_xpos[tip_id].copy()
        - WORKSPACE_CENTER_Z_M * axis
    )
    frame = ChannelFrame(origin, rotation)
    channel = replace(
        channel,
        entrance_radius_m=ENTRANCE_RADIUS_M,
        deep_radius_m=DEEP_RADIUS_M,
        length_m=CHANNEL_LENGTH_M,
        frame=frame,
    )
    workspace = replace(
        workspace,
        center_local_m=np.array([0.0, 0.0, WORKSPACE_CENTER_Z_M]),
        semi_axes_m=WORKSPACE_SEMI_AXES_M,
        frame=frame,
    )
    rcm = replace(
        rcm, pivot_local_m=np.zeros(3), frame=frame
    )
    site_span = np.linalg.norm(
        data.site_xpos[top_id] - data.site_xpos[bottom_id]
    )
    origin_ratio = np.dot(
        origin - data.site_xpos[bottom_id], axis
    ) / site_span
    return rcm, channel, workspace, bottom_id, top_id, origin_ratio


def main():
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    (
        rcm, channel, workspace, bottom_id, top_id, origin_ratio
    ) = optimized_geometry(model, data)

    print("5–12岁工程等效约束预览")
    print("入口直径: 19.76 mm")
    print("出口直径: 26.00 mm（工程假设）")
    print("圆台长度: 58.00 mm（工程假设）")
    print("椭球中心: z=68.00 mm")
    print("椭球半轴: 14.665 × 10.000 × 12.000 mm")
    print("红球: RCM入口点；绿色检测点: 联合区域内；红色检测点: 区域外")

    with viewer.launch_passive(model, data) as handle:
        handle.cam.lookat[:] = workspace.center_world_m
        handle.cam.distance = 0.22
        handle.cam.azimuth = 135
        handle.cam.elevation = -18
        while handle.is_running():
            mujoco.mj_forward(model, data)
            handle.user_scn.ngeom = 0
            draw_c4(handle.user_scn, channel, workspace)
            draw_rcm(handle.user_scn, rcm)
            points = detection_points(
                model, data, bottom_id, top_id, origin_ratio
            )
            draw_detection_points(
                handle.user_scn, points, channel, workspace
            )
            # 标出椭球中心。
            add_geom(
                handle.user_scn, mujoco.mjtGeom.mjGEOM_SPHERE,
                [0.0015, 0.0, 0.0], workspace.center_world_m,
                np.eye(3), [1.0, 0.85, 0.1, 1.0],
            )
            handle.sync()
            time.sleep(0.016)


if __name__ == "__main__":
    main()
