#!/usr/bin/env python3
"""在MuJoCo中显示向后消除后的激活自由度运动。"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

import mujoco
from mujoco import viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

from nasal_channel import (
    INDEPENDENT_DOF_NAMES,
    backward_elimination,
    reduce_14_to_12,
    set_independent_q,
)
from visualize_mujoco import (
    INITIAL_Q,
    MODEL_PATH,
    add_geom,
    detection_points,
    draw_c4,
    draw_detection_points,
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)


def parse_args():
    parser = argparse.ArgumentParser(description="自由度选择结果可视化")
    parser.add_argument(
        "--seconds", type=float, default=6.0,
        help="初始姿态到目标解再返回的周期",
    )
    parser.add_argument("--validate-only", action="store_true")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.seconds <= 0.0:
        raise ValueError("--seconds必须大于0")
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    reference = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    target = data.site_xpos[tip_id].copy()
    target += channel.frame.rotation_world_from_channel[:, 0] * 0.005
    target_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()

    def points():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    print("正在执行向后自由度消除...")
    selection = backward_elimination(
        model=model,
        data=data,
        q12_reference=reference,
        target_position_world=target,
        target_rotation_world=target_rotation,
        tip_site_id=tip_id,
        detection_points_fn=points,
        channel=channel,
        workspace=workspace,
    )
    active_names = [
        name for name, enabled
        in zip(INDEPENDENT_DOF_NAMES, selection.active_mask)
        if enabled
    ]
    locked_names = [
        name for name, enabled
        in zip(INDEPENDENT_DOF_NAMES, selection.active_mask)
        if not enabled
    ]
    print(f"激活({len(active_names)}): {', '.join(active_names)}")
    print(f"锁定({len(locked_names)}): {', '.join(locked_names)}")
    print(
        f"目标解误差: {selection.result.position_error_m*1000:.4f} mm, "
        f"{np.rad2deg(selection.result.orientation_error_rad):.4f}°"
    )
    if args.validate_only:
        return

    state = {"paused": False}

    def key_callback(keycode):
        if keycode == 32:
            state["paused"] = not state["paused"]
            print("暂停" if state["paused"] else "继续")

    with viewer.launch_passive(
        model, data, key_callback=key_callback
    ) as handle:
        handle.cam.lookat[:] = workspace.center_world_m
        handle.cam.distance = 0.60
        handle.cam.azimuth = 135
        handle.cam.elevation = -18
        print("黄色小球为目标；空格暂停或继续。")
        start = time.monotonic()
        frozen_blend = 0.0
        while handle.is_running():
            if state["paused"]:
                blend = frozen_blend
            else:
                phase = ((time.monotonic() - start) / args.seconds) % 1.0
                blend = 0.5 - 0.5 * np.cos(2.0 * np.pi * phase)
                frozen_blend = blend
            q12 = (
                (1.0 - blend) * reference
                + blend * selection.q12
            )
            # 插值中未激活自由度也被显式恢复到参考位置。
            q12[~selection.active_mask] = reference[~selection.active_mask]
            set_independent_q(model, data, q12)

            handle.user_scn.ngeom = 0
            draw_c4(handle.user_scn, channel, workspace)
            draw_detection_points(
                handle.user_scn, points(), channel, workspace
            )
            add_geom(
                handle.user_scn, mujoco.mjtGeom.mjGEOM_SPHERE,
                [0.001, 0.0, 0.0], target, np.eye(3),
                [1.0, 0.85, 0.0, 1.0],
            )
            handle.sync()
            time.sleep(0.016)


if __name__ == "__main__":
    main()
