#!/usr/bin/env python3
"""在MuJoCo中逐个演示12个独立自由度。"""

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
    MUJOCO_JOINT_NAMES,
    expand_12_to_14,
    reduce_14_to_12,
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

# UR、轴转和蛇骨使用弧度；line使用米。
AMPLITUDES = np.array([
    0.20, 0.20, 0.20, 0.20, 0.20, 0.20,
    0.030, 0.30, 0.20, 0.20, 0.20, 0.20,
])


def set_q12(model, data, q12):
    q14 = expand_12_to_14(q12)
    for name, value in zip(MUJOCO_JOINT_NAMES, q14):
        joint_id = object_id(
            model, mujoco.mjtObj.mjOBJ_JOINT, name
        )
        qpos_address = model.jnt_qposadr[joint_id]
        if model.jnt_limited[joint_id]:
            low, high = model.jnt_range[joint_id]
            value = np.clip(value, low, high)
        data.qpos[qpos_address] = value
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)


def parse_args():
    parser = argparse.ArgumentParser(description="逐个演示12个独立自由度")
    parser.add_argument(
        "--seconds-per-dof", type=float, default=4.0,
        help="每个自由度的演示时间",
    )
    parser.add_argument(
        "--validate-only", action="store_true",
        help="只校验12个动作，不启动图形界面",
    )
    return parser.parse_args()


def validate_motion(model, data, q12_initial):
    for index, name in enumerate(INDEPENDENT_DOF_NAMES):
        for sign in (-1.0, 1.0):
            q12 = q12_initial.copy()
            q12[index] += sign * AMPLITUDES[index]
            set_q12(model, data, q12)
            q14 = data.qpos[:14]
            if not np.isclose(q14[10], q14[8]):
                raise RuntimeError(f"{name}: sg1/sg3耦合失效")
            if not np.isclose(q14[11], q14[9]):
                raise RuntimeError(f"{name}: sg2/sg4耦合失效")
    set_q12(model, data, q12_initial)
    print("12个独立自由度的正、负方向动作校验通过。")


def main():
    args = parse_args()
    if args.seconds_per_dof <= 0.0:
        raise ValueError("--seconds-per-dof必须大于0")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    q12_initial = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)

    validate_motion(model, data, q12_initial)
    if args.validate_only:
        return

    state = {"index": 0, "paused": False, "reset_time": True}

    def key_callback(keycode):
        if keycode in (32,):  # Space
            state["paused"] = not state["paused"]
            print("暂停" if state["paused"] else "继续")
        elif keycode in (78, 110):  # N/n
            state["index"] = (state["index"] + 1) % 12
            state["reset_time"] = True
        elif keycode in (80, 112):  # P/p
            state["index"] = (state["index"] - 1) % 12
            state["reset_time"] = True

    with viewer.launch_passive(
        model, data, key_callback=key_callback
    ) as handle:
        handle.cam.lookat[:] = workspace.center_world_m
        handle.cam.distance = 0.65
        handle.cam.azimuth = 135
        handle.cam.elevation = -18
        print("自动依次演示12个自由度。空格暂停，N下一个，P上一个。")

        start_time = time.monotonic()
        last_index = -1
        while handle.is_running():
            if state["reset_time"]:
                start_time = time.monotonic()
                state["reset_time"] = False

            elapsed = time.monotonic() - start_time
            if not state["paused"] and elapsed >= args.seconds_per_dof:
                state["index"] = (state["index"] + 1) % 12
                start_time = time.monotonic()
                elapsed = 0.0

            index = state["index"]
            if index != last_index:
                name = INDEPENDENT_DOF_NAMES[index]
                if name == "sg1_sg3":
                    detail = "sg1与sg3同步"
                elif name == "sg2_sg4":
                    detail = "sg2与sg4同步"
                else:
                    detail = "单关节"
                print(f"[{index+1:02d}/12] {name}（{detail}）")
                last_index = index

            q12 = q12_initial.copy()
            if not state["paused"]:
                phase = 2.0 * np.pi * elapsed / args.seconds_per_dof
                q12[index] += AMPLITUDES[index] * np.sin(phase)
            set_q12(model, data, q12)

            handle.user_scn.ngeom = 0
            draw_c4(handle.user_scn, channel, workspace)
            points = detection_points(
                model, data, bottom_id, top_id, origin_ratio
            )
            draw_detection_points(
                handle.user_scn, points, channel, workspace
            )

            # 当前自由度用一个紫色标记显示在屏幕中心附近的末端位置。
            tip_id = object_id(
                model, mujoco.mjtObj.mjOBJ_SITE, "ee_site"
            )
            add_geom(
                handle.user_scn, mujoco.mjtGeom.mjGEOM_SPHERE,
                [0.001, 0.0, 0.0], data.site_xpos[tip_id], np.eye(3),
                [1.0, 0.85, 0.0, 0.95],
            )
            handle.sync()
            time.sleep(0.016)


if __name__ == "__main__":
    main()
