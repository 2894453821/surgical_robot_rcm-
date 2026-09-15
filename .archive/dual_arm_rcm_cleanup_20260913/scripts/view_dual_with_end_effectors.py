#!/usr/bin/env python3
"""View the dual AUBO model with fixed surgical end-effectors."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import time

import mujoco
from mujoco import viewer


ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = (
    ROOT / "models" / "dual_i5h_with_surgical_end_effectors.xml"
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="显示安装双手术末端的AUBO双臂")
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="只验证模型，不打开MuJoCo窗口",
    )
    parser.add_argument(
        "--animate-j6",
        action="store_true",
        help="缓慢转动左右AUBO的J6，演示固定法兰随J6旋转",
    )
    return parser.parse_args()


def object_id(model: mujoco.MjModel, object_type, name: str) -> int:
    result = mujoco.mj_name2id(model, object_type, name)
    if result < 0:
        raise RuntimeError(f"模型缺少对象: {name}")
    return result


def validate_mounts(model: mujoco.MjModel) -> None:
    for side in ("left", "right"):
        flange_id = object_id(
            model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_ee_uR6_Link"
        )
        tool_id = object_id(
            model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_tool0_link"
        )
        object_id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_j6")
        if model.body_parentid[flange_id] != tool_id:
            raise RuntimeError(f"{side} 末端法兰没有固定在AUBO tool0上")
        if model.body_jntnum[flange_id] != 0:
            raise RuntimeError(f"{side} 末端法兰仍有独立关节")
        if mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_ee_uR6"
        ) != -1:
            raise RuntimeError(f"{side} 末端不应存在独立uR6关节")


def main() -> None:
    args = parse_args()
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    validate_mounts(model)
    mujoco.mj_forward(model, data)

    j6_actuators = {
        side: object_id(
            model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{side}_act_j6"
        )
        for side in ("left", "right")
    }
    print(f"模型: {MODEL_PATH}")
    print(
        f"加载成功: {model.nbody - 1} 个刚体, {model.njnt} 个关节, "
        f"{model.nu} 个执行器"
    )
    print("左右uR6_Link均为固定法兰；J6带动法兰旋转，xz控制器械自转。")
    print("每侧 seg1_odd/even 控制 sg1–sg6；seg2_odd/even 控制 sg7–sg16。")
    if args.validate_only:
        return

    with viewer.launch_passive(model, data) as handle:
        handle.cam.lookat[:] = (0.0, 0.0, 1.15)
        handle.cam.distance = 3.5
        handle.cam.azimuth = 90.0
        handle.cam.elevation = -18.0
        while handle.is_running():
            step_start = time.perf_counter()
            if args.animate_j6:
                angle = 0.65 * math.sin(0.6 * data.time)
                data.ctrl[j6_actuators["left"]] = angle
                data.ctrl[j6_actuators["right"]] = -angle

            # Hold the complete mechanism against gravity while position
            # actuators track their current zero/default targets.
            data.qfrc_applied[:] = data.qfrc_bias
            mujoco.mj_step(model, data)
            handle.sync()
            remaining = model.opt.timestep - (time.perf_counter() - step_start)
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
