#!/usr/bin/env python3
"""Load and display the standalone surgical end-effector MJCF."""

from __future__ import annotations

import argparse
from pathlib import Path
import time

import mujoco
from mujoco import viewer


MODEL_PATH = Path(__file__).resolve().parents[1] / "models" / "end_effector_only.xml"
EXPECTED_JOINTS = ("uR6", "line", "xz", "sg1", "sg2", "sg3", "sg4", "sg5", "sg6")
EXPECTED_BODIES = ("uR6_Link", "line_Link", "xz_Link", "sg1_Link", "sg2_Link", "sg3_Link", "sg4_Link", "sg5_Link", "sg6_Link")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="仅显示从 uR6 关节开始的手术末端")
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="只加载并检查模型，不打开图形窗口",
    )
    return parser.parse_args()


def require_named_objects(model: mujoco.MjModel) -> None:
    for name in EXPECTED_JOINTS:
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) == -1:
            raise RuntimeError(f"模型缺少关节: {name}")
    for name in EXPECTED_BODIES:
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) == -1:
            raise RuntimeError(f"模型缺少刚体: {name}")


def main() -> None:
    args = parse_args()
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    require_named_objects(model)
    mujoco.mj_forward(model, data)

    print(f"模型: {MODEL_PATH}")
    print(
        f"仅末端模型加载成功: {model.nbody - 1} 个刚体, "
        f"{model.njnt} 个关节, {model.nu} 个执行器"
    )
    if args.validate_only:
        return

    with viewer.launch_passive(model, data) as handle:
        handle.cam.lookat[:] = model.stat.center
        handle.cam.distance = max(0.35, 2.2 * model.stat.extent)
        handle.cam.azimuth = 135
        handle.cam.elevation = -20
        while handle.is_running():
            step_start = time.time()
            mujoco.mj_step(model, data)
            handle.sync()
            remaining = model.opt.timestep - (time.time() - step_start)
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
