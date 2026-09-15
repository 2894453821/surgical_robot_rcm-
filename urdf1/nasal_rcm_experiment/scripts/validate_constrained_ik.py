#!/usr/bin/env python3
"""求解一个小幅横向目标，验证全12自由度约束IK。"""

from pathlib import Path
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))
from nasal_channel import reduce_14_to_12, solve_constrained_ik
from visualize_mujoco import (
    INITIAL_Q,
    MODEL_PATH,
    detection_points,
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)


def main():
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    q12_initial = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    tip_id = object_id(
        model, mujoco.mjtObj.mjOBJ_SITE, "ee_site"
    )
    target_position = data.site_xpos[tip_id].copy()
    target_position += channel.frame.rotation_world_from_channel[:, 0] * 0.001
    target_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()

    def points():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    result = solve_constrained_ik(
        model=model,
        data=data,
        q12_initial=q12_initial,
        target_position_world=target_position,
        target_rotation_world=target_rotation,
        tip_site_id=tip_id,
        detection_points_fn=points,
        channel=channel,
        workspace=workspace,
    )
    print(f"求解状态: {result.success} ({result.message})")
    print(f"位置误差: {result.position_error_m*1000:.4f} mm")
    print(f"姿态误差: {np.rad2deg(result.orientation_error_rad):.4f} deg")
    print(f"最小安全余量: {result.minimum_margin_m*1000:.4f} mm")
    print(f"迭代: {result.iterations}, 目标函数计算: {result.evaluations}")
    if not result.success:
        raise RuntimeError("全12自由度约束IK验证失败")


if __name__ == "__main__":
    main()
