#!/usr/bin/env python3
"""验证关节锁定和向后自由度消除。"""

from pathlib import Path
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))
from nasal_channel import (
    INDEPENDENT_DOF_NAMES,
    backward_elimination,
    reduce_14_to_12,
)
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
    reference = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    target_position = data.site_xpos[tip_id].copy()
    target_position += (
        channel.frame.rotation_world_from_channel[:, 0] * 0.005
    )
    target_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()

    def points():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    selection = backward_elimination(
        model=model,
        data=data,
        q12_reference=reference,
        target_position_world=target_position,
        target_rotation_world=target_rotation,
        tip_site_id=tip_id,
        detection_points_fn=points,
        channel=channel,
        workspace=workspace,
    )
    print("\n向后消除过程:")
    for step_index, step in enumerate(selection.history):
        names = [
            name for name, enabled
            in zip(INDEPENDENT_DOF_NAMES, step.active_mask)
            if enabled
        ]
        removed = step.removed_name or "无（全自由度基线）"
        print(
            f"{step_index:02d}: 删除={removed:<16} "
            f"激活数={len(names):2d} "
            f"位置误差={step.result.position_error_m*1000:.4f} mm "
            f"姿态误差={np.rad2deg(step.result.orientation_error_rad):.4f}°"
        )
    active_names = [
        name for name, enabled
        in zip(INDEPENDENT_DOF_NAMES, selection.active_mask)
        if enabled
    ]
    print(f"\n最终激活自由度({len(active_names)}): {', '.join(active_names)}")
    print("最终激活掩码:", selection.active_mask.astype(int).tolist())


if __name__ == "__main__":
    main()
