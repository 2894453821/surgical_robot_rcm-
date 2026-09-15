#!/usr/bin/env python3
"""在向后消除序列中选择保持方向覆盖率的最小自由度子集。"""

from __future__ import annotations

import csv
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))
from nasal_channel import (
    INDEPENDENT_DOF_NAMES,
    backward_elimination,
    reduce_14_to_12,
    solve_constrained_ik,
)
from visualize_mujoco import (
    INITIAL_Q,
    MODEL_PATH,
    detection_points,
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)

OUTPUT = ROOT / "data" / "raw" / "dexterous_subset.csv"


def direction_rotations(nominal, channel_rotation, angle_deg=5.0):
    angle = np.deg2rad(angle_deg)
    vectors = (
        np.zeros(3),
        angle * channel_rotation[:, 0],
        -angle * channel_rotation[:, 0],
        angle * channel_rotation[:, 1],
        -angle * channel_rotation[:, 1],
    )
    return [
        Rotation.from_rotvec(vector).as_matrix() @ nominal
        for vector in vectors
    ]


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
    target_position += channel.frame.rotation_world_from_channel[:, 0] * 0.005
    nominal_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()

    def points():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    print("生成向后消除嵌套子集...")
    selection = backward_elimination(
        model=model,
        data=data,
        q12_reference=reference,
        target_position_world=target_position,
        target_rotation_world=nominal_rotation,
        tip_site_id=tip_id,
        detection_points_fn=points,
        channel=channel,
        workspace=workspace,
    )
    rotations = direction_rotations(
        nominal_rotation, channel.frame.rotation_world_from_channel
    )
    records = []
    direction_seeds = [None] * len(rotations)
    direction_errors = [None] * len(rotations)
    # 从少到多评估；小子集可行解可直接作为其超集的可行热启动。
    for step in reversed(selection.history):
        reachable = 0
        errors = []
        for direction_index, desired_rotation in enumerate(rotations):
            seed = (
                direction_seeds[direction_index]
                if direction_seeds[direction_index] is not None
                else step.result.q12
            )
            result = solve_constrained_ik(
                model=model,
                data=data,
                q12_initial=seed,
                target_position_world=target_position,
                target_rotation_world=desired_rotation,
                tip_site_id=tip_id,
                detection_points_fn=points,
                channel=channel,
                workspace=workspace,
                active_mask=step.active_mask,
                locked_q12=reference,
                max_iterations=180,
            )
            if result.success:
                direction_seeds[direction_index] = result.q12.copy()
                direction_errors[direction_index] = (
                    result.position_error_m * 1000
                )
                reachable += 1
                errors.append(direction_errors[direction_index])
            elif direction_seeds[direction_index] is not None:
                # 当前mask是上一mask的超集，上一可行解在当前集合中仍可行。
                reachable += 1
                errors.append(direction_errors[direction_index])
            else:
                errors.append(result.position_error_m * 1000)
        count = int(np.count_nonzero(step.active_mask))
        coverage = reachable / len(rotations)
        names = [
            name for name, enabled
            in zip(INDEPENDENT_DOF_NAMES, step.active_mask) if enabled
        ]
        records.append({
            "active_dof_count": count,
            "active_mask": "".join(
                step.active_mask.astype(int).astype(str)
            ),
            "active_names": "|".join(names),
            "reachable_directions": reachable,
            "direction_samples": len(rotations),
            "orientation_coverage": coverage,
            "maximum_position_error_mm": max(errors),
        })
        print(
            f"激活数={count:2d} 覆盖率={coverage:.3f} "
            f"({reachable}/{len(rotations)})"
        )

    full_record = next(
        record for record in records if record["active_dof_count"] == 12
    )
    full_coverage = full_record["orientation_coverage"]
    threshold = 0.95 * full_coverage
    qualified = [
        record for record in records
        if record["orientation_coverage"] >= threshold
    ]
    best = min(qualified, key=lambda record: record["active_dof_count"])
    print(
        f"\n全自由度覆盖率={full_coverage:.3f}, 95%阈值={threshold:.3f}"
    )
    print(
        f"最小高效自由度 k*={best['active_dof_count']}: "
        f"{best['active_names'].replace('|', ', ')}"
    )

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    with OUTPUT.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    print(f"已保存: {OUTPUT}")


if __name__ == "__main__":
    main()
