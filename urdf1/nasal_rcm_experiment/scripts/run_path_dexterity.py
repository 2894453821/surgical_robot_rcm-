#!/usr/bin/env python3
"""比较三种自由度策略沿路径的局部方向覆盖率。"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys
import time

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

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

PATH_INPUT = ROOT / "data" / "raw" / "dof_selection_path.csv"
SUBSET_INPUT = ROOT / "data" / "raw" / "dexterous_subset.csv"
OUTPUT = ROOT / "data" / "raw" / "path_dexterity.csv"


def parse_args():
    parser = argparse.ArgumentParser(description="沿路径验证方向灵巧度")
    parser.add_argument("--angle-deg", type=float, default=5.0)
    parser.add_argument("--grid", type=int, default=3)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    return parser.parse_args()


def read_rows(path):
    with path.open("r", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def mask_from_text(text):
    return np.array([value == "1" for value in text.zfill(12)])


def dexterous_mask(rows):
    full = next(
        row for row in rows if int(row["active_dof_count"]) == 12
    )
    threshold = 0.95 * float(full["orientation_coverage"])
    qualified = [
        row for row in rows
        if float(row["orientation_coverage"]) >= threshold
    ]
    best = min(qualified, key=lambda row: int(row["active_dof_count"]))
    return mask_from_text(best["active_mask"])


def main():
    args = parse_args()
    if args.grid < 3 or args.grid % 2 == 0:
        raise ValueError("--grid必须是大于等于3的奇数")
    path_rows = read_rows(PATH_INPUT)
    fixed_mask = dexterous_mask(read_rows(SUBSET_INPUT))

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    initial_reference = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    nominal_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()
    channel_rotation = channel.frame.rotation_world_from_channel
    angles = np.linspace(-args.angle_deg, args.angle_deg, args.grid)
    direction_vectors = [
        (
            f"pitch_{pitch_deg:+g}_yaw_{yaw_deg:+g}",
            np.deg2rad(pitch_deg) * channel_rotation[:, 0]
            + np.deg2rad(yaw_deg) * channel_rotation[:, 1],
            pitch_deg,
            yaw_deg,
        )
        for pitch_deg in angles
        for yaw_deg in angles
    ]

    def points():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    records = []
    for path_index, row in enumerate(path_rows, 1):
        target = np.array([
            float(row["target_position_x"]),
            float(row["target_position_y"]),
            float(row["target_position_z"]),
        ])
        path_solution = np.array([
            float(row[f"q{index}"]) for index in range(1, 13)
        ])
        point_mask = mask_from_text(row["active_mask"])
        strategies = (
            ("dexterous_fixed", fixed_mask, initial_reference),
            ("full12", np.ones(12, dtype=bool), initial_reference),
            ("point_minimal", point_mask, path_solution),
        )
        fixed_results = {}
        for strategy, mask, locked in strategies:
            reachable = 0
            for direction, vector, pitch_deg, yaw_deg in direction_vectors:
                desired_rotation = (
                    Rotation.from_rotvec(vector).as_matrix()
                    @ nominal_rotation
                )
                start = time.perf_counter()
                fixed_result = fixed_results.get(direction)
                seed = (
                    fixed_result.q12
                    if strategy == "full12" and fixed_result.success
                    else path_solution
                )
                result = solve_constrained_ik(
                    model=model,
                    data=data,
                    q12_initial=seed,
                    target_position_world=target,
                    target_rotation_world=desired_rotation,
                    tip_site_id=tip_id,
                    detection_points_fn=points,
                    channel=channel,
                    workspace=workspace,
                    active_mask=mask,
                    locked_q12=locked,
                    max_iterations=180,
                )
                elapsed = time.perf_counter() - start
                if strategy == "dexterous_fixed":
                    fixed_results[direction] = result
                # fixed_mask是full12的子集；其可行解在full12中仍严格可行。
                reported = (
                    fixed_result
                    if (
                        strategy == "full12"
                        and not result.success
                        and fixed_result is not None
                        and fixed_result.success
                    )
                    else result
                )
                reachable += int(reported.success)
                records.append({
                    "path_s": float(row["path_s"]),
                    "strategy": strategy,
                    "direction": direction,
                    "pitch_deg": pitch_deg,
                    "yaw_deg": yaw_deg,
                    "reachable": int(reported.success),
                    "position_error_mm": reported.position_error_m * 1000,
                    "orientation_error_deg": np.rad2deg(
                        reported.orientation_error_rad
                    ),
                    "minimum_constraint_margin_mm":
                        reported.minimum_margin_m * 1000,
                    "computation_time_s": elapsed,
                    "active_dof_count": int(np.count_nonzero(mask)),
                    "active_mask": "".join(mask.astype(int).astype(str)),
                })
            print(
                f"[{path_index}/{len(path_rows)}] s={float(row['path_s']):.2f} "
                f"{strategy:16s} 覆盖率={reachable / len(direction_vectors):.3f} "
                f"({reachable}/{len(direction_vectors)})"
            )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    print(f"已保存: {args.output}")


if __name__ == "__main__":
    main()
