#!/usr/bin/env python3
"""比较全12自由度与自适应子集的局部方向覆盖率。"""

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
from nasal_channel import (
    INDEPENDENT_DOF_NAMES,
    set_independent_q,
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

PATH_RESULTS = ROOT / "data" / "raw" / "dof_selection_path.csv"
OUTPUT = ROOT / "data" / "raw" / "orientation_coverage.csv"


def parse_args():
    parser = argparse.ArgumentParser(description="局部方向覆盖率实验")
    parser.add_argument("--angle-deg", type=float, default=5.0)
    parser.add_argument("--grid", type=int, default=3)
    return parser.parse_args()


def center_path_row():
    with PATH_RESULTS.open("r", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    return min(rows, key=lambda row: abs(float(row["path_s"]) - 0.5))


def main():
    args = parse_args()
    if args.grid < 3 or args.grid % 2 == 0:
        raise ValueError("--grid必须是大于等于3的奇数")
    row = center_path_row()
    reference = np.array([float(row[f"q{i}"]) for i in range(1, 13)])
    selected_mask = np.array(
        [value == "1" for value in row["active_mask"].zfill(12)]
    )

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    set_independent_q(model, data, reference)
    target_position = np.array([
        float(row["target_position_x"]),
        float(row["target_position_y"]),
        float(row["target_position_z"]),
    ])
    nominal_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()
    channel_rotation = channel.frame.rotation_world_from_channel

    def points():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    angles = np.linspace(-args.angle_deg, args.angle_deg, args.grid)
    records = []
    masks = {
        "full12": np.ones(12, dtype=bool),
        "selected": selected_mask,
    }
    for strategy, mask in masks.items():
        reachable_count = 0
        for pitch_deg in angles:
            for yaw_deg in angles:
                rotation_vector_world = (
                    np.deg2rad(pitch_deg) * channel_rotation[:, 0]
                    + np.deg2rad(yaw_deg) * channel_rotation[:, 1]
                )
                desired_rotation = (
                    Rotation.from_rotvec(rotation_vector_world).as_matrix()
                    @ nominal_rotation
                )
                start = time.perf_counter()
                result = solve_constrained_ik(
                    model=model,
                    data=data,
                    q12_initial=reference,
                    target_position_world=target_position,
                    target_rotation_world=desired_rotation,
                    tip_site_id=tip_id,
                    detection_points_fn=points,
                    channel=channel,
                    workspace=workspace,
                    active_mask=mask,
                    locked_q12=reference,
                    max_iterations=180,
                )
                elapsed = time.perf_counter() - start
                reachable_count += int(result.success)
                records.append({
                    "strategy": strategy,
                    "pitch_deg": pitch_deg,
                    "yaw_deg": yaw_deg,
                    "reachable": int(result.success),
                    "position_error_mm": result.position_error_m * 1000,
                    "orientation_error_deg": np.rad2deg(
                        result.orientation_error_rad
                    ),
                    "minimum_constraint_margin_mm":
                        result.minimum_margin_m * 1000,
                    "computation_time_s": elapsed,
                    "active_dof_count": int(np.count_nonzero(mask)),
                    "active_mask": "".join(mask.astype(int).astype(str)),
                })
                print(
                    f"{strategy:8s} pitch={pitch_deg:+.1f}° "
                    f"yaw={yaw_deg:+.1f}° reachable={result.success}"
                )
        coverage = reachable_count / (args.grid * args.grid)
        names = [
            name for name, enabled
            in zip(INDEPENDENT_DOF_NAMES, mask) if enabled
        ]
        print(
            f"{strategy}方向覆盖率: {coverage:.3f} "
            f"({reachable_count}/{args.grid*args.grid}), "
            f"激活: {', '.join(names)}"
        )

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    with OUTPUT.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    print(f"已保存: {OUTPUT}")


if __name__ == "__main__":
    main()
