#!/usr/bin/env python3
"""在有效椭球内部及边界随机采样位置和姿态。"""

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

SUBSET_INPUT = ROOT / "data" / "raw" / "dexterous_subset.csv"
OUTPUT = ROOT / "data" / "raw" / "random_workspace_200.csv"


def parse_args():
    parser = argparse.ArgumentParser(description="随机工作空间位置姿态实验")
    parser.add_argument("--samples", type=int, default=200)
    parser.add_argument("--boundary-fraction", type=float, default=0.5)
    parser.add_argument("--angle-deg", type=float, default=5.0)
    parser.add_argument("--seed", type=int, default=20260704)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    return parser.parse_args()


def read_rows(path):
    with path.open("r", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def mask_from_text(text):
    return np.array([value == "1" for value in text.zfill(12)])


def dexterous_mask():
    rows = read_rows(SUBSET_INPUT)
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


def random_unit_vectors(rng, count):
    vectors = rng.normal(size=(count, 3))
    return vectors / np.linalg.norm(vectors, axis=1, keepdims=True)


def sample_local_targets(rng, workspace, effective_axes, count, boundary_count):
    directions = random_unit_vectors(rng, count)
    radii = rng.random(count) ** (1.0 / 3.0)
    radii[:boundary_count] = 1.0
    offsets = directions * radii[:, None] * effective_axes
    return workspace.center_local_m + offsets, radii


def main():
    args = parse_args()
    if args.samples < 2:
        raise ValueError("--samples必须至少为2")
    if not 0.0 <= args.boundary_fraction <= 1.0:
        raise ValueError("--boundary-fraction必须在0到1之间")
    if args.angle_deg < 0.0:
        raise ValueError("--angle-deg不能为负")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    reference = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    nominal_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()
    channel_rotation = channel.frame.rotation_world_from_channel
    fixed_mask = dexterous_mask()

    effective_axes = workspace.semi_axes_m - channel.required_radius_m
    if np.any(effective_axes <= 0.0):
        raise RuntimeError("有效椭球半轴非正")
    boundary_count = round(args.samples * args.boundary_fraction)
    rng = np.random.default_rng(args.seed)
    local_targets, normalized_radii = sample_local_targets(
        rng, workspace, effective_axes, args.samples, boundary_count
    )
    order = rng.permutation(args.samples)
    local_targets = local_targets[order]
    normalized_radii = normalized_radii[order]
    targets = channel.frame.channel_to_world(local_targets)
    pitch_angles = rng.uniform(-args.angle_deg, args.angle_deg, args.samples)
    yaw_angles = rng.uniform(-args.angle_deg, args.angle_deg, args.samples)

    def points():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    records = []
    for sample_index, (
        local_target, target, normalized_radius, pitch_deg, yaw_deg
    ) in enumerate(zip(
        local_targets, targets, normalized_radii, pitch_angles, yaw_angles
    ), 1):
        vector = (
            np.deg2rad(pitch_deg) * channel_rotation[:, 0]
            + np.deg2rad(yaw_deg) * channel_rotation[:, 1]
        )
        desired_rotation = (
            Rotation.from_rotvec(vector).as_matrix() @ nominal_rotation
        )
        fixed_result = None
        strategies = (
            ("fixed6", fixed_mask),
            ("full12", np.ones(12, dtype=bool)),
        )
        for strategy, mask in strategies:
            seed = (
                fixed_result.q12
                if strategy == "full12" and fixed_result.success
                else reference
            )
            start = time.perf_counter()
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
                locked_q12=reference,
                max_iterations=250,
            )
            elapsed = time.perf_counter() - start
            if strategy == "fixed6":
                fixed_result = result
            # fixed6是full12的子集，其可行解也是full12的可行解。
            reported = (
                fixed_result
                if (
                    strategy == "full12"
                    and not result.success
                    and fixed_result.success
                )
                else result
            )
            records.append({
                "sample_index": sample_index,
                "seed": args.seed,
                "region": (
                    "boundary"
                    if np.isclose(normalized_radius, 1.0)
                    else "interior"
                ),
                "normalized_radius": normalized_radius,
                "local_x_m": local_target[0],
                "local_y_m": local_target[1],
                "local_z_m": local_target[2],
                "target_x_m": target[0],
                "target_y_m": target[1],
                "target_z_m": target[2],
                "pitch_deg": pitch_deg,
                "yaw_deg": yaw_deg,
                "strategy": strategy,
                "reachable": int(reported.success),
                "position_error_mm": reported.position_error_m * 1000,
                "orientation_error_deg": np.rad2deg(
                    reported.orientation_error_rad
                ),
                "minimum_constraint_margin_mm":
                    reported.minimum_margin_m * 1000,
                "computation_time_s": elapsed,
                "active_mask": "".join(mask.astype(int).astype(str)),
            })
        if sample_index % 10 == 0 or sample_index == args.samples:
            fixed_success = sum(
                int(row["reachable"]) for row in records
                if row["strategy"] == "fixed6"
            )
            full_success = sum(
                int(row["reachable"]) for row in records
                if row["strategy"] == "full12"
            )
            print(
                f"[{sample_index}/{args.samples}] "
                f"fixed6={fixed_success}/{sample_index}, "
                f"full12={full_success}/{sample_index}"
            )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    print(f"已保存: {args.output}")


if __name__ == "__main__":
    main()
