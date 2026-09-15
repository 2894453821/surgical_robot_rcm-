#!/usr/bin/env python3
"""在圆台+球体有效区域生成随机目标并验证旧式控制器轨迹跟踪。"""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from pathlib import Path
import sys
import time

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

from nasal_channel import (
    independent_bounds,
    reduce_14_to_12,
    set_independent_q,
)
from interactive_mocap_constrained_ik import (
    LegacyStyleController,
    interactive_detection_points,
    restore_original_control_site,
)
from visualize_mujoco import (
    INITIAL_Q,
    MODEL_PATH,
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)

DEFAULT_OUTPUT = ROOT / "data" / "raw" / "random_trajectory_2000.csv"


def parse_args():
    parser = argparse.ArgumentParser(description="旧式控制器随机轨迹实验")
    parser.add_argument("--samples", type=int, default=2000)
    parser.add_argument("--max-steps", type=int, default=350)
    parser.add_argument("--seed", type=int, default=20260704)
    parser.add_argument("--sphere-radius-mm", type=float, default=11.0)
    parser.add_argument("--exclude-true-tip", action="store_true")
    parser.add_argument(
        "--sampling",
        choices=("reachable-walk", "geometric"),
        default="reachable-walk",
    )
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    return parser.parse_args()


def sample_effective_union(rng, channel, workspace, count):
    """在扣除器械半径后的圆台和球体中各取一半目标。"""
    cone_count = count // 2
    sphere_count = count - cone_count
    z = rng.uniform(0.002, channel.length_m - 0.002, cone_count)
    radius = (
        channel.entrance_radius_m
        + z / channel.length_m
        * (channel.deep_radius_m - channel.entrance_radius_m)
        - channel.required_radius_m
    )
    radial = np.sqrt(rng.random(cone_count)) * 0.9 * radius
    angle = rng.uniform(0.0, 2.0 * np.pi, cone_count)
    cone = np.column_stack((
        radial * np.cos(angle), radial * np.sin(angle), z,
    ))

    directions = rng.normal(size=(sphere_count, 3))
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    radii = rng.random(sphere_count) ** (1.0 / 3.0)
    effective_axes = (
        workspace.semi_axes_m - channel.required_radius_m
    )
    sphere = (
        workspace.center_local_m
        + directions * radii[:, None] * 0.9 * effective_axes
    )
    return np.vstack((cone, sphere))


def nearest_neighbor_order(points, start):
    remaining = list(range(len(points)))
    order = []
    current = start
    while remaining:
        candidates = points[remaining]
        local_index = int(np.argmin(
            np.linalg.norm(candidates - current, axis=1)
        ))
        selected = remaining.pop(local_index)
        order.append(selected)
        current = points[selected]
    return np.asarray(order)


def generate_reachable_walk(
    rng, controller, model, data, tip_id, reference, count,
):
    bounds = np.asarray(independent_bounds(model), dtype=float)
    step_scales = np.array([
        0.006, 0.006, 0.006, 0.006, 0.006, 0.006,
        0.0005, 0.006, 0.006, 0.006, 0.006, 0.006,
    ])
    q = reference.copy()
    positions = []
    rotations = []
    configurations = []
    attempts = 0
    while len(positions) < count:
        attempts += 1
        if attempts > count * 200:
            raise RuntimeError("无法生成足够的可行随机轨迹点")
        proposal = np.clip(
            q + rng.normal(size=12) * step_scales,
            bounds[:, 0], bounds[:, 1],
        )
        controller.q = proposal.copy()
        set_independent_q(model, data, proposal)
        if np.min(controller.control_margins()) < 0.0001:
            continue
        q = proposal
        positions.append(data.site_xpos[tip_id].copy())
        rotations.append(
            data.site_xmat[tip_id].reshape(3, 3).copy()
        )
        configurations.append(q.copy())
    print(
        f"生成{count}个可达随机游走点，接受率={count/attempts:.1%}"
    )
    return (
        np.asarray(positions),
        np.asarray(rotations),
        np.asarray(configurations),
    )


def main():
    args = parse_args()
    if args.samples < 1 or args.max_steps < 1:
        raise ValueError("samples和max-steps必须为正数")
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    reference = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    channel = replace(channel, safety_distance_m=0.0)
    if args.sphere_radius_mm <= 0.0:
        raise ValueError("--sphere-radius-mm必须大于0")
    workspace = replace(
        workspace,
        semi_axes_m=np.full(3, args.sphere_radius_mm / 1000.0),
    )
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    restore_original_control_site(model, data, tip_id)
    nominal_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()

    def points():
        result = interactive_detection_points(
            model, data, bottom_id, top_id, origin_ratio,
            channel.frame.origin_world_m,
            channel.frame.rotation_world_from_channel[:, 2],
        )
        return result[:-1] if args.exclude_true_tip else result

    controller = LegacyStyleController(
        model, data, reference, tip_id, points, channel, workspace,
        enforce_safety=True, proactive_safety=False,
    )
    rng = np.random.default_rng(args.seed)
    if args.sampling == "reachable-walk":
        targets, rotations, _ = generate_reachable_walk(
            rng, controller, model, data, tip_id, reference, args.samples
        )
        local_targets = channel.frame.world_to_channel(targets)
    else:
        local_targets = sample_effective_union(
            rng, channel, workspace, args.samples
        )
        initial_local = channel.frame.world_to_channel(
            data.site_xpos[tip_id]
        )
        order = nearest_neighbor_order(local_targets, initial_local)
        local_targets = local_targets[order]
        targets = channel.frame.channel_to_world(local_targets)
        rotations = np.repeat(
            nominal_rotation[None, :, :], args.samples, axis=0
        )
    controller.q = reference.copy()
    set_initial_pose(model, data)
    restore_original_control_site(model, data, tip_id)

    rows = []
    q = reference.copy()
    successes = 0
    start_time = time.perf_counter()
    for index, (local_target, target, target_rotation) in enumerate(
        zip(local_targets, targets, rotations), 1
    ):
        position_error = np.inf
        orientation_error = np.inf
        margin = -np.inf
        steps = 0
        for steps in range(1, args.max_steps + 1):
            (
                q, position_error, orientation_error, margin, _, _,
            ) = controller.step(
                target, target_rotation, "ur_active", q_current=q
            )
            if (
                position_error <= 0.001
                and orientation_error <= np.deg2rad(2.0)
                and margin >= -0.00005
            ):
                break
        success = (
            position_error <= 0.001
            and orientation_error <= np.deg2rad(2.0)
            and margin >= -0.00005
        )
        successes += int(success)
        rows.append({
            "sample_index": index,
            "sampling": args.sampling,
            "local_x_m": local_target[0],
            "local_y_m": local_target[1],
            "local_z_m": local_target[2],
            "success": int(success),
            "steps": steps,
            "position_error_mm": position_error * 1000,
            "orientation_error_deg": np.rad2deg(orientation_error),
            "minimum_margin_mm": margin * 1000,
        })
        if index % 25 == 0 or index == args.samples:
            print(
                f"[{index}/{args.samples}] 成功率="
                f"{successes/index:.1%} ({successes}/{index})"
            )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    elapsed = time.perf_counter() - start_time
    print(
        f"最终成功率={successes/args.samples:.3%} "
        f"({successes}/{args.samples})，耗时={elapsed:.1f}s"
    )
    print(f"已保存: {args.output}")


if __name__ == "__main__":
    main()
