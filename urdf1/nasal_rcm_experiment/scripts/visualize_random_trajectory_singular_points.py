#!/usr/bin/env python3
"""筛选并在MuJoCo中回放2000点轨迹中的20个代表性困难/近奇异构型。"""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from pathlib import Path
import sys
import time

import mujoco
from mujoco import viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

from nasal_channel import expansion_matrix, reduce_14_to_12, set_independent_q
from interactive_mocap_constrained_ik import (
    LegacyStyleController,
    interactive_detection_points,
    restore_original_control_site,
)
from run_random_trajectory_legacy import generate_reachable_walk
from visualize_mujoco import (
    INITIAL_Q,
    MODEL_PATH,
    add_geom,
    draw_c4,
    draw_detection_points,
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)

INPUT = ROOT / "data" / "raw" / "random_trajectory_2000.csv"
OUTPUT = ROOT / "data" / "raw" / "random_trajectory_singular_20.csv"
CHARACTERISTIC_LENGTH_M = 0.05


def parse_args():
    parser = argparse.ArgumentParser(description="2000点轨迹代表性近奇异点回放")
    parser.add_argument("--count", type=int, default=20)
    parser.add_argument("--seed", type=int, default=20260704)
    parser.add_argument("--seconds-per-point", type=float, default=2.0)
    parser.add_argument("--validate-only", action="store_true")
    parser.add_argument("--input", type=Path, default=INPUT)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    return parser.parse_args()


def read_results(path):
    with path.open("r", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def scaled_jacobian_metrics(model, data, site_id):
    jac_pos = np.zeros((3, model.nv))
    jac_rot = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jac_pos, jac_rot, site_id)
    mapping = expansion_matrix()
    jacobian = np.vstack((
        jac_pos @ mapping,
        CHARACTERISTIC_LENGTH_M * jac_rot @ mapping,
    ))
    singular_values = np.linalg.svd(jacobian, compute_uv=False)
    sigma_min = float(singular_values[-1])
    condition = float(singular_values[0] / max(sigma_min, 1e-12))
    return sigma_min, condition


def percentile_rank(values, high_is_difficult):
    values = np.asarray(values, dtype=float)
    order = np.argsort(values if high_is_difficult else -values)
    ranks = np.empty(len(values), dtype=float)
    ranks[order] = np.linspace(0.0, 1.0, len(values))
    return ranks


def select_spatially_diverse(metrics, count):
    """从困难度前35%中兼顾评分和空间覆盖贪心选择。"""
    count = min(count, len(metrics))
    scores = np.array([item["difficulty_score"] for item in metrics])
    candidate_count = min(len(metrics), max(count * 8, int(len(metrics) * 0.35)))
    candidates = np.argsort(scores)[-candidate_count:]
    positions = np.array([item["local_position"] for item in metrics])
    span = np.ptp(positions, axis=0)
    normalized = (positions - positions.min(axis=0)) / np.maximum(span, 1e-9)

    selected = [int(candidates[np.argmax(scores[candidates])])]
    remaining = set(int(index) for index in candidates) - set(selected)
    while len(selected) < count and remaining:
        best = max(
            remaining,
            key=lambda index: (
                0.65 * scores[index]
                + 0.35 * min(
                    np.linalg.norm(normalized[index] - normalized[chosen])
                    for chosen in selected
                )
            ),
        )
        selected.append(best)
        remaining.remove(best)
    return sorted(selected, key=lambda index: metrics[index]["sample_index"])


def save_selection(path, selected):
    rows = []
    for rank, item in enumerate(selected, 1):
        row = {
            "selection_rank": rank,
            "sample_index": item["sample_index"],
            "success": int(item["success"]),
            "local_x_m": item["local_position"][0],
            "local_y_m": item["local_position"][1],
            "local_z_m": item["local_position"][2],
            "sigma_min": item["sigma_min"],
            "condition_number": item["condition_number"],
            "difficulty_score": item["difficulty_score"],
            "position_error_mm": item["position_error_mm"],
            "orientation_error_deg": item["orientation_error_deg"],
            "minimum_margin_mm": item["minimum_margin_mm"],
        }
        row.update({f"q{i + 1}": value for i, value in enumerate(item["q12"])})
        rows.append(row)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    args = parse_args()
    if args.count < 1 or args.seconds_per_point <= 0:
        raise ValueError("--count和--seconds-per-point必须大于0")
    results = read_results(args.input)
    if not results:
        raise ValueError("输入CSV没有数据")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    reference = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    channel = replace(channel, safety_distance_m=0.0)
    workspace = replace(workspace, semi_axes_m=np.full(3, 0.011))
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    restore_original_control_site(model, data, tip_id)

    def points():
        return interactive_detection_points(
            model, data, bottom_id, top_id, origin_ratio,
            channel.frame.origin_world_m,
            channel.frame.rotation_world_from_channel[:, 2],
        )

    controller = LegacyStyleController(
        model, data, reference, tip_id, points, channel, workspace,
        enforce_safety=True, proactive_safety=False,
    )
    targets, rotations, configurations = generate_reachable_walk(
        np.random.default_rng(args.seed), controller, model, data, tip_id,
        reference, len(results),
    )

    metrics = []
    for row, target, rotation, q12 in zip(
        results, targets, rotations, configurations
    ):
        set_independent_q(model, data, q12)
        sigma_min, condition = scaled_jacobian_metrics(model, data, tip_id)
        metrics.append({
            "sample_index": int(row["sample_index"]),
            "success": bool(int(row["success"])),
            "local_position": channel.frame.world_to_channel(target),
            "target_world": target,
            "rotation": rotation,
            "q12": q12,
            "sigma_min": sigma_min,
            "condition_number": condition,
            "position_error_mm": float(row["position_error_mm"]),
            "orientation_error_deg": float(row["orientation_error_deg"]),
            "minimum_margin_mm": float(row["minimum_margin_mm"]),
        })

    singular_rank = percentile_rank(
        [item["sigma_min"] for item in metrics], high_is_difficult=False
    )
    error_rank = percentile_rank([
        item["position_error_mm"] + 0.5 * item["orientation_error_deg"]
        for item in metrics
    ], high_is_difficult=True)
    margin_rank = percentile_rank(
        [item["minimum_margin_mm"] for item in metrics],
        high_is_difficult=False,
    )
    for index, item in enumerate(metrics):
        failure_bonus = 1.0 if not item["success"] else 0.0
        item["difficulty_score"] = (
            0.55 * singular_rank[index]
            + 0.20 * error_rank[index]
            + 0.15 * margin_rank[index]
            + 0.10 * failure_bonus
        )

    selected_indices = select_spatially_diverse(metrics, args.count)
    selected = [metrics[index] for index in selected_indices]
    save_selection(args.output, selected)
    print(f"已筛选{len(selected)}点并保存: {args.output}")
    for rank, item in enumerate(selected, 1):
        state = "成功" if item["success"] else "失败"
        print(
            f"{rank:02d}. 点{item['sample_index']:4d} {state} | "
            f"sigma_min={item['sigma_min']:.3e} | "
            f"cond={item['condition_number']:.1f} | "
            f"margin={item['minimum_margin_mm']:.3f} mm"
        )
    if args.validate_only:
        return

    state = {"paused": False, "manual_index": 0}

    def key_callback(keycode):
        if keycode == 32:
            state["paused"] = not state["paused"]
        elif keycode in (78, 262):  # N或右方向键
            state["manual_index"] = (state["manual_index"] + 1) % len(selected)
            state["paused"] = True
        elif keycode in (80, 263):  # P或左方向键
            state["manual_index"] = (state["manual_index"] - 1) % len(selected)
            state["paused"] = True

    with viewer.launch_passive(model, data, key_callback=key_callback) as handle:
        handle.cam.lookat[:] = workspace.center_world_m
        handle.cam.distance = 0.18
        handle.cam.azimuth = 135
        handle.cam.elevation = -18
        start = time.monotonic()
        last_index = -1
        while handle.is_running():
            if state["paused"]:
                index = state["manual_index"]
            else:
                index = int(
                    (time.monotonic() - start) / args.seconds_per_point
                ) % len(selected)
                state["manual_index"] = index
            item = selected[index]
            set_independent_q(model, data, item["q12"])
            if index != last_index:
                print(
                    f"[{index + 1}/{len(selected)}] 原轨迹点"
                    f"{item['sample_index']} | "
                    f"{'成功' if item['success'] else '失败'} | "
                    f"sigma_min={item['sigma_min']:.3e} | "
                    f"cond={item['condition_number']:.1f}"
                )
                last_index = index

            handle.user_scn.ngeom = 0
            draw_c4(handle.user_scn, channel, workspace)
            draw_detection_points(
                handle.user_scn, points()[:-1], channel, workspace
            )
            for candidate in selected:
                add_geom(
                    handle.user_scn, mujoco.mjtGeom.mjGEOM_SPHERE,
                    [0.00045, 0.0, 0.0], candidate["target_world"],
                    np.eye(3), [0.7, 0.2, 1.0, 0.55],
                )
            add_geom(
                handle.user_scn, mujoco.mjtGeom.mjGEOM_SPHERE,
                [0.0014, 0.0, 0.0], item["target_world"], np.eye(3),
                [1.0, 0.85, 0.0, 1.0],
            )
            handle.sync()
            time.sleep(0.016)


if __name__ == "__main__":
    main()
