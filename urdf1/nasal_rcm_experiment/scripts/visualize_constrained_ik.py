#!/usr/bin/env python3
"""预计算并可视化椭球工作区内的全12自由度约束IK轨迹。"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

import mujoco
from mujoco import viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

from nasal_channel import (
    reduce_14_to_12,
    set_independent_q,
    solve_constrained_ik,
)
from visualize_mujoco import (
    INITIAL_Q,
    MODEL_PATH,
    add_geom,
    detection_points,
    draw_c4,
    draw_detection_points,
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)


def parse_args():
    parser = argparse.ArgumentParser(description="约束IK轨迹可视化")
    parser.add_argument("--points", type=int, default=24, help="闭合轨迹采样点数")
    parser.add_argument(
        "--seconds-per-lap", type=float, default=8.0, help="播放一圈所需秒数"
    )
    parser.add_argument(
        "--validate-only", action="store_true", help="只求解轨迹，不启动窗口"
    )
    return parser.parse_args()


def build_targets(workspace, channel, count):
    """在椭球中心横截面生成3×2 mm目标椭圆。"""
    if count < 8:
        raise ValueError("--points必须至少为8")
    angles = np.linspace(0.0, 2.0 * np.pi, count, endpoint=False)
    local = np.column_stack((
        workspace.center_local_m[0] + 0.003 * np.cos(angles),
        workspace.center_local_m[1] + 0.002 * np.sin(angles),
        np.full(count, workspace.center_local_m[2]),
    ))
    return channel.frame.channel_to_world(local)


def solve_trajectory(
    model,
    data,
    q12_initial,
    targets,
    target_rotation,
    tip_id,
    points_fn,
    channel,
    workspace,
):
    solutions = []
    results = []
    q_seed = q12_initial.copy()
    for index, target in enumerate(targets):
        result = solve_constrained_ik(
            model=model,
            data=data,
            q12_initial=q_seed,
            target_position_world=target,
            target_rotation_world=target_rotation,
            tip_site_id=tip_id,
            detection_points_fn=points_fn,
            channel=channel,
            workspace=workspace,
            max_iterations=300,
        )
        if not result.success:
            raise RuntimeError(
                f"轨迹点{index+1}/{len(targets)}求解失败: {result.message}; "
                f"位置误差={result.position_error_m*1000:.3f} mm, "
                f"姿态误差={np.rad2deg(result.orientation_error_rad):.3f} deg"
            )
        solutions.append(result.q12.copy())
        results.append(result)
        q_seed = result.q12
        print(
            f"\r求解轨迹 {index+1:02d}/{len(targets)} | "
            f"位置误差 {result.position_error_m*1000:.3f} mm | "
            f"余量 {result.minimum_margin_m*1000:.3f} mm",
            end="",
            flush=True,
        )
    print()
    return np.asarray(solutions), results


def main():
    args = parse_args()
    if args.seconds_per_lap <= 0.0:
        raise ValueError("--seconds-per-lap必须大于0")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    q12_initial = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    target_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()
    targets = build_targets(workspace, channel, args.points)

    def points_fn():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    solutions, results = solve_trajectory(
        model, data, q12_initial, targets, target_rotation, tip_id,
        points_fn, channel, workspace,
    )
    maximum_position_error = max(item.position_error_m for item in results)
    maximum_orientation_error = max(item.orientation_error_rad for item in results)
    minimum_margin = min(item.minimum_margin_m for item in results)
    print(
        f"全部{len(results)}点可达 | 最大位置误差 "
        f"{maximum_position_error*1000:.4f} mm | 最大姿态误差 "
        f"{np.rad2deg(maximum_orientation_error):.4f} deg | 最小约束余量 "
        f"{minimum_margin*1000:.4f} mm"
    )
    if args.validate_only:
        return

    state = {"paused": False}

    def key_callback(keycode):
        if keycode == 32:
            state["paused"] = not state["paused"]
            print("暂停" if state["paused"] else "继续")

    with viewer.launch_passive(
        model, data, key_callback=key_callback
    ) as handle:
        handle.cam.lookat[:] = workspace.center_world_m
        handle.cam.distance = 0.60
        handle.cam.azimuth = 135
        handle.cam.elevation = -18
        print("开始播放约束IK轨迹，空格暂停或继续。")
        start_time = time.monotonic()
        paused_phase = 0.0
        while handle.is_running():
            if state["paused"]:
                phase = paused_phase
            else:
                phase = (
                    (time.monotonic() - start_time) / args.seconds_per_lap
                ) % 1.0
                paused_phase = phase

            continuous_index = phase * len(solutions)
            index0 = int(np.floor(continuous_index)) % len(solutions)
            index1 = (index0 + 1) % len(solutions)
            blend = continuous_index - np.floor(continuous_index)
            q12 = (1.0 - blend) * solutions[index0] + blend * solutions[index1]
            target = (1.0 - blend) * targets[index0] + blend * targets[index1]
            set_independent_q(model, data, q12)

            handle.user_scn.ngeom = 0
            draw_c4(handle.user_scn, channel, workspace)
            current_points = points_fn()
            draw_detection_points(
                handle.user_scn, current_points, channel, workspace
            )
            add_geom(
                handle.user_scn, mujoco.mjtGeom.mjGEOM_SPHERE,
                [0.001, 0.0, 0.0], target, np.eye(3),
                [1.0, 0.85, 0.0, 1.0],
            )
            for path_point in targets:
                add_geom(
                    handle.user_scn, mujoco.mjtGeom.mjGEOM_SPHERE,
                    [0.00035, 0.0, 0.0], path_point, np.eye(3),
                    [1.0, 0.3, 1.0, 0.45],
                )
            handle.sync()
            time.sleep(0.016)


if __name__ == "__main__":
    main()
