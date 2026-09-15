#!/usr/bin/env python3
"""在MuJoCo中回放固定6自由度的路径与局部姿态网格。"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys
import time

import mujoco
from mujoco import viewer
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

from nasal_channel import (
    INDEPENDENT_DOF_NAMES,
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

PATH_INPUT = ROOT / "data" / "raw" / "dof_selection_path.csv"
SUBSET_INPUT = ROOT / "data" / "raw" / "dexterous_subset.csv"


def parse_args():
    parser = argparse.ArgumentParser(description="固定6自由度路径灵巧度回放")
    parser.add_argument("--angle-deg", type=float, default=5.0)
    parser.add_argument("--grid", type=int, default=3)
    parser.add_argument("--seconds-per-pose", type=float, default=0.8)
    parser.add_argument("--validate-only", action="store_true")
    return parser.parse_args()


def read_rows(path):
    with path.open("r", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def mask_from_text(text):
    return np.array([value == "1" for value in text.zfill(12)])


def selected_dexterous_mask():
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


def draw_target_frame(scene, position, rotation):
    colors = (
        [1.0, 0.15, 0.15, 1.0],
        [0.15, 1.0, 0.15, 1.0],
        [0.15, 0.35, 1.0, 1.0],
    )
    for axis, color in enumerate(colors):
        marker = position + 0.004 * rotation[:, axis]
        add_geom(
            scene, mujoco.mjtGeom.mjGEOM_SPHERE,
            [0.00065, 0.0, 0.0], marker, np.eye(3), color,
        )


def main():
    args = parse_args()
    if args.grid < 3 or args.grid % 2 == 0:
        raise ValueError("--grid必须是大于等于3的奇数")
    if args.seconds_per_pose <= 0.0:
        raise ValueError("--seconds-per-pose必须大于0")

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
    fixed_mask = selected_dexterous_mask()
    active_names = [
        name for name, enabled
        in zip(INDEPENDENT_DOF_NAMES, fixed_mask) if enabled
    ]
    print(f"固定激活({len(active_names)}): {', '.join(active_names)}")

    def points():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    angles = np.linspace(-args.angle_deg, args.angle_deg, args.grid)
    # 从中心开始，再访问其余方向，回放起点更直观。
    angle_pairs = [(0.0, 0.0)] + [
        (pitch, yaw)
        for pitch in angles
        for yaw in angles
        if pitch != 0.0 or yaw != 0.0
    ]
    poses = []
    path_targets = []
    for path_index, row in enumerate(read_rows(PATH_INPUT), 1):
        target = np.array([
            float(row["target_position_x"]),
            float(row["target_position_y"]),
            float(row["target_position_z"]),
        ])
        path_targets.append(target)
        seed = np.array([
            float(row[f"q{index}"]) for index in range(1, 13)
        ])
        for pitch_deg, yaw_deg in angle_pairs:
            vector = (
                np.deg2rad(pitch_deg) * channel_rotation[:, 0]
                + np.deg2rad(yaw_deg) * channel_rotation[:, 1]
            )
            desired_rotation = (
                Rotation.from_rotvec(vector).as_matrix()
                @ nominal_rotation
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
                active_mask=fixed_mask,
                locked_q12=initial_reference,
                max_iterations=180,
            )
            if not result.success:
                raise RuntimeError(
                    f"路径点{path_index}、pitch={pitch_deg:g}°、"
                    f"yaw={yaw_deg:g}°求解失败；位置误差="
                    f"{result.position_error_m*1000:.3f} mm，姿态误差="
                    f"{np.rad2deg(result.orientation_error_rad):.3f}°"
                )
            poses.append({
                "q12": result.q12.copy(),
                "target": target.copy(),
                "rotation": desired_rotation,
                "path_index": path_index,
                "pitch_deg": pitch_deg,
                "yaw_deg": yaw_deg,
            })
            seed = result.q12.copy()
        print(f"已求解路径点 {path_index}/5 的 {len(angle_pairs)} 个姿态")

    print(f"全部{len(poses)}个位姿可达。")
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
        print("黄色球为目标，RGB小球表示目标姿态轴；空格暂停或继续。")
        start = time.monotonic()
        frozen_index = 0
        last_reported = -1
        while handle.is_running():
            if state["paused"]:
                index = frozen_index
            else:
                index = int(
                    (time.monotonic() - start) / args.seconds_per_pose
                ) % len(poses)
                frozen_index = index
            pose = poses[index]
            set_independent_q(model, data, pose["q12"])
            if index != last_reported:
                print(
                    f"路径点 {pose['path_index']}/5 | "
                    f"pitch={pose['pitch_deg']:+g}° | "
                    f"yaw={pose['yaw_deg']:+g}°"
                )
                last_reported = index

            handle.user_scn.ngeom = 0
            draw_c4(handle.user_scn, channel, workspace)
            draw_detection_points(
                handle.user_scn, points(), channel, workspace
            )
            for path_target in path_targets:
                add_geom(
                    handle.user_scn, mujoco.mjtGeom.mjGEOM_SPHERE,
                    [0.00045, 0.0, 0.0], path_target, np.eye(3),
                    [1.0, 0.25, 1.0, 0.55],
                )
            add_geom(
                handle.user_scn, mujoco.mjtGeom.mjGEOM_SPHERE,
                [0.0012, 0.0, 0.0], pose["target"], np.eye(3),
                [1.0, 0.85, 0.0, 1.0],
            )
            draw_target_frame(
                handle.user_scn, pose["target"], pose["rotation"]
            )
            handle.sync()
            time.sleep(0.016)


if __name__ == "__main__":
    main()
