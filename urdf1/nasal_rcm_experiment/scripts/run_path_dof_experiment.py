#!/usr/bin/env python3
"""沿椭球横向路径运行自由度自适应选择并保存CSV。"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys
import time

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

DEFAULT_OUTPUT = ROOT / "data" / "raw" / "dof_selection_path.csv"


def parse_args():
    parser = argparse.ArgumentParser(description="路径自由度自适应实验")
    parser.add_argument("--points", type=int, default=5, help="路径点数量")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    return parser.parse_args()


def main():
    args = parse_args()
    if args.points < 3:
        raise ValueError("--points必须至少为3")
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    reference = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    target_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()

    path_s = np.linspace(0.0, 1.0, args.points)
    local_targets = np.tile(workspace.center_local_m, (args.points, 1))
    local_targets[:, 0] += np.linspace(-0.005, 0.005, args.points)
    targets = channel.frame.channel_to_world(local_targets)

    def points():
        return detection_points(
            model, data, bottom_id, top_id, origin_ratio
        )

    rows = []
    previous_mask = np.ones(12, dtype=bool)
    for index, (s, target) in enumerate(zip(path_s, targets)):
        start = time.perf_counter()
        selection = backward_elimination(
            model=model,
            data=data,
            q12_reference=reference,
            target_position_world=target,
            target_rotation_world=target_rotation,
            tip_site_id=tip_id,
            detection_points_fn=points,
            channel=channel,
            workspace=workspace,
            preferred_mask=previous_mask,
        )
        elapsed = time.perf_counter() - start
        mask = selection.active_mask
        row = {
            "channel_level": "C4",
            "path_s": float(s),
            "target_position_x": float(target[0]),
            "target_position_y": float(target[1]),
            "target_position_z": float(target[2]),
            "constraint_strength": channel.constraint_strength,
            "active_mask": "".join(mask.astype(int).astype(str)),
            "active_dof_count": int(np.count_nonzero(mask)),
            "position_error_mm": selection.result.position_error_m * 1000,
            "orientation_error_deg": np.rad2deg(
                selection.result.orientation_error_rad
            ),
            "minimum_constraint_margin_mm":
                selection.result.minimum_margin_m * 1000,
            "reachable": int(selection.result.success),
            "computation_time_s": elapsed,
        }
        for dof_index, value in enumerate(selection.q12, 1):
            row[f"q{dof_index}"] = float(value)
        rows.append(row)
        names = [
            name for name, enabled
            in zip(INDEPENDENT_DOF_NAMES, mask) if enabled
        ]
        print(
            f"[{index+1}/{args.points}] s={s:.2f} "
            f"激活={len(names)} ({', '.join(names)}) "
            f"误差={row['position_error_mm']:.3f} mm "
            f"耗时={elapsed:.2f} s"
        )
        reference = selection.q12.copy()
        previous_mask = mask.copy()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"已保存: {args.output}")


if __name__ == "__main__":
    main()
