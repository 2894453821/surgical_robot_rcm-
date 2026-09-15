#!/usr/bin/env python3
"""相同末端目标下四种自由度配置的RCM冗余协调实验。"""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from pathlib import Path
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "scripts")]

from nasal_channel import (  # noqa: E402
    INDEPENDENT_DOF_NAMES,
    MUJOCO_JOINT_NAMES,
    expansion_matrix,
    independent_bounds,
    reduce_14_to_12,
    set_independent_q,
)
from interactive_mocap_constrained_ik import (  # noqa: E402
    interactive_detection_points,
    restore_original_control_site,
)
from interactive_paper_rcm_qp import open_cone_sphere_margins  # noqa: E402
from visualize_mujoco import (  # noqa: E402
    INITIAL_Q,
    MODEL_PATH,
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)

DEFAULT_OUTPUT = (
    ROOT / "scripts" / "experiment_outputs"
    / "redundancy_lever_experiment" / "redundancy_lever_steps.csv"
)
GROUPS = {
    "UR only": ("uR1", "uR2", "uR3", "uR4", "uR5", "uR6"),
    "UR + line": (
        "uR1", "uR2", "uR3", "uR4", "uR5", "uR6", "line",
    ),
    "UR + flexible": (
        "uR1", "uR2", "uR3", "uR4", "uR5", "uR6",
        "xz", "sg1_sg3", "sg2_sg4", "sg5", "sg6",
    ),
    "All joints": INDEPENDENT_DOF_NAMES,
}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=64)
    parser.add_argument("--steps", type=int, default=120)
    parser.add_argument("--hold-steps", type=int, default=30)
    parser.add_argument("--displacement-mm", type=float, default=6.0)
    parser.add_argument("--sphere-radius-mm", type=float, default=20.0)
    parser.add_argument("--seed", type=int, default=20260706)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    return parser.parse_args()


def fibonacci_directions(count, rng):
    index = np.arange(count)
    z = 1.0 - 2.0 * (index + 0.5) / count
    angle = np.pi * (3.0 - np.sqrt(5.0)) * index
    directions = np.column_stack((
        np.sqrt(1.0 - z * z) * np.cos(angle),
        np.sqrt(1.0 - z * z) * np.sin(angle),
        z,
    ))
    return directions[rng.permutation(count)]


class StrictRCMController:
    def __init__(self, active_mask, sphere_radius_mm):
        self.model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        self.data = mujoco.MjData(self.model)
        set_initial_pose(self.model, self.data)
        (
            _, self.channel, workspace, self.bottom_id, self.top_id,
            self.origin_ratio,
        ) = fixed_geometry_from_initial_pose(self.model, self.data)
        self.workspace = replace(
            workspace,
            semi_axes_m=np.full(3, sphere_radius_mm / 1000.0),
        )
        self.tip_id = object_id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "ee_site"
        )
        restore_original_control_site(self.model, self.data, self.tip_id)
        self.rcm_point = self.channel.frame.origin_world_m.copy()
        self.active_mask = np.asarray(active_mask, dtype=bool)
        self.active = np.flatnonzero(self.active_mask)
        self.bounds = np.asarray(independent_bounds(self.model))
        self.q0 = reduce_14_to_12(INITIAL_Q)
        self.ranges = self.bounds[:, 1] - self.bounds[:, 0]
        self.step_limits = np.array([
            .025, .025, .025, .025, .025, .025,
            .0008, .025, .025, .025, .025, .025,
        ])
        velocity14 = np.zeros((self.model.nv, 14))
        for column, name in enumerate(MUJOCO_JOINT_NAMES):
            joint_id = object_id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, name
            )
            velocity14[
                self.model.jnt_dofadr[joint_id], column
            ] = 1.0
        self.velocity_map = velocity14 @ expansion_matrix()
        self.jp = np.zeros((3, self.model.nv))
        self.jr = np.zeros((3, self.model.nv))
        self.j6 = np.zeros((3, self.model.nv))
        self.j7 = np.zeros((3, self.model.nv))
        self.reset()

    def reset(self):
        self.q = self.q0.copy()
        set_independent_q(self.model, self.data, self.q)
        p6 = self.data.site_xpos[self.bottom_id].copy()
        p7 = self.data.site_xpos[self.top_id].copy()
        segment = p7 - p6
        self.mu = float(np.dot(
            self.rcm_point - p6, segment
        ) / np.dot(segment, segment))
        return self.data.site_xpos[self.tip_id].copy()

    def points(self):
        return interactive_detection_points(
            self.model, self.data, self.bottom_id, self.top_id,
            self.origin_ratio, self.channel.frame.origin_world_m,
            self.channel.frame.rotation_world_from_channel[:, 2],
        )

    def rcm_system(self):
        p6 = self.data.site_xpos[self.bottom_id].copy()
        p7 = self.data.site_xpos[self.top_id].copy()
        mujoco.mj_jacSite(
            self.model, self.data, self.j6, self.jr, self.bottom_id
        )
        mujoco.mj_jacSite(
            self.model, self.data, self.j7, self.jr, self.top_id
        )
        j6 = (self.j6 @ self.velocity_map)[:, self.active]
        j7 = (self.j7 @ self.velocity_map)[:, self.active]
        matrix = np.column_stack((
            j6 + self.mu * (j7 - j6), p7 - p6
        ))
        error = p6 + self.mu * (p7 - p6) - self.rcm_point
        return matrix, error

    def project(self, q, mu):
        self.q, self.mu = q.copy(), float(mu)
        for _ in range(10):
            set_independent_q(self.model, self.data, self.q)
            matrix, error = self.rcm_system()
            if np.linalg.norm(error) < 2e-8:
                break
            correction = np.linalg.lstsq(
                matrix, -error, rcond=1e-8
            )[0]
            self.q[self.active] += correction[:-1]
            self.mu += correction[-1]
            self.q = np.clip(
                self.q, self.bounds[:, 0], self.bounds[:, 1]
            )
            self.mu = float(np.clip(self.mu, 0.0, 1.0))
        set_independent_q(self.model, self.data, self.q)

    def step(self, target):
        set_independent_q(self.model, self.data, self.q)
        before = self.data.site_xpos[self.tip_id].copy()
        error = target - before
        desired = 0.35 * error
        norm = np.linalg.norm(desired)
        if norm > 0.0007:
            desired *= 0.0007 / norm
        matrix, _ = self.rcm_system()
        _, _, vh = np.linalg.svd(matrix, full_matrices=True)
        nullspace = vh[3:].T
        nq = nullspace[:-1]
        mujoco.mj_jacSite(
            self.model, self.data, self.jp, self.jr, self.tip_id
        )
        j_tip = (self.jp @ self.velocity_map)[:, self.active]
        effective = j_tip @ nq
        latent = effective.T @ np.linalg.solve(
            effective @ effective.T + 2e-6 * np.eye(3), desired
        )
        augmented_step = nullspace @ latent
        dq = np.zeros(12)
        dq[self.active] = augmented_step[:-1]
        ratio = np.max(
            np.abs(dq) / np.maximum(self.step_limits, 1e-12)
        )
        if ratio > 1.0:
            dq /= ratio
            augmented_step[-1] /= ratio
        old_q, old_mu = self.q.copy(), self.mu
        accepted = False
        for scale in (1.0, .7, .4, .2, .1, .05):
            candidate = np.clip(
                old_q + scale * dq,
                self.bounds[:, 0], self.bounds[:, 1],
            )
            self.project(
                candidate, old_mu + scale * augmented_step[-1]
            )
            margin = float(np.min(open_cone_sphere_margins(
                self.points(), self.channel, self.workspace
            )))
            _, projected_rcm_error = self.rcm_system()
            if (
                margin >= -1e-4
                and np.linalg.norm(projected_rcm_error) <= 2e-7
            ):
                accepted = True
                break
        if not accepted:
            self.q, self.mu = old_q, old_mu
            set_independent_q(self.model, self.data, self.q)
            margin = float(np.min(open_cone_sphere_margins(
                self.points(), self.channel, self.workspace
            )))
        after = self.data.site_xpos[self.tip_id].copy()
        actual_dq = self.q - old_q
        contribution = self.jp @ self.velocity_map
        ur_mm = np.linalg.norm(contribution[:, :6] @ actual_dq[:6]) * 1e3
        line_mm = np.linalg.norm(
            contribution[:, 6:7] @ actual_dq[6:7]
        ) * 1e3
        flex_mm = np.linalg.norm(
            contribution[:, 7:] @ actual_dq[7:]
        ) * 1e3
        _, rcm_error = self.rcm_system()
        return {
            "position_error_mm": np.linalg.norm(target - after) * 1e3,
            "rcm_error_um": np.linalg.norm(rcm_error) * 1e6,
            "minimum_margin_mm": margin * 1e3,
            "tip_step_mm": np.linalg.norm(after - before) * 1e3,
            "ur_contribution_mm": ur_mm,
            "line_contribution_mm": line_mm,
            "flex_contribution_mm": flex_mm,
            "ur_motion_rad": np.linalg.norm(actual_dq[:6]),
            "line_motion_mm": abs(actual_dq[6]) * 1e3,
            "flex_motion_rad": np.linalg.norm(actual_dq[7:]),
            "normalized_joint_motion": np.linalg.norm(
                actual_dq / self.ranges
            ),
            "accepted": int(accepted),
        }


def main():
    args = parse_args()
    if args.steps <= args.hold_steps or args.trials < 4:
        raise ValueError("步数必须大于保持步数，试验数至少为4")
    rng = np.random.default_rng(args.seed)
    directions_local = fibonacci_directions(args.trials, rng)
    masks = {
        label: np.asarray([
            name in names for name in INDEPENDENT_DOF_NAMES
        ])
        for label, names in GROUPS.items()
    }
    controllers = {
        label: StrictRCMController(mask, args.sphere_radius_mm)
        for label, mask in masks.items()
    }
    rows = []
    ramp_steps = args.steps - args.hold_steps
    for trial, direction_local in enumerate(directions_local):
        for label, controller in controllers.items():
            initial = controller.reset()
            direction_world = (
                controller.channel.frame.rotation_world_from_channel
                @ direction_local
            )
            endpoint = initial + args.displacement_mm / 1000 * direction_world
            for step in range(args.steps):
                phase = min((step + 1) / ramp_steps, 1.0)
                smooth = phase * phase * (3.0 - 2.0 * phase)
                target = initial + smooth * (endpoint - initial)
                result = controller.step(target)
                rows.append({
                    "configuration": label,
                    "trial": trial,
                    "step": step,
                    "target_progress": smooth,
                    "direction_x": direction_local[0],
                    "direction_y": direction_local[1],
                    "direction_z": direction_local[2],
                    **result,
                })
        if (trial + 1) % 8 == 0:
            print(f"[{trial + 1}/{args.trials}] 目标方向完成")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"保存{len(rows):,}个控制步: {args.output}")


if __name__ == "__main__":
    main()
