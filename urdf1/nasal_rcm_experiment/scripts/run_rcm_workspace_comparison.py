#!/usr/bin/env python3
"""RCM约束下刚性末端与全自由度结构的工作空间蒙特卡洛对比。"""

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

from nasal_channel import (  # noqa: E402
    INDEPENDENT_DOF_NAMES,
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
    / "rcm_workspace_comparison_boundary"
    / "rcm_workspace_comparison_boundary.npz"
)
LOCKED_DOF_NAMES = ("line", "sg1_sg3", "sg2_sg4")


def parse_args():
    parser = argparse.ArgumentParser(
        description="RCM模式下两种关节配置的受限工作空间实验"
    )
    parser.add_argument("--rigid-samples", type=int, default=10000)
    parser.add_argument("--full-samples", type=int, default=10000)
    parser.add_argument("--seed", type=int, default=20260705)
    parser.add_argument("--sphere-radius-mm", type=float, default=20.0)
    parser.add_argument("--burn-in", type=int, default=2000)
    parser.add_argument(
        "--thinning", type=int, default=5,
        help="每隔多少个接受状态保存一个点，降低随机游走自相关",
    )
    parser.add_argument(
        "--sampling-mode", choices=("uniform", "boundary"),
        default="boundary",
        help="uniform为均匀保存；boundary优先保存末端靠近联合区域边界的状态",
    )
    parser.add_argument(
        "--boundary-scale-mm", type=float, default=3.0,
        help="边界富集概率的衰减长度",
    )
    parser.add_argument(
        "--boundary-save-floor", type=float, default=0.15,
        help="内部合法状态的最低保存概率",
    )
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    return parser.parse_args()


class RCMSampler:
    def __init__(
        self, model, data, active_mask, seed, sphere_radius_mm,
        sampling_mode="uniform", boundary_scale_mm=3.0,
        boundary_save_floor=0.15,
    ):
        self.model = model
        self.data = data
        self.active_mask = np.asarray(active_mask, dtype=bool)
        self.active = np.flatnonzero(self.active_mask)
        self.rng = np.random.default_rng(seed)
        self.sampling_mode = sampling_mode
        self.boundary_scale_m = boundary_scale_mm / 1000.0
        self.boundary_save_floor = boundary_save_floor
        self.velocity_map = expansion_matrix()
        self.bounds = np.asarray(independent_bounds(model), dtype=float)
        self.reference = reduce_14_to_12(INITIAL_Q)

        set_initial_pose(model, data)
        (
            _, self.channel, workspace, self.bottom_id, self.top_id,
            self.origin_ratio,
        ) = fixed_geometry_from_initial_pose(model, data)
        self.workspace = type(workspace)(
            center_local_m=workspace.center_local_m,
            semi_axes_m=np.full(3, sphere_radius_mm / 1000.0),
            frame=workspace.frame,
        )
        self.tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
        restore_original_control_site(model, data, self.tip_id)
        self.rcm_point = self.channel.frame.origin_world_m.copy()

        p6 = data.site_xpos[self.bottom_id].copy()
        p7 = data.site_xpos[self.top_id].copy()
        segment = p7 - p6
        self.mu = float(np.clip(
            np.dot(self.rcm_point - p6, segment)
            / np.dot(segment, segment), 0.0, 1.0
        ))
        self.q = self.reference.copy()
        self.jac_tip_pos = np.zeros((3, model.nv))
        self.jac_tip_rot = np.zeros((3, model.nv))
        self.jac_p6 = np.zeros((3, model.nv))
        self.jac_p7 = np.zeros((3, model.nv))
        self.jac_dummy = np.zeros((3, model.nv))
        self.step_scales = np.array([
            0.025, 0.025, 0.025, 0.025, 0.025, 0.025,
            0.0015, 0.025, 0.035, 0.035, 0.035, 0.035, 0.012,
        ])

    def points(self):
        return interactive_detection_points(
            self.model, self.data, self.bottom_id, self.top_id,
            self.origin_ratio, self.channel.frame.origin_world_m,
            self.channel.frame.rotation_world_from_channel[:, 2],
        )

    def rcm_matrix_error(self, q=None, mu=None):
        if q is not None:
            set_independent_q(self.model, self.data, q)
        if mu is None:
            mu = self.mu
        p6 = self.data.site_xpos[self.bottom_id].copy()
        p7 = self.data.site_xpos[self.top_id].copy()
        segment = p7 - p6
        mujoco.mj_jacSite(
            self.model, self.data, self.jac_p6, self.jac_dummy,
            self.bottom_id,
        )
        mujoco.mj_jacSite(
            self.model, self.data, self.jac_p7, self.jac_dummy,
            self.top_id,
        )
        j6 = (self.jac_p6 @ self.velocity_map)[:, self.active]
        j7 = (self.jac_p7 @ self.velocity_map)[:, self.active]
        matrix = np.column_stack((j6 + mu * (j7 - j6), segment))
        error = p6 + mu * segment - self.rcm_point
        return matrix, error

    def project(self, q, mu):
        q = q.copy()
        mu = float(mu)
        for _ in range(8):
            matrix, error = self.rcm_matrix_error(q, mu)
            if np.linalg.norm(error) < 2e-7:
                break
            correction = np.linalg.lstsq(matrix, -error, rcond=1e-8)[0]
            q[self.active] += correction[:-1]
            mu += correction[-1]
            q = np.clip(q, self.bounds[:, 0], self.bounds[:, 1])
            mu = float(np.clip(mu, 0.0, 1.0))
        _, error = self.rcm_matrix_error(q, mu)
        return q, mu, float(np.linalg.norm(error))

    def propose(self):
        matrix, _ = self.rcm_matrix_error(self.q, self.mu)
        _, _, vh = np.linalg.svd(matrix, full_matrices=True)
        nullspace = vh[3:].T
        if nullspace.shape[1] == 0:
            raise RuntimeError("当前活动自由度没有RCM零空间")
        random_step = self.rng.normal(size=nullspace.shape[1])
        random_step /= max(np.linalg.norm(random_step), 1e-12)
        tangent = nullspace @ random_step
        scale = self.step_scales[np.r_[self.active, 12]]
        delta = tangent * scale
        q = self.q.copy()
        q[self.active] += delta[:-1]
        mu = self.mu + delta[-1]
        if (
            np.any(q < self.bounds[:, 0])
            or np.any(q > self.bounds[:, 1])
            or not 0.0 <= mu <= 1.0
        ):
            return None
        q, mu, rcm_error = self.project(q, mu)
        if rcm_error > 2e-5:
            return None
        margins = open_cone_sphere_margins(
            self.points(), self.channel, self.workspace
        )
        minimum_margin = float(np.min(margins))
        if minimum_margin < -1e-4:
            return None
        tip_margin = float(np.min(open_cone_sphere_margins(
            self.data.site_xpos[self.tip_id], self.channel, self.workspace
        )))
        return q, mu, rcm_error, minimum_margin, tip_margin

    def selection_probability(self, tip_margin):
        if self.sampling_mode == "uniform":
            return 1.0
        distance = max(float(tip_margin), 0.0)
        probability = self.boundary_save_floor + (
            1.0 - self.boundary_save_floor
        ) * np.exp(-distance / self.boundary_scale_m)
        return float(np.clip(
            probability, self.boundary_save_floor, 1.0
        ))

    def metrics(self):
        mujoco.mj_jacSite(
            self.model, self.data, self.jac_tip_pos, self.jac_tip_rot,
            self.tip_id,
        )
        tip_jac = np.vstack((
            self.jac_tip_pos @ self.velocity_map,
            self.jac_tip_rot @ self.velocity_map,
        ))[:, self.active]
        rcm_matrix, _ = self.rcm_matrix_error()
        _, _, vh = np.linalg.svd(rcm_matrix, full_matrices=True)
        nullspace_augmented = vh[3:].T
        q_nullspace = nullspace_augmented[:-1]
        constrained_jac = tip_jac @ q_nullspace

        # 位置行以20 mm归一化，姿态行保持rad，避免量纲支配SVD。
        normalized = constrained_jac.copy()
        normalized[:3] /= 0.020
        singular = np.linalg.svd(normalized, compute_uv=False)
        sigma_max = float(singular[0]) if len(singular) else 0.0
        sigma_min = float(singular[-1]) if len(singular) >= 6 else 0.0
        condition_index = (
            sigma_min / sigma_max if sigma_max > 1e-12 else 0.0
        )
        manipulability = float(np.prod(singular[:min(6, len(singular))]))
        local = self.channel.frame.world_to_channel(
            self.data.site_xpos[self.tip_id]
        )
        return local, sigma_min, condition_index, manipulability

    def sample(self, count, burn_in, thinning):
        records = {
            "q": [], "mu": [], "position_local_m": [],
            "rcm_error_m": [], "minimum_margin_m": [],
            "tip_boundary_margin_m": [],
            "selection_probability": [], "importance_weight": [],
            "sigma_min": [], "condition_index": [], "manipulability": [],
        }
        accepted = 0
        attempts = 0
        maximum_attempts = int(
            (count * thinning + burn_in) * 500
            / max(self.boundary_save_floor, 0.01)
        )
        while len(records["mu"]) < count:
            attempts += 1
            if attempts > maximum_attempts:
                raise RuntimeError(
                    f"采样接受率过低: {accepted}/{attempts}"
                )
            proposal = self.propose()
            if proposal is None:
                continue
            self.q, self.mu, rcm_error, margin, tip_margin = proposal
            set_independent_q(self.model, self.data, self.q)
            accepted += 1
            if accepted <= burn_in:
                continue
            if (accepted - burn_in) % thinning != 0:
                continue
            selection_probability = self.selection_probability(tip_margin)
            if self.rng.random() > selection_probability:
                continue
            local, sigma_min, condition, manipulability = self.metrics()
            records["q"].append(self.q.copy())
            records["mu"].append(self.mu)
            records["position_local_m"].append(local)
            records["rcm_error_m"].append(rcm_error)
            records["minimum_margin_m"].append(margin)
            records["tip_boundary_margin_m"].append(tip_margin)
            records["selection_probability"].append(selection_probability)
            records["importance_weight"].append(
                1.0 / selection_probability
            )
            records["sigma_min"].append(sigma_min)
            records["condition_index"].append(condition)
            records["manipulability"].append(manipulability)
            saved = len(records["mu"])
            if saved % 1000 == 0 or saved == count:
                print(
                    f"[{saved}/{count}] 接受率={accepted/attempts:.1%}, "
                    f"RCM误差={rcm_error*1e3:.4f} mm"
                )
        return {key: np.asarray(value) for key, value in records.items()}


def write_summary(path, groups, elapsed, sampling_mode):
    rows = []
    for name, values in groups.items():
        position = values["position_local_m"]
        weights = values["importance_weight"]
        rows.append({
            "configuration": name,
            "samples": len(position),
            "locked_dofs": (
                ",".join(LOCKED_DOF_NAMES) if name == "rigid" else ""
            ),
            "x_span_mm": np.ptp(position[:, 0]) * 1000,
            "y_span_mm": np.ptp(position[:, 1]) * 1000,
            "z_span_mm": np.ptp(position[:, 2]) * 1000,
            "median_sigma_min": np.median(values["sigma_min"]),
            "median_condition_index": np.median(
                values["condition_index"]
            ),
            "median_tip_boundary_margin_mm": np.median(
                values["tip_boundary_margin_m"]
            ) * 1000,
            "boundary_fraction_1mm": np.mean(
                values["tip_boundary_margin_m"] <= 0.001
            ),
            "mean_selection_probability": np.mean(
                values["selection_probability"]
            ),
            "importance_effective_sample_size": (
                np.sum(weights) ** 2 / np.sum(weights * weights)
            ),
            "maximum_rcm_error_mm": np.max(
                values["rcm_error_m"]
            ) * 1000,
            "minimum_region_margin_mm": np.min(
                values["minimum_margin_m"]
            ) * 1000,
            "sampling_mode": sampling_mode,
            "elapsed_s": elapsed[name],
        })
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    args = parse_args()
    if args.rigid_samples < 1 or args.full_samples < 1:
        raise ValueError("样本数必须为正数")
    if args.sphere_radius_mm <= 0.0:
        raise ValueError("球形工作区半径必须为正数")
    if args.boundary_scale_mm <= 0.0:
        raise ValueError("边界富集衰减长度必须为正数")
    if not 0.0 < args.boundary_save_floor <= 1.0:
        raise ValueError("内部最低保存概率必须在(0, 1]内")

    rigid_mask = np.ones(12, dtype=bool)
    for name in LOCKED_DOF_NAMES:
        rigid_mask[INDEPENDENT_DOF_NAMES.index(name)] = False
    groups = {}
    elapsed = {}
    for offset, (name, count, mask) in enumerate((
        ("rigid", args.rigid_samples, rigid_mask),
        ("full", args.full_samples, np.ones(12, dtype=bool)),
    )):
        print(f"\n开始{name}配置: {count}点")
        model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        data = mujoco.MjData(model)
        sampler = RCMSampler(
            model, data, mask, args.seed + offset, args.sphere_radius_mm,
            args.sampling_mode, args.boundary_scale_mm,
            args.boundary_save_floor,
        )
        start = time.perf_counter()
        groups[name] = sampler.sample(count, args.burn_in, args.thinning)
        elapsed[name] = time.perf_counter() - start

    # 限制组的每个状态也是全关节组的合法状态。以全关节RCM零空间
    # 重新计算这些状态的灵巧度，再与释放关节后的扩展样本组成严格超集。
    evaluator_model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    evaluator_data = mujoco.MjData(evaluator_model)
    evaluator = RCMSampler(
        evaluator_model, evaluator_data, np.ones(12, dtype=bool),
        args.seed + 2, args.sphere_radius_mm, args.sampling_mode,
        args.boundary_scale_mm, args.boundary_save_floor,
    )
    inherited_sigma = []
    inherited_condition = []
    inherited_manipulability = []
    for index, (q, mu) in enumerate(
        zip(groups["rigid"]["q"], groups["rigid"]["mu"]), 1
    ):
        evaluator.q = q.copy()
        evaluator.mu = float(mu)
        set_independent_q(evaluator.model, evaluator.data, evaluator.q)
        _, sigma, condition, manipulability = evaluator.metrics()
        inherited_sigma.append(sigma)
        inherited_condition.append(condition)
        inherited_manipulability.append(manipulability)
        if index % 2000 == 0:
            print(f"全关节指标重算: {index}/{len(groups['rigid']['q'])}")

    inherited = {
        "sigma_min": np.asarray(inherited_sigma),
        "condition_index": np.asarray(inherited_condition),
        "manipulability": np.asarray(inherited_manipulability),
    }
    all_workspace = {}
    for key in (
        "q", "mu", "position_local_m", "rcm_error_m",
        "minimum_margin_m", "tip_boundary_margin_m",
        "selection_probability", "importance_weight",
    ):
        all_workspace[key] = np.concatenate((
            groups["rigid"][key], groups["full"][key]
        ))
    for key in ("sigma_min", "condition_index", "manipulability"):
        all_workspace[key] = np.concatenate((
            inherited[key], groups["full"][key]
        ))

    args.output.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "dof_names": np.asarray(INDEPENDENT_DOF_NAMES),
        "locked_dof_names": np.asarray(LOCKED_DOF_NAMES),
        "seed": np.asarray(args.seed),
        "sphere_radius_mm": np.asarray(args.sphere_radius_mm),
        "sampling_mode": np.asarray(args.sampling_mode),
        "boundary_scale_mm": np.asarray(args.boundary_scale_mm),
        "boundary_save_floor": np.asarray(args.boundary_save_floor),
        "channel_length_m": np.asarray(sampler.channel.length_m),
        "channel_entrance_radius_m": np.asarray(
            sampler.channel.entrance_radius_m
        ),
        "channel_deep_radius_m": np.asarray(
            sampler.channel.deep_radius_m
        ),
        "workspace_center_local_m": np.asarray(
            sampler.workspace.center_local_m
        ),
    }
    for group, values in groups.items():
        for key, value in values.items():
            payload[f"{group}_{key}"] = value
    for key, value in all_workspace.items():
        payload[f"all_workspace_{key}"] = value
    np.savez_compressed(args.output, **payload)
    summary = args.output.with_suffix(".summary.csv")
    summary_groups = dict(groups)
    summary_groups["all_workspace"] = all_workspace
    summary_elapsed = dict(elapsed)
    summary_elapsed["all_workspace"] = sum(elapsed.values())
    write_summary(
        summary, summary_groups, summary_elapsed, args.sampling_mode
    )
    print(f"原始数据: {args.output}")
    print(f"汇总数据: {summary}")


if __name__ == "__main__":
    main()
