#!/usr/bin/env python3
"""经鼻圆台QP：速度屏障、中心轴趋近与6D主从跟踪。"""

from __future__ import annotations

import argparse
from dataclasses import replace
from pathlib import Path
import sys
import threading
import time
import warnings

import mujoco
from mujoco import viewer
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

from nasal_channel import (
    INDEPENDENT_DOF_NAMES,
    MUJOCO_JOINT_NAMES,
    expansion_matrix,
    independent_bounds,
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
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)
from interactive_paper_rcm_qp import PaperRCMQPController

FULL_MASK = np.ones(12, dtype=bool)
TOOL_ONLY_MASK = np.array([
    False, False, False, False, False, False,
    True, True, True, True, True, True,
])
SPHERE_SOFT_ALLOWANCE_M = 0.001


def parse_args():
    parser = argparse.ArgumentParser(description="mocap约束IK交互控制")
    parser.add_argument(
        "--workspace-shape",
        choices=("sphere", "ellipsoid"),
        default="sphere",
    )
    parser.add_argument("--sphere-radius-mm", type=float, default=20.0)
    parser.add_argument("--solve-hz", type=float, default=12.0)
    parser.add_argument(
        "--controller",
        choices=("nasal_qp", "legacy", "differential", "slsqp"),
        default="nasal_qp",
        help="旧版控制结构、新版微分IK或精确非线性优化",
    )
    parser.add_argument(
        "--position-scale", type=float, default=0.15,
        help="mocap平移到机器人目标平移的比例",
    )
    parser.add_argument(
        "--rotation-scale", type=float, default=1.0,
        help="mocap旋转到机器人目标旋转的比例",
    )
    parser.add_argument(
        "--target-smoothing", type=float, default=0.12,
        help="每帧向最新mocap目标靠近的比例",
    )
    parser.add_argument(
        "--joint-smoothing", type=float, default=0.06,
        help="每帧向最新关节解靠近的比例",
    )
    parser.add_argument("--position-only", action="store_true")
    parser.add_argument(
        "--constraint-mode",
        choices=("off", "contact", "safe"),
        default="contact",
        help="关闭约束、允许接触但不穿透、或1 mm提前回拉",
    )
    parser.add_argument("--validate-only", action="store_true")
    return parser.parse_args()


def workspace_for_args(workspace, args):
    if args.workspace_shape == "ellipsoid":
        return workspace
    if args.sphere_radius_mm <= 0.0:
        raise ValueError("--sphere-radius-mm必须大于0")
    radius = args.sphere_radius_mm / 1000.0
    return replace(workspace, semi_axes_m=np.full(3, radius))


def draw_coordinate_frame(
    scene, position, rotation, length, radius, alpha,
):
    colors = (
        [1.0, 0.1, 0.1, alpha],
        [0.1, 1.0, 0.1, alpha],
        [0.1, 0.35, 1.0, alpha],
    )
    for axis in range(3):
        for fraction in np.linspace(0.2, 1.0, 5):
            add_geom(
                scene, mujoco.mjtGeom.mjGEOM_SPHERE,
                [radius, 0.0, 0.0],
                position + fraction * length * rotation[:, axis],
                np.eye(3), colors[axis],
            )


def restore_original_control_site(model, data, tip_id):
    """将IK控制点恢复到sg6_Link原点，真实尖端仍单独参与检测。"""
    model.site_pos[tip_id] = [0.0, 0.0, 0.0]
    model.site_quat[tip_id] = [1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(model, data)


def interactive_detection_points(
    model, data, bottom_id, top_id, origin_ratio,
    fixed_entrance_world=None, fixed_channel_axis_world=None,
):
    sparse_points = detection_points(
        model, data, bottom_id, top_id, origin_ratio
    )
    # 原始前7点覆盖动态入口到sg1，将直杆改为均匀30点。
    shaft_start = sparse_points[0]
    if (
        fixed_entrance_world is not None
        and fixed_channel_axis_world is not None
    ):
        plane_point = np.asarray(fixed_entrance_world, dtype=float)
        plane_normal = np.asarray(
            fixed_channel_axis_world, dtype=float
        )
        plane_normal /= np.linalg.norm(plane_normal)
        shaft_line_start = data.site_xpos[bottom_id]
        shaft_line_end = data.site_xpos[top_id]
        shaft_direction = shaft_line_end - shaft_line_start
        denominator = float(np.dot(shaft_direction, plane_normal))
        if abs(denominator) > 1e-10:
            line_parameter = float(np.dot(
                plane_point - shaft_line_start, plane_normal
            ) / denominator)
            shaft_start = (
                shaft_line_start + line_parameter * shaft_direction
            )
    shaft_points = np.linspace(shaft_start, sparse_points[6], 30)
    # sg1～sg6之间继续在1/3、2/3位置加密。sg1与直杆末点重合，
    # 合并时只保留一次；真实尖端仍作为最后一点单独返回。
    snake_anchors = sparse_points[7:13]
    dense_snake = [snake_anchors[0]]
    for start, end in zip(snake_anchors[:-1], snake_anchors[1:]):
        if np.linalg.norm(end - start) < 1e-10:
            continue
        dense_snake.extend((
            start + (end - start) / 3.0,
            start + 2.0 * (end - start) / 3.0,
            end,
        ))
    sg6_id = object_id(
        model, mujoco.mjtObj.mjOBJ_BODY, "sg6_Link"
    )
    true_tip = (
        data.xpos[sg6_id]
        + data.xmat[sg6_id].reshape(3, 3) @ np.array([0.010, 0.0, 0.0])
    )
    return np.vstack((shaft_points, dense_snake[1:], true_tip))


def open_cone_sphere_margins(points_world, channel, workspace):
    """圆台侧壁硬约束和出口后较弱球面约束的有符号余量。"""
    local = np.atleast_2d(
        channel.frame.world_to_channel(points_world)
    )
    z = local[:, 2]

    # 入口端面开放：z<0继续采用入口侧壁。圆台范围内始终以
    # 侧壁为硬边界，不能用球体并集绕过圆台侧壁。
    clipped_z = np.clip(z, 0.0, channel.length_m)
    cone_radius = (
        channel.entrance_radius_m
        + clipped_z / channel.length_m
        * (
            channel.deep_radius_m
            - channel.entrance_radius_m
        )
    )
    cone_margin = (
        cone_radius
        - np.linalg.norm(local[:, :2], axis=1)
        - channel.required_radius_m
    )
    # 扣除器械半径后检查球/椭球。球体只在圆台出口后生效，
    # 因而与出口孔口重叠的球面不成为边界；球面允许1 mm缓冲。
    effective_axes = (
        workspace.semi_axes_m - channel.required_radius_m
    )
    normalized = np.sqrt(np.sum(
        (
            (local - workspace.center_local_m)
            / effective_axes
        ) ** 2,
        axis=1,
    ))
    workspace_margin = (
        1.0 - normalized
    ) * np.min(effective_axes)
    return np.where(
        z <= channel.length_m,
        cone_margin,
        workspace_margin + SPHERE_SOFT_ALLOWANCE_M,
    )


class LatestTargetSolver:
    """后台只处理最新目标，避免IK阻塞Viewer鼠标事件。"""

    def __init__(
        self, model, data, reference, tip_id, points_fn, channel, workspace,
    ):
        self.model = model
        self.data = data
        self.reference = reference.copy()
        self.tip_id = tip_id
        self.points_fn = points_fn
        self.channel = channel
        self.workspace = workspace
        self.lock = threading.Lock()
        self.condition = threading.Condition(self.lock)
        self.pending = None
        self.latest = None
        self.running = True
        self.q_seed = reference.copy()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def submit(self, position, rotation, mode, sequence):
        with self.condition:
            self.pending = (position.copy(), rotation.copy(), mode, sequence)
            self.condition.notify()

    def result(self):
        with self.lock:
            return self.latest

    def stop(self):
        with self.condition:
            self.running = False
            self.condition.notify()
        self.thread.join(timeout=2.0)

    def _run(self):
        while True:
            with self.condition:
                while self.running and self.pending is None:
                    self.condition.wait()
                if not self.running:
                    return
                position, rotation, mode, sequence = self.pending
                self.pending = None
            mask = FULL_MASK if mode == "ur_active" else TOOL_ONLY_MASK
            result = solve_constrained_ik(
                model=self.model,
                data=self.data,
                q12_initial=self.q_seed,
                target_position_world=position,
                target_rotation_world=rotation,
                tip_site_id=self.tip_id,
                detection_points_fn=self.points_fn,
                channel=self.channel,
                workspace=self.workspace,
                active_mask=mask,
                locked_q12=self.reference,
                max_iterations=100,
            )
            if result.success:
                self.q_seed = result.q12.copy()
            with self.lock:
                self.latest = (sequence, mode, result)


class DifferentialIKController:
    """基于MuJoCo解析雅可比的高频局部约束IK。"""

    def __init__(
        self, model, data, reference, tip_id, points_fn, channel, workspace,
        enforce_safety=False, proactive_safety=False,
    ):
        self.model = model
        self.data = data
        self.q = reference.copy()
        self.tip_id = tip_id
        self.points_fn = points_fn
        self.channel = channel
        self.workspace = workspace
        self.enforce_safety = enforce_safety
        self.proactive_safety = proactive_safety
        self.bounds = np.asarray(independent_bounds(model), dtype=float)
        velocity_map_14 = np.zeros((model.nv, 14))
        for column, name in enumerate(MUJOCO_JOINT_NAMES):
            joint_id = object_id(
                model, mujoco.mjtObj.mjOBJ_JOINT, name
            )
            velocity_map_14[model.jnt_dofadr[joint_id], column] = 1.0
        self.velocity_map = velocity_map_14 @ expansion_matrix()
        self.jac_position = np.zeros((3, model.nv))
        self.jac_rotation = np.zeros((3, model.nv))
        self.jac_base_position = np.zeros((3, model.nv))
        self.jac_base_rotation = np.zeros((3, model.nv))
        self.base_body_id = object_id(
            model, mujoco.mjtObj.mjOBJ_BODY, "xz_Link"
        )
        self.shaft_bottom_id = object_id(
            model, mujoco.mjtObj.mjOBJ_SITE, "cyl_bottom"
        )
        self.shaft_top_id = object_id(
            model, mujoco.mjtObj.mjOBJ_SITE, "cyl_top"
        )
        self.use_traditional_rcm = False
        self.rcm_point_world = channel.frame.origin_world_m.copy()
        self.rcm_tolerance_m = 0.0002
        self.rcm_last_target_position = None
        self.rcm_last_target_rotation = None
        self.rcm_best_task_metric = np.inf
        self.region_contact_allowance_m = 0.0001
        self.lever_trigger_m = 0.001
        self.previous_task_metric = None
        self.stagnant_steps = 0
        self.ur_assist_steps = 0
        self.ur_weight = 20.0
        self.contact_tolerance_m = 0.00005
        self.step_limits = np.array([
            0.025, 0.025, 0.025, 0.025, 0.025, 0.025,
            0.0008, 0.0008, 0.025, 0.025, 0.025, 0.025,
        ])

    def lateral_margins(self):
        """开口圆台与球形工作区并集的安全余量。"""
        if self.use_traditional_rcm:
            return np.array([np.inf])
        return open_cone_sphere_margins(
            self.points_fn(), self.channel, self.workspace
        )

    def rcm_axis_error_m(self):
        """传统RCM点到初始直杆轴线段延长线的距离。"""
        return float(np.linalg.norm(self.rcm_error_vector()))

    def rcm_error_vector(self):
        """从直杆轴线最近点指向固定RCM点的垂直误差向量。"""
        shaft_start = self.data.site_xpos[self.shaft_bottom_id]
        shaft_end = self.data.site_xpos[self.shaft_top_id]
        direction = shaft_end - shaft_start
        norm = np.linalg.norm(direction)
        if norm < 1e-12:
            return np.full(3, np.inf)
        unit = direction / norm
        offset = self.rcm_point_world - shaft_start
        return offset - unit * np.dot(offset, unit)

    def control_margins(self):
        """圆台侧壁和非孔口球面硬约束，不约束入口及出口孔口。"""
        if self.use_traditional_rcm:
            return np.array([
                self.rcm_tolerance_m - self.rcm_axis_error_m()
            ])
        return self.lateral_margins()

    def step(
        self, target_position, target_rotation, mode, q_current=None,
    ):
        # Viewer显示状态是唯一控制状态，下一帧必须从实际显示姿态继续。
        if q_current is not None:
            self.q = np.asarray(q_current, dtype=float).copy()
        mask = FULL_MASK if mode == "ur_active" else TOOL_ONLY_MASK
        set_independent_q(self.model, self.data, self.q)
        current_position = self.data.site_xpos[self.tip_id].copy()
        current_rotation = self.data.site_xmat[
            self.tip_id
        ].reshape(3, 3).copy()
        position_error = target_position - current_position
        rotation_error = Rotation.from_matrix(
            target_rotation @ current_rotation.T
        ).as_rotvec()
        position_norm = np.linalg.norm(position_error)
        if position_norm > 0.002:
            position_error *= 0.002 / position_norm
        rotation_norm = np.linalg.norm(rotation_error)
        task_metric = position_norm + 0.02 * rotation_norm
        tracking_requested = (
            position_norm > 0.001
            or rotation_norm > np.deg2rad(2.0)
        )
        if (
            tracking_requested
            and self.previous_task_metric is not None
            and task_metric >= self.previous_task_metric - 1e-5
        ):
            self.stagnant_steps += 1
        else:
            self.stagnant_steps = 0
        if mode == "ur_active" and self.stagnant_steps >= 15:
            self.ur_assist_steps = 100
            self.stagnant_steps = 0
        ur_assist = mode == "ur_active" and self.ur_assist_steps > 0
        if self.ur_assist_steps > 0:
            self.ur_assist_steps -= 1
        self.previous_task_metric = task_metric
        maximum_rotation_step = np.deg2rad(3.0)
        if rotation_norm > maximum_rotation_step:
            rotation_error *= maximum_rotation_step / rotation_norm

        mujoco.mj_jacSite(
            self.model, self.data, self.jac_position,
            self.jac_rotation, self.tip_id,
        )
        task_jacobian = np.vstack((
            self.jac_position @ self.velocity_map,
            0.02 * self.jac_rotation @ self.velocity_map,
        ))
        task_error = np.concatenate((
            position_error, 0.02 * rotation_error
        ))

        jacobian = task_jacobian[:, mask]
        error = task_error
        # 沿用旧控制器的思路：UR较“懒”，器械段优先运动。
        target_ur_weight = 1.5 if ur_assist else 20.0
        self.ur_weight += 0.08 * (
            target_ur_weight - self.ur_weight
        )
        ur_weight = self.ur_weight
        joint_weights = np.array([
            ur_weight, ur_weight, ur_weight,
            ur_weight, ur_weight, ur_weight,
            1.0, 1.0, 0.5, 0.5, 0.5, 0.5,
        ])[mask]
        weight_inverse = np.diag(1.0 / joint_weights)
        damping = 2e-3
        tracking_step = weight_inverse @ jacobian.T @ np.linalg.solve(
            jacobian @ weight_inverse @ jacobian.T
            + damping * np.eye(jacobian.shape[0]),
            error,
        )
        current_lateral_margin = float(np.min(self.lateral_margins()))
        control_margins = self.control_margins()
        critical_index = int(np.argmin(control_margins))
        current_hard_margin = float(control_margins[critical_index])
        lever_active = (
            self.enforce_safety
            and self.proactive_safety
            and current_lateral_margin < self.lever_trigger_m
        )
        active_step = tracking_step
        if lever_active:
            active_indices = np.flatnonzero(mask)
            margin_gradient = np.zeros(len(active_indices))
            for column, q_index in enumerate(active_indices):
                epsilon = (
                    1e-6 if q_index in (6, 7) else 1e-5
                )
                perturbed = self.q.copy()
                perturbed[q_index] = np.clip(
                    perturbed[q_index] + epsilon,
                    self.bounds[q_index, 0],
                    self.bounds[q_index, 1],
                )
                actual_epsilon = perturbed[q_index] - self.q[q_index]
                if abs(actual_epsilon) < 1e-12:
                    continue
                set_independent_q(self.model, self.data, perturbed)
                perturbed_margin = float(np.min(
                    self.lateral_margins()
                ))
                margin_gradient[column] = (
                    perturbed_margin - current_lateral_margin
                ) / actual_epsilon
            set_independent_q(self.model, self.data, self.q)
            gradient_norm_squared = float(
                np.dot(margin_gradient, margin_gradient)
            )
            if gradient_norm_squared > 1e-12:
                gradient_pinv = (
                    margin_gradient
                    / (gradient_norm_squared + 1e-8)
                )
                desired_recovery = np.clip(
                    0.45 * (
                        self.lever_trigger_m
                        - current_lateral_margin
                    ),
                    0.0, 0.00045,
                )
                safety_step = gradient_pinv * desired_recovery
                nullspace = (
                    np.eye(len(active_indices))
                    - np.outer(gradient_pinv, margin_gradient)
                )
                # 安全恢复最高优先；末端跟踪在安全任务零空间内完成。
                active_step = safety_step + nullspace @ tracking_step

        # 接触约束的局部一阶投影：先将关节步投影到最危险约束的
        # 可行半空间，避免每帧在“接受/拒绝”之间跳变。
        if self.enforce_safety:
            active_indices = np.flatnonzero(mask)
            hard_gradient = np.zeros(len(active_indices))
            for column, q_index in enumerate(active_indices):
                epsilon = 1e-6 if q_index in (6, 7) else 1e-5
                perturbed = self.q.copy()
                perturbed[q_index] = np.clip(
                    perturbed[q_index] + epsilon,
                    self.bounds[q_index, 0],
                    self.bounds[q_index, 1],
                )
                actual_epsilon = perturbed[q_index] - self.q[q_index]
                if abs(actual_epsilon) < 1e-12:
                    continue
                set_independent_q(self.model, self.data, perturbed)
                hard_gradient[column] = (
                    self.control_margins()[critical_index]
                    - current_hard_margin
                ) / actual_epsilon
            set_independent_q(self.model, self.data, self.q)
            predicted_margin = (
                current_hard_margin
                + float(np.dot(hard_gradient, active_step))
            )
            lower_margin = -self.contact_tolerance_m
            gradient_norm_squared = float(
                np.dot(hard_gradient, hard_gradient)
            )
            if (
                predicted_margin < lower_margin
                and gradient_norm_squared > 1e-12
            ):
                active_step += hard_gradient * (
                    (lower_margin - predicted_margin)
                    / (gradient_norm_squared + 1e-10)
                )
        step = np.zeros(12)
        step[mask] = 0.18 * active_step
        ratio = np.max(
            np.abs(step) / np.maximum(self.step_limits, 1e-12)
        )
        if ratio > 1.0:
            step /= ratio

        if not self.enforce_safety:
            accepted = np.clip(
                self.q + step, self.bounds[:, 0], self.bounds[:, 1]
            )
            accepted[~mask] = self.q[~mask]
        else:
            accepted = self.q.copy()
            for scale in (
                1.0, 0.8, 0.6, 0.4, 0.25, 0.125, 0.0625,
            ):
                candidate = np.clip(
                    self.q + scale * step,
                    self.bounds[:, 0], self.bounds[:, 1],
                )
                candidate[~mask] = self.q[~mask]
                set_independent_q(self.model, self.data, candidate)
                margins = self.control_margins()
                candidate_margin = float(np.min(margins))
                safe_candidate = (
                    candidate_margin >= -self.contact_tolerance_m
                )
                recovering_candidate = (
                    current_hard_margin < -1e-8
                    and candidate_margin > current_hard_margin + 1e-9
                )
                if safe_candidate or recovering_candidate:
                    accepted = candidate
                    break
        self.q = accepted
        set_independent_q(self.model, self.data, self.q)
        final_position = self.data.site_xpos[self.tip_id].copy()
        final_rotation = self.data.site_xmat[
            self.tip_id
        ].reshape(3, 3).copy()
        return (
            self.q.copy(),
            np.linalg.norm(target_position - final_position),
            np.linalg.norm(Rotation.from_matrix(
                target_rotation @ final_rotation.T
            ).as_rotvec()),
            float(np.min(self.control_margins())),
            lever_active,
            ur_assist,
        )


class LegacyStyleController(DifferentialIKController):
    """复现surgical_robot_rcm.py结构，仅替换通道几何。"""

    def constraint_gradient(self, mask, constraint_index, base_margin):
        active_indices = np.flatnonzero(mask)
        gradient = np.zeros(len(active_indices))
        for column, q_index in enumerate(active_indices):
            epsilon = 1e-6 if q_index in (6, 7) else 1e-5
            perturbed = self.q.copy()
            perturbed[q_index] = np.clip(
                perturbed[q_index] + epsilon,
                self.bounds[q_index, 0],
                self.bounds[q_index, 1],
            )
            actual = perturbed[q_index] - self.q[q_index]
            if abs(actual) < 1e-12:
                continue
            set_independent_q(self.model, self.data, perturbed)
            gradient[column] = (
                self.control_margins()[constraint_index] - base_margin
            ) / actual
        set_independent_q(self.model, self.data, self.q)
        return gradient

    def rcm_constraint_jacobian(self, mask, base_error):
        """RCM误差向量对关节的雅可比；纠偏列仅保留UR1～UR6。"""
        active_indices = np.flatnonzero(mask)
        jacobian = np.zeros((3, len(active_indices)))
        for column, q_index in enumerate(active_indices):
            if q_index >= 6:
                continue
            epsilon = 1e-5
            perturbed = self.q.copy()
            perturbed[q_index] = np.clip(
                perturbed[q_index] + epsilon,
                self.bounds[q_index, 0],
                self.bounds[q_index, 1],
            )
            actual = perturbed[q_index] - self.q[q_index]
            if abs(actual) < 1e-12:
                continue
            set_independent_q(self.model, self.data, perturbed)
            jacobian[:, column] = (
                self.rcm_error_vector() - base_error
            ) / actual
        set_independent_q(self.model, self.data, self.q)
        return jacobian

    def step(
        self, target_position, target_rotation, mode, q_current=None,
    ):
        if q_current is not None:
            self.q = np.asarray(q_current, dtype=float).copy()
        mask = FULL_MASK if mode == "ur_active" else TOOL_ONLY_MASK
        if self.use_traditional_rcm:
            mask = mask.copy()
            mask[6] = False  # 传统RCM过程中锁定直线插入单元line
        active_indices = np.flatnonzero(mask)
        weights_all = np.array([
            20.0, 20.0, 20.0, 20.0, 20.0, 20.0,
            0.8, 0.8, 0.15, 0.15, 0.15, 0.15,
        ])
        weights = weights_all[mask]
        weight_inverse = np.diag(1.0 / weights)
        dt = 0.012 if self.use_traditional_rcm else 0.005
        k_position = 20.0
        k_rotation = 20.0
        k_wall = 24.0
        damping = 0.02
        lever_trigger = self.lever_trigger_m
        recovery_clearance = 0.0002
        k_lever = 0.80
        lever_active = False

        substeps = 1 if self.use_traditional_rcm else 3
        for _ in range(substeps):
            set_independent_q(self.model, self.data, self.q)
            current_position = self.data.site_xpos[self.tip_id].copy()
            current_rotation = self.data.site_xmat[
                self.tip_id
            ].reshape(3, 3).copy()
            position_error = target_position - current_position
            position_norm = np.linalg.norm(position_error)
            # 雅可比只在局部有效。大幅拖动时限制单次使用的任务误差，
            # 但目标本身不裁剪，后续帧会继续追踪直至到达。
            if position_norm > 0.008:
                position_error *= 0.008 / position_norm
            rotation_error = Rotation.from_matrix(
                target_rotation @ current_rotation.T
            ).as_rotvec()
            rotation_norm = np.linalg.norm(rotation_error)
            max_rotation_error = np.deg2rad(6.0)
            if rotation_norm > max_rotation_error:
                rotation_error *= max_rotation_error / rotation_norm

            mujoco.mj_jacSite(
                self.model, self.data, self.jac_position,
                self.jac_rotation, self.tip_id,
            )
            tip_position_jacobian = (
                self.jac_position @ self.velocity_map
            )[:, mask]
            tip_rotation_jacobian = (
                self.jac_rotation @ self.velocity_map
            )[:, mask]
            mujoco.mj_jacBody(
                self.model, self.data, self.jac_base_position,
                self.jac_base_rotation, self.base_body_id,
            )
            base_jacobian = (
                self.jac_base_position @ self.velocity_map
            )[:, mask]
            base_rotation_jacobian = (
                self.jac_base_rotation @ self.velocity_map
            )[:, mask]

            margins = self.control_margins()
            critical_index = int(np.argmin(margins))
            minimum_margin = float(margins[critical_index])
            constraint_step = np.zeros(len(active_indices))
            nullspace = np.eye(len(active_indices))
            if self.use_traditional_rcm:
                rcm_error = self.rcm_error_vector()
                rcm_jacobian = self.rcm_constraint_jacobian(
                    mask, rcm_error
                )
                rcm_inverse = np.linalg.pinv(
                    rcm_jacobian, rcond=1e-4
                )
                # 最高优先级等式任务，仅UR纠正轴线偏差。
                constraint_step = (
                    rcm_inverse @ (-12.0 * rcm_error)
                )
                nullspace = (
                    np.eye(len(active_indices))
                    - rcm_inverse @ rcm_jacobian
                )
            elif (
                self.enforce_safety
                and minimum_margin < recovery_clearance
            ):
                gradient = self.constraint_gradient(
                    mask, critical_index, minimum_margin
                )
                gradient_row = gradient.reshape(1, -1)
                inverse = (
                    weight_inverse @ gradient_row.T
                    @ np.linalg.inv(
                        gradient_row @ weight_inverse
                        @ gradient_row.T + 1e-3 * np.eye(1)
                    )
                )
                requested_margin_velocity = np.array([
                    k_wall * (
                        recovery_clearance - minimum_margin
                    )
                ])
                constraint_step = inverse @ requested_margin_velocity
                nullspace = (
                    np.eye(len(active_indices))
                    - inverse @ gradient_row
                )

            lever_velocity = np.zeros(3)
            lateral_margins = self.lateral_margins()
            lateral_index = int(np.argmin(lateral_margins))
            lateral_margin = float(lateral_margins[lateral_index])
            if (
                mode == "ur_active"
                and lateral_margin < lever_trigger
            ):
                points = self.points_fn()
                local = self.channel.frame.world_to_channel(
                    points[lateral_index]
                )
                radial_norm = np.linalg.norm(local[:2])
                if radial_norm > 1e-9:
                    radial_local = np.array([
                        local[0] / radial_norm,
                        local[1] / radial_norm,
                        0.0,
                    ])
                    radial_world = (
                        self.channel.frame.rotation_world_from_channel
                        @ radial_local
                    )
                    intensity = np.clip(
                        1.0 - lateral_margin / lever_trigger,
                        0.0, 1.5,
                    )
                    lever_velocity = (
                        -radial_world * k_lever * intensity
                    )
                    lever_active = True

            tip_jacobian = np.vstack((
                tip_position_jacobian,
                tip_rotation_jacobian,
            ))
            tip_velocity = np.concatenate((
                k_position * position_error,
                k_rotation * rotation_error,
            ))
            if self.use_traditional_rcm:
                current_axis = (
                    self.data.site_xpos[self.shaft_top_id]
                    - self.data.site_xpos[self.shaft_bottom_id]
                )
                current_axis /= np.linalg.norm(current_axis)
                desired_axis = (
                    target_position - self.rcm_point_world
                )
                desired_axis_norm = np.linalg.norm(desired_axis)
                if desired_axis_norm > 1e-9:
                    desired_axis /= desired_axis_norm
                    cross_axis = np.cross(
                        current_axis, desired_axis
                    )
                    cross_norm = np.linalg.norm(cross_axis)
                    if cross_norm > 1e-9:
                        swing_angle = np.arctan2(
                            cross_norm,
                            np.clip(
                                np.dot(current_axis, desired_axis),
                                -1.0, 1.0,
                            ),
                        )
                        swing_error = (
                            cross_axis / cross_norm * swing_angle
                        )
                    else:
                        swing_error = np.zeros(3)
                    # 中等权重的轴向摆动任务会调用UR，但不锁定蛇骨。
                    swing_weight = 0.35
                    tip_jacobian = np.vstack((
                        tip_jacobian,
                        swing_weight * base_rotation_jacobian,
                    ))
                    tip_velocity = np.concatenate((
                        tip_velocity,
                        swing_weight * 8.0 * swing_error,
                    ))
            projected_tip = tip_jacobian @ nullspace
            tip_rhs = (
                tip_velocity - tip_jacobian @ constraint_step
            )
            tip_hessian = (
                projected_tip.T @ projected_tip
                + np.diag(weights * damping)
            )
            tip_inverse = np.linalg.solve(
                tip_hessian, projected_tip.T
            )
            primary_step = tip_inverse @ tip_rhs
            tip_nullspace = (
                np.eye(len(active_indices))
                - tip_inverse @ projected_tip
            )

            # UR1～UR6和line参与杠杆辅助；末端跟踪保持主任务。
            lever_columns = np.flatnonzero(active_indices <= 6)
            projected_base = (
                base_jacobian
                @ nullspace
                @ tip_nullspace[:, lever_columns]
            )
            base_rhs = (
                lever_velocity
                - base_jacobian @ (
                    constraint_step + nullspace @ primary_step
                )
            )
            lever_step = np.zeros(len(active_indices))
            if lever_columns.size:
                lever_weights = weights[lever_columns]
                base_hessian = (
                    projected_base.T @ projected_base
                    + np.diag(lever_weights * damping)
                )
                lever_step[lever_columns] = np.linalg.solve(
                    base_hessian, projected_base.T @ base_rhs
                )
            velocity = (
                constraint_step
                + nullspace @ (
                    primary_step + tip_nullspace @ lever_step
                )
            )
            velocity_limits = np.array([
                0.5, 0.5, 0.5, 0.5, 0.5, 0.5,
                0.04, 0.6, 2.0, 2.0, 2.0, 2.0,
            ])[mask]
            velocity = np.clip(
                velocity, -velocity_limits, velocity_limits
            )
            current_q = self.q.copy()
            current_margin = float(np.min(self.control_margins()))
            current_task_metric = (
                np.linalg.norm(target_position - current_position)
                + 0.02 * np.linalg.norm(Rotation.from_matrix(
                    target_rotation @ current_rotation.T
                ).as_rotvec())
            )
            if self.use_traditional_rcm:
                target_changed = (
                    self.rcm_last_target_position is None
                    or self.rcm_last_target_rotation is None
                    or np.linalg.norm(
                        target_position
                        - self.rcm_last_target_position
                    ) > 1e-4
                    or np.linalg.norm(
                        Rotation.from_matrix(
                            target_rotation
                            @ self.rcm_last_target_rotation.T
                        ).as_rotvec()
                    ) > np.deg2rad(0.25)
                )
                if target_changed:
                    self.rcm_best_task_metric = current_task_metric
                    self.rcm_last_target_position = (
                        target_position.copy()
                    )
                    self.rcm_last_target_rotation = (
                        target_rotation.copy()
                    )
                else:
                    self.rcm_best_task_metric = min(
                        self.rcm_best_task_metric,
                        current_task_metric,
                    )
            accepted = current_q
            accepted_tracking_step = False
            for scale in (
                1.0, 0.8, 0.6, 0.4, 0.25, 0.125,
                0.0625, 0.03125, 0.015625, 0.0078125,
                0.00390625, 0.001953125,
            ):
                candidate = current_q.copy()
                candidate[active_indices] += scale * velocity * dt
                candidate = np.clip(
                    candidate, self.bounds[:, 0], self.bounds[:, 1]
                )
                candidate[~mask] = current_q[~mask]
                set_independent_q(self.model, self.data, candidate)
                candidate_margin = float(np.min(
                    self.control_margins()
                ))
                allowed_margin = (
                    0.0
                    if self.use_traditional_rcm
                    else -self.region_contact_allowance_m
                )
                safe_candidate = candidate_margin >= allowed_margin
                if self.use_traditional_rcm:
                    candidate_position = self.data.site_xpos[
                        self.tip_id
                    ].copy()
                    candidate_rotation = self.data.site_xmat[
                        self.tip_id
                    ].reshape(3, 3).copy()
                    candidate_task_metric = (
                        np.linalg.norm(
                            target_position - candidate_position
                        )
                        + 0.02 * np.linalg.norm(
                            Rotation.from_matrix(
                                target_rotation
                                @ candidate_rotation.T
                            ).as_rotvec()
                        )
                    )
                    tracking_not_worse = (
                        candidate_task_metric
                        <= self.rcm_best_task_metric + 0.0005
                    )
                else:
                    tracking_not_worse = True
                recovering_candidate = (
                    current_margin < -1e-9
                    and candidate_margin > current_margin + 1e-9
                )
                if (
                    (safe_candidate and tracking_not_worse)
                    or recovering_candidate
                ):
                    accepted = candidate
                    accepted_tracking_step = True
                    break
            if (
                not accepted_tracking_step
                and self.enforce_safety
                and not self.use_traditional_rcm
                and current_margin < recovery_clearance
            ):
                recovery_gradient = self.constraint_gradient(
                    mask, critical_index, current_margin
                )
                gradient_norm_squared = float(
                    np.dot(recovery_gradient, recovery_gradient)
                )
                if gradient_norm_squared > 1e-12:
                    recovery_step = (
                        recovery_gradient
                        * (recovery_clearance - current_margin)
                        / (gradient_norm_squared + 1e-10)
                    )
                    for scale in (1.0, 0.5, 0.25, 0.125, 0.0625):
                        candidate = current_q.copy()
                        candidate[active_indices] += (
                            scale * recovery_step
                        )
                        candidate = np.clip(
                            candidate,
                            self.bounds[:, 0],
                            self.bounds[:, 1],
                        )
                        candidate[~mask] = current_q[~mask]
                        set_independent_q(
                            self.model, self.data, candidate
                        )
                        candidate_margin = float(np.min(
                            self.control_margins()
                        ))
                        if (
                            candidate_margin >= -1e-9
                            and candidate_margin
                            > current_margin + 1e-9
                        ):
                            accepted = candidate
                            break
            self.q = accepted

        set_independent_q(self.model, self.data, self.q)
        final_position = self.data.site_xpos[self.tip_id].copy()
        final_rotation = self.data.site_xmat[
            self.tip_id
        ].reshape(3, 3).copy()
        return (
            self.q.copy(),
            np.linalg.norm(target_position - final_position),
            np.linalg.norm(Rotation.from_matrix(
                target_rotation @ final_rotation.T
            ).as_rotvec()),
            float(np.min(self.control_margins())),
            lever_active,
            False,
        )


class NasalConeQPController(DifferentialIKController):
    """圆台/球体速度屏障QP，不使用RCM和事后LEVER回拉。"""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.reference = self.q.copy()
        self.previous_delta = np.zeros(12)
        self.active_margin_m = 0.002
        self.contact_allowance_m = 0.0001
        self.jac_shaft_rotation = np.zeros((3, self.model.nv))

    def margin_jacobian(self, mask, base_margins, active_rows):
        active_indices = np.flatnonzero(mask)
        jacobian = np.zeros((len(active_rows), len(active_indices)))
        for column, q_index in enumerate(active_indices):
            epsilon = 1e-6 if q_index in (6, 7) else 1e-5
            perturbed = self.q.copy()
            perturbed[q_index] = np.clip(
                perturbed[q_index] + epsilon,
                self.bounds[q_index, 0],
                self.bounds[q_index, 1],
            )
            actual = perturbed[q_index] - self.q[q_index]
            if abs(actual) < 1e-12:
                continue
            set_independent_q(self.model, self.data, perturbed)
            perturbed_margins = self.control_margins()
            jacobian[:, column] = (
                perturbed_margins[active_rows]
                - base_margins[active_rows]
            ) / actual
        set_independent_q(self.model, self.data, self.q)
        return jacobian

    def step(
        self, target_position, target_rotation, mode, q_current=None,
    ):
        if q_current is not None:
            self.q = np.asarray(q_current, dtype=float).copy()
        mask = FULL_MASK if mode == "ur_active" else TOOL_ONLY_MASK
        active_indices = np.flatnonzero(mask)
        set_independent_q(self.model, self.data, self.q)

        current_position = self.data.site_xpos[self.tip_id].copy()
        current_rotation = self.data.site_xmat[
            self.tip_id
        ].reshape(3, 3).copy()
        position_error = target_position - current_position
        orientation_error = Rotation.from_matrix(
            target_rotation @ current_rotation.T
        ).as_rotvec()
        desired_position_step = 0.16 * position_error
        norm = np.linalg.norm(desired_position_step)
        if norm > 0.001:
            desired_position_step *= 0.001 / norm
        desired_rotation_step = 0.12 * orientation_error
        norm = np.linalg.norm(desired_rotation_step)
        if norm > np.deg2rad(2.0):
            desired_rotation_step *= np.deg2rad(2.0) / norm

        mujoco.mj_jacSite(
            self.model, self.data,
            self.jac_position, self.jac_rotation, self.tip_id,
        )
        mujoco.mj_jacSite(
            self.model, self.data,
            self.jac_base_position, self.jac_shaft_rotation,
            self.shaft_top_id,
        )
        j_tip = np.vstack((
            self.jac_position @ self.velocity_map,
            self.jac_rotation @ self.velocity_map,
        ))[:, mask]
        tip_scale = np.array([
            0.001, 0.001, 0.001,
            np.deg2rad(2.0), np.deg2rad(2.0), np.deg2rad(2.0),
        ])
        scaled_tip_matrix = j_tip / tip_scale[:, None]
        scaled_tip_rhs = np.concatenate((
            desired_position_step,
            desired_rotation_step,
        )) / tip_scale

        shaft_start = self.data.site_xpos[self.shaft_bottom_id]
        shaft_end = self.data.site_xpos[self.shaft_top_id]
        current_axis = shaft_end - shaft_start
        current_axis /= np.linalg.norm(current_axis)
        desired_axis = (
            self.channel.frame.rotation_world_from_channel[:, 2]
        )
        axis_error = np.cross(current_axis, desired_axis)
        j_shaft = (
            self.jac_shaft_rotation @ self.velocity_map
        )[:, mask]
        axis_weight = 0.12
        scaled_axis_matrix = np.sqrt(axis_weight) * j_shaft
        scaled_axis_rhs = np.sqrt(axis_weight) * 0.10 * axis_error

        margins = self.control_margins()
        active_rows = np.flatnonzero(
            margins <= self.active_margin_m
        )
        margin_jacobian = self.margin_jacobian(
            mask, margins, active_rows
        ) if active_rows.size else np.zeros(
            (0, len(active_indices))
        )
        # 低权重余量改善任务：只让UR1～UR6和line直接远离边界，
        # 蛇骨保留给末端位姿补偿，从而自然形成杠杆式协调运动。
        clearance_matrix = np.zeros_like(margin_jacobian)
        lever_columns = np.flatnonzero(active_indices <= 6)
        clearance_matrix[:, lever_columns] = margin_jacobian[
            :, lever_columns
        ]
        if active_rows.size:
            urgency = np.clip(
                (
                    self.active_margin_m - margins[active_rows]
                ) / (
                    self.active_margin_m
                    + self.contact_allowance_m
                ),
                0.0, 1.0,
            )
        else:
            urgency = np.zeros(0)
        clearance_weight = 0.05
        clearance_scale = 0.001
        scaled_clearance_matrix = (
            np.sqrt(clearance_weight)
            * urgency[:, None]
            * clearance_matrix / clearance_scale
        )
        scaled_clearance_rhs = (
            np.sqrt(clearance_weight)
            * urgency * 0.00015 / clearance_scale
        )

        dt = 0.01
        velocity_limits = np.array([
            0.5, 0.5, 0.5, 0.5, 0.5, 0.5,
            0.04, 0.6, 2.0, 2.0, 2.0, 2.0,
        ])[mask]
        lower = np.maximum(
            -velocity_limits * dt,
            self.bounds[active_indices, 0] - self.q[active_indices],
        )
        upper = np.minimum(
            velocity_limits * dt,
            self.bounds[active_indices, 1] - self.q[active_indices],
        )
        weights = np.array([
            1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            0.3, 0.5, 0.2, 0.2, 0.2, 0.2,
        ])[mask]
        drift = self.q[active_indices] - self.reference[active_indices]

        def objective(delta):
            tip_residual = (
                scaled_tip_matrix @ delta - scaled_tip_rhs
            )
            axis_residual = (
                scaled_axis_matrix @ delta - scaled_axis_rhs
            )
            clearance_residual = (
                scaled_clearance_matrix @ delta
                - scaled_clearance_rhs
            )
            return float(
                0.5 * np.dot(tip_residual, tip_residual)
                + 0.5 * np.dot(axis_residual, axis_residual)
                + 0.5 * np.dot(
                    clearance_residual, clearance_residual
                )
                + 0.5 * np.dot(weights * delta, delta)
                + 0.002 * np.dot(drift, delta)
            )

        def objective_jacobian(delta):
            return (
                scaled_tip_matrix.T
                @ (scaled_tip_matrix @ delta - scaled_tip_rhs)
                + scaled_axis_matrix.T
                @ (scaled_axis_matrix @ delta - scaled_axis_rhs)
                + scaled_clearance_matrix.T
                @ (
                    scaled_clearance_matrix @ delta
                    - scaled_clearance_rhs
                )
                + weights * delta
                + 0.002 * drift
            )

        constraints = []
        if active_rows.size:
            # g_next >= -allowance；靠近边界时逐渐限制外向速度。
            base = margins[active_rows] + self.contact_allowance_m
            constraints.append({
                "type": "ineq",
                "fun": lambda delta: (
                    0.8 * base + margin_jacobian @ delta
                ),
                "jac": lambda delta: margin_jacobian,
            })
        initial = np.clip(
            self.previous_delta[active_indices], lower, upper
        )
        with warnings.catch_warnings():
            warnings.filterwarnings(
                "ignore",
                message="Values in x were outside bounds",
                category=RuntimeWarning,
            )
            optimization = minimize(
                objective,
                initial,
                jac=objective_jacobian,
                method="SLSQP",
                bounds=list(zip(lower, upper)),
                constraints=constraints,
                options={"maxiter": 25, "ftol": 1e-9, "disp": False},
            )
        delta = (
            optimization.x
            if optimization.success
            and np.all(np.isfinite(optimization.x))
            else np.zeros(len(active_indices))
        )

        current_q = self.q.copy()
        accepted = current_q
        for scale in (1.0, 0.5, 0.25, 0.125):
            candidate = current_q.copy()
            candidate[active_indices] += scale * delta
            candidate[~mask] = current_q[~mask]
            set_independent_q(self.model, self.data, candidate)
            if np.min(self.control_margins()) >= (
                -self.contact_allowance_m
            ):
                accepted = candidate
                break
        self.q = accepted
        self.previous_delta[:] = 0.0
        self.previous_delta[active_indices] = (
            accepted - current_q
        )[active_indices]
        set_independent_q(self.model, self.data, self.q)

        final_position = self.data.site_xpos[self.tip_id].copy()
        final_rotation = self.data.site_xmat[
            self.tip_id
        ].reshape(3, 3).copy()
        return (
            self.q.copy(),
            float(np.linalg.norm(target_position - final_position)),
            float(np.linalg.norm(Rotation.from_matrix(
                target_rotation @ final_rotation.T
            ).as_rotvec())),
            float(np.min(self.control_margins())),
            False,
            False,
        )


class SwitchableConeRCMController:
    """在圆台速度屏障QP与论文式可编程RCM QP之间切换。"""

    def __init__(self, *args, **kwargs):
        self.cone = NasalConeQPController(*args, **kwargs)
        self.rcm = PaperRCMQPController(*args, **kwargs)
        self.mode = "cone"
        self.previous_task_metric = None
        self.stagnant_steps = 0
        self.ur_assist_steps = 0

    @property
    def q(self):
        return (
            self.rcm.q if self.mode == "rcm" else self.cone.q
        )

    @q.setter
    def q(self, value):
        q = np.asarray(value, dtype=float).copy()
        self.cone.q = q.copy()
        self.rcm.q = q.copy()

    @property
    def rcm_tolerance_m(self):
        return self.rcm.rcm_tolerance_m

    def rcm_axis_error_m(self):
        return float(np.linalg.norm(
            self.rcm.programmable_rcm_error()
        ))

    def set_mode(self, mode):
        if mode not in ("cone", "rcm"):
            raise ValueError("mode必须为cone或rcm")
        current_q = self.q.copy()
        self.cone.q = current_q.copy()
        self.rcm.q = current_q.copy()
        if mode == "rcm":
            set_independent_q(
                self.rcm.model, self.rcm.data, current_q
            )
            p6 = self.rcm.data.site_xpos[
                self.rcm.shaft_bottom_id
            ].copy()
            p7 = self.rcm.data.site_xpos[
                self.rcm.shaft_top_id
            ].copy()
            segment = p7 - p6
            self.rcm.mu = float(np.clip(
                np.dot(
                    self.rcm.rcm_point_world - p6, segment
                ) / np.dot(segment, segment),
                0.0, 1.0,
            ))
            self.rcm.previous_x[:] = 0.0
        else:
            self.cone.previous_delta[:] = 0.0
        self.mode = mode

    def reset_state(self, q):
        self.q = q
        self.cone.previous_delta[:] = 0.0
        self.rcm.previous_x[:] = 0.0
        self.previous_task_metric = None
        self.stagnant_steps = 0
        self.ur_assist_steps = 0

    def step(
        self, target_position, target_rotation, mode, q_current=None,
    ):
        controller = (
            self.rcm if self.mode == "rcm" else self.cone
        )
        result = controller.step(
            target_position, target_rotation, mode, q_current
        )
        other = self.cone if self.mode == "rcm" else self.rcm
        other.q = result[0].copy()
        return result


def main():
    args = parse_args()
    if args.solve_hz <= 0.0:
        raise ValueError("--solve-hz必须大于0")
    if args.position_scale <= 0.0 or args.rotation_scale <= 0.0:
        raise ValueError("主从平移和旋转比例必须大于0")
    if not 0.0 < args.target_smoothing <= 1.0:
        raise ValueError("--target-smoothing必须在(0, 1]内")
    if not 0.0 < args.joint_smoothing <= 1.0:
        raise ValueError("--joint-smoothing必须在(0, 1]内")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    set_initial_pose(model, data)
    reference = reduce_14_to_12(INITIAL_Q)
    (
        _, channel, workspace, bottom_id, top_id, origin_ratio
    ) = fixed_geometry_from_initial_pose(model, data)
    if args.constraint_mode == "contact":
        channel = replace(channel, safety_distance_m=0.0)
    workspace = workspace_for_args(workspace, args)
    tip_id = object_id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    restore_original_control_site(model, data, tip_id)
    sg6_body_id = object_id(
        model, mujoco.mjtObj.mjOBJ_BODY, "sg6_Link"
    )
    model.geom_rgba[
        model.geom_bodyid == sg6_body_id, 3
    ] = 0.45
    move_body_id = object_id(model, mujoco.mjtObj.mjOBJ_BODY, "move")
    mocap_id = model.body_mocapid[move_body_id]
    if mocap_id < 0:
        raise RuntimeError("move body不是mocap body")
    # 原模型中的mocap坐标架轴长约50 mm，对毫米级工作区过大。
    move_geom_ids = np.flatnonzero(
        model.geom_bodyid == move_body_id
    )
    for geom_id in move_geom_ids:
        if model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_SPHERE:
            model.geom_size[geom_id, 0] = 0.001
            model.geom_rgba[geom_id] = [1.0, 0.85, 0.0, 1.0]
            continue
        if model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_BOX:
            dominant_axis = int(np.argmax(model.geom_size[geom_id]))
            direction = np.sign(model.geom_pos[geom_id, dominant_axis])
            if dominant_axis == 2:
                direction = 1.0
            model.geom_size[geom_id] = 0.0003
            model.geom_size[geom_id, dominant_axis] = 0.004
            model.geom_pos[geom_id] = 0.0
            model.geom_pos[geom_id, dominant_axis] = direction * 0.004
    nominal_rotation = data.site_xmat[tip_id].reshape(3, 3).copy()
    data.mocap_pos[mocap_id] = data.site_xpos[tip_id].copy()
    nominal_quaternion = np.empty(4)
    mujoco.mju_mat2Quat(
        nominal_quaternion, nominal_rotation.reshape(9)
    )
    data.mocap_quat[mocap_id] = nominal_quaternion
    mujoco.mj_forward(model, data)

    solver_model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    solver_data = mujoco.MjData(solver_model)
    set_initial_pose(solver_model, solver_data)
    (
        _, solver_channel, solver_workspace, solver_bottom_id,
        solver_top_id, solver_origin_ratio,
    ) = fixed_geometry_from_initial_pose(solver_model, solver_data)
    if args.constraint_mode == "contact":
        solver_channel = replace(
            solver_channel, safety_distance_m=0.0
        )
    solver_workspace = workspace_for_args(solver_workspace, args)
    solver_tip_id = object_id(
        solver_model, mujoco.mjtObj.mjOBJ_SITE, "ee_site"
    )
    restore_original_control_site(
        solver_model, solver_data, solver_tip_id
    )

    def solver_points():
        return interactive_detection_points(
            solver_model, solver_data, solver_bottom_id, solver_top_id,
            solver_origin_ratio,
            solver_channel.frame.origin_world_m,
            solver_channel.frame.rotation_world_from_channel[:, 2],
        )[:-1]

    shape_text = "球体" if args.workspace_shape == "sphere" else "椭球"
    tool_names = [
        name for name, enabled
        in zip(INDEPENDENT_DOF_NAMES, TOOL_ONLY_MASK) if enabled
    ]
    print(f"约束场景: 圆台 + {shape_text}")
    print(f"UR锁定时器械自由度: {', '.join(tool_names)}")
    if args.validate_only:
        controller_class = {
            "nasal_qp": SwitchableConeRCMController,
            "legacy": LegacyStyleController,
        }.get(args.controller, DifferentialIKController)
        controller = controller_class(
            solver_model, solver_data, reference, solver_tip_id,
            solver_points, solver_channel, solver_workspace,
            enforce_safety=args.constraint_mode != "off",
            proactive_safety=args.constraint_mode == "safe",
        )
        target = solver_data.site_xpos[solver_tip_id].copy()
        target += solver_channel.frame.rotation_world_from_channel[:, 0] * 1e-4
        controller.step(target, nominal_rotation, "ur_active")
        controller.step(target, nominal_rotation, "ur_locked")
        print("模型、mocap、两种自由度模式及微分IK检查通过。")
        return

    state = {
        "mode": "ur_active", "reset": False, "paused": False,
        "full_reset": False, "force_solve": True,
        "local_rotation": None, "traditional_rcm": False,
    }

    def key_callback(keycode):
        if keycode in (75, 107):  # K/k
            state["mode"] = (
                "ur_locked"
                if state["mode"] == "ur_active"
                else "ur_active"
            )
            state["force_solve"] = True
            mode_text = (
                "UR参与（全12自由度）"
                if state["mode"] == "ur_active"
                else "UR锁定（仅器械6自由度）"
            )
            print(f"模式切换：{mode_text}")
        elif keycode in (79, 111):  # O/o
            if args.controller == "nasal_qp":
                state["traditional_rcm"] = not state[
                    "traditional_rcm"
                ]
                differential.set_mode(
                    "rcm"
                    if state["traditional_rcm"]
                    else "cone"
                )
                print(
                    "约束场景切换：论文式可编程RCM QP"
                    if state["traditional_rcm"]
                    else "约束场景切换：经鼻圆台/球体速度屏障QP"
                )
            elif differential is None:
                print("传统RCM切换仅支持legacy/differential控制器")
            else:
                state["traditional_rcm"] = not state[
                    "traditional_rcm"
                ]
                differential.use_traditional_rcm = state[
                    "traditional_rcm"
                ]
                differential.rcm_last_target_position = None
                differential.rcm_last_target_rotation = None
                differential.rcm_best_task_metric = np.inf
                state["reset"] = True
                scene_text = (
                    "传统点式RCM（圆台/球体约束关闭）"
                    if state["traditional_rcm"]
                    else "圆台+球体区域约束"
                )
                print(f"约束场景切换：{scene_text}")
        elif keycode in (82, 114):
            state["reset"] = True
        elif keycode in (73, 105):  # I/i
            state["full_reset"] = True
        elif keycode in (88, 89, 90):  # X/Y/Z，局部轴正转
            axis = {88: 0, 89: 1, 90: 2}[keycode]
            state["local_rotation"] = (axis, np.deg2rad(2.0))
        elif keycode in (65, 83, 68):  # A/S/D，局部轴反转
            axis = {65: 0, 83: 1, 68: 2}[keycode]
            state["local_rotation"] = (axis, -np.deg2rad(2.0))
        elif keycode == 32:
            state["paused"] = not state["paused"]
            print("暂停IK" if state["paused"] else "继续IK")

    solver = None
    differential = None
    if args.controller == "slsqp":
        solver = LatestTargetSolver(
            solver_model, solver_data, reference, solver_tip_id, solver_points,
            solver_channel, solver_workspace,
        )
    elif args.controller == "differential":
        differential = DifferentialIKController(
            solver_model, solver_data, reference, solver_tip_id, solver_points,
            solver_channel, solver_workspace,
            enforce_safety=args.constraint_mode != "off",
            proactive_safety=args.constraint_mode == "safe",
        )
    elif args.controller == "nasal_qp":
        differential = SwitchableConeRCMController(
            solver_model, solver_data, reference, solver_tip_id, solver_points,
            solver_channel, solver_workspace,
            enforce_safety=True,
            proactive_safety=False,
        )
    else:
        differential = LegacyStyleController(
            solver_model, solver_data, reference, solver_tip_id, solver_points,
            solver_channel, solver_workspace,
            enforce_safety=args.constraint_mode != "off",
            proactive_safety=args.constraint_mode == "safe",
        )
    current_q = reference.copy()
    desired_q = reference.copy()
    sequence = 0
    applied_sequence = -1
    last_submit = 0.0
    last_status = 0.0
    anchor_mocap_position = data.mocap_pos[mocap_id].copy()
    anchor_mocap_rotation = nominal_rotation.copy()
    anchor_target_position = data.site_xpos[tip_id].copy()
    anchor_target_rotation = nominal_rotation.copy()
    last_target_position = anchor_target_position.copy()
    last_target_rotation = anchor_target_rotation.copy()
    filtered_target_position = anchor_target_position.copy()
    filtered_target_rotation = anchor_target_rotation.copy()
    last_mocap_position = data.mocap_pos[mocap_id].copy()
    last_mocap_quaternion = data.mocap_quat[mocap_id].copy()
    rotation_lock_position = None

    try:
        with viewer.launch_passive(
            model, data, key_callback=key_callback
        ) as handle:
            # 隐藏选中mocap时Viewer自动绘制的大型方框、球形阴影和扰动力。
            handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTOBJ] = 0
            handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTFORCE] = 0
            handle.opt.flags[mujoco.mjtVisFlag.mjVIS_SELECT] = 0
            handle.cam.lookat[:] = workspace.center_world_m
            handle.cam.distance = 0.20
            handle.cam.azimuth = 135
            handle.cam.elevation = -18
            print("双击mocap坐标架选中目标。")
            print("Ctrl+鼠标右键拖动位置；Ctrl+鼠标左键拖动姿态。")
            print(
                "按K：切换UR参与/UR锁定；R：目标对齐末端；"
                "O：切换区域/传统RCM约束；I：机器人完整复位；"
                "空格：暂停。"
            )
            print("X/Y/Z：绕mocap局部轴正转；A/S/D：对应局部轴反转。")
            if args.controller in ("legacy", "nasal_qp"):
                print("主从映射: 位置1:1，姿态1:1（旧版直接目标）")
            else:
                print(
                    f"主从比例: 平移={args.position_scale:g}, "
                    f"旋转={args.rotation_scale:g}"
                )
            print(f"控制器: {args.controller}")
            mode_text = {
                "off": "关闭（仅显示越界）",
                "contact": "接触约束（可碰壁，不可穿透）",
                "safe": "安全约束（1 mm提前回拉）",
            }[args.constraint_mode]
            print(f"约束模式: {mode_text}")
            while handle.is_running():
                if state["local_rotation"] is not None:
                    axis, angle = state["local_rotation"]
                    current_matrix = np.empty(9)
                    mujoco.mju_quat2Mat(
                        current_matrix, data.mocap_quat[mocap_id]
                    )
                    local_step = np.zeros(3)
                    local_step[axis] = angle
                    rotated = (
                        current_matrix.reshape(3, 3)
                        @ Rotation.from_rotvec(local_step).as_matrix()
                    )
                    mujoco.mju_mat2Quat(
                        data.mocap_quat[mocap_id], rotated.reshape(9)
                    )
                    last_mocap_quaternion = (
                        data.mocap_quat[mocap_id].copy()
                    )
                    state["local_rotation"] = None
                if state["full_reset"]:
                    current_q = reference.copy()
                    desired_q = reference.copy()
                    set_independent_q(model, data, current_q)
                    set_independent_q(
                        solver_model, solver_data, reference
                    )
                    if differential is not None:
                        if hasattr(differential, "reset_state"):
                            differential.reset_state(reference)
                        else:
                            differential.q = reference.copy()
                            differential.previous_task_metric = None
                            differential.stagnant_steps = 0
                            differential.ur_assist_steps = 0
                    state["reset"] = True
                    state["full_reset"] = False
                    print("机器人已恢复初始关节姿态")
                if state["reset"]:
                    set_independent_q(model, data, current_q)
                    if (
                        differential is not None
                        and hasattr(
                            differential,
                            "rcm_last_target_position",
                        )
                    ):
                        differential.rcm_last_target_position = None
                        differential.rcm_last_target_rotation = None
                        differential.rcm_best_task_metric = np.inf
                    data.mocap_pos[mocap_id] = data.site_xpos[tip_id].copy()
                    last_mocap_position = (
                        data.mocap_pos[mocap_id].copy()
                    )
                    rotation_lock_position = None
                    reset_rotation = (
                        data.site_xmat[tip_id].reshape(3, 3).copy()
                    )
                    mujoco.mju_mat2Quat(
                        data.mocap_quat[mocap_id],
                        reset_rotation.reshape(9),
                    )
                    last_mocap_quaternion = (
                        data.mocap_quat[mocap_id].copy()
                    )
                    mujoco.mj_forward(model, data)
                    anchor_mocap_position = data.mocap_pos[mocap_id].copy()
                    anchor_mocap_rotation = (
                        data.xmat[move_body_id].reshape(3, 3).copy()
                    )
                    anchor_target_position = data.site_xpos[tip_id].copy()
                    anchor_target_rotation = (
                        data.site_xmat[tip_id].reshape(3, 3).copy()
                    )
                    filtered_target_position = anchor_target_position.copy()
                    filtered_target_rotation = anchor_target_rotation.copy()
                    state["force_solve"] = True
                    state["reset"] = False
                    print("mocap目标已重置到当前末端")

                # MuJoCo鼠标旋转可能以点中的盒体位置为支点并连带改变
                # mocap_pos。主从姿态输入应绕动态零点原地旋转，因此
                # 旋转期间锁住坐标系原点，只接受mocap_quat变化。
                handle.perturb.localpos[:] = 0.0
                perturb_active = int(handle.perturb.active)
                rotating_mocap = bool(
                    perturb_active
                    & int(mujoco.mjtPertBit.mjPERT_ROTATE)
                )
                translating_mocap = bool(
                    perturb_active
                    & int(mujoco.mjtPertBit.mjPERT_TRANSLATE)
                )
                if rotating_mocap:
                    if rotation_lock_position is None:
                        rotation_lock_position = (
                            last_mocap_position.copy()
                        )
                    data.mocap_pos[mocap_id] = (
                        rotation_lock_position
                    )
                    last_mocap_quaternion = (
                        data.mocap_quat[mocap_id].copy()
                    )
                elif translating_mocap:
                    rotation_lock_position = None
                    last_mocap_position = (
                        data.mocap_pos[mocap_id].copy()
                    )
                    data.mocap_quat[mocap_id] = (
                        last_mocap_quaternion
                    )
                else:
                    # 选中/释放mocap不属于主端运动，拒绝Viewer因
                    # 命中点变化写回的任何位姿跳变。
                    rotation_lock_position = None
                    data.mocap_pos[mocap_id] = last_mocap_position
                    data.mocap_quat[mocap_id] = (
                        last_mocap_quaternion
                    )
                mujoco.mj_forward(model, data)
                mocap_position = data.mocap_pos[mocap_id].copy()
                mocap_rotation = data.xmat[move_body_id].reshape(3, 3).copy()
                if args.controller in ("legacy", "nasal_qp"):
                    raw_target_position = mocap_position.copy()
                    raw_target_rotation = (
                        anchor_target_rotation
                        if args.position_only
                        else mocap_rotation.copy()
                    )
                else:
                    raw_target_position = (
                        anchor_target_position
                        + args.position_scale
                        * (mocap_position - anchor_mocap_position)
                    )
                    if args.position_only:
                        raw_target_rotation = anchor_target_rotation
                    else:
                        relative_rotation = (
                            mocap_rotation @ anchor_mocap_rotation.T
                        )
                        scaled_rotvec = (
                            args.rotation_scale
                            * Rotation.from_matrix(
                                relative_rotation
                            ).as_rotvec()
                        )
                        raw_target_rotation = (
                            Rotation.from_rotvec(
                                scaled_rotvec
                            ).as_matrix() @ anchor_target_rotation
                        )
                if args.controller in ("legacy", "nasal_qp"):
                    filtered_target_position = raw_target_position.copy()
                    filtered_target_rotation = raw_target_rotation.copy()
                    target_position = raw_target_position.copy()
                    target_rotation = raw_target_rotation.copy()
                else:
                    position_filter_step = args.target_smoothing * (
                        raw_target_position - filtered_target_position
                    )
                    position_filter_norm = np.linalg.norm(
                        position_filter_step
                    )
                    maximum_target_translation = 0.0005
                    if position_filter_norm > maximum_target_translation:
                        position_filter_step *= (
                            maximum_target_translation
                            / position_filter_norm
                        )
                    filtered_target_position += position_filter_step
                    filter_rotation_error = (
                        raw_target_rotation @ filtered_target_rotation.T
                    )
                    filter_step = (
                        args.target_smoothing
                        * Rotation.from_matrix(
                            filter_rotation_error
                        ).as_rotvec()
                    )
                    filter_step_norm = np.linalg.norm(filter_step)
                    maximum_target_rotation = np.deg2rad(2.0)
                    if filter_step_norm > maximum_target_rotation:
                        filter_step *= (
                            maximum_target_rotation / filter_step_norm
                        )
                    filtered_target_rotation = (
                        Rotation.from_rotvec(filter_step).as_matrix()
                        @ filtered_target_rotation
                    )
                    target_position = filtered_target_position.copy()
                    target_rotation = filtered_target_rotation.copy()
                target_changed = (
                    np.linalg.norm(
                        target_position - last_target_position
                    ) > 1e-5
                    or np.linalg.norm(
                        target_rotation - last_target_rotation
                    ) > 1e-4
                )
                now = time.monotonic()
                if (
                    args.controller == "slsqp"
                    and
                    not state["paused"]
                    and (
                        target_changed
                        or sequence == 0
                        or state["force_solve"]
                    )
                    and now - last_submit >= 1.0 / args.solve_hz
                ):
                    sequence += 1
                    solver.submit(
                        target_position, target_rotation,
                        state["mode"], sequence,
                    )
                    last_target_position = target_position
                    last_target_rotation = target_rotation.copy()
                    last_submit = now
                    state["force_solve"] = False

                latest = solver.result() if solver is not None else None
                if latest is not None:
                    result_sequence, result_mode, result = latest
                    if result_sequence > applied_sequence:
                        applied_sequence = result_sequence
                        if result.success:
                            desired_q = result.q12.copy()
                        if now - last_status >= 0.5:
                            status = (
                                "可达"
                                if result.success
                                else "不可达，保持上一姿态"
                            )
                            print(
                                f"{result_mode} | {status} | "
                                f"位置误差={result.position_error_m*1000:.2f} mm | "
                                f"姿态误差="
                                f"{np.rad2deg(result.orientation_error_rad):.2f}° | "
                                f"最小余量={result.minimum_margin_m*1000:.2f} mm"
                            )
                            last_status = now
                elif (
                    differential is not None
                    and not state["paused"]
                ):
                    (
                        desired_q, position_error, orientation_error,
                        minimum_margin, lever_active, ur_assist,
                    ) = differential.step(
                        target_position, target_rotation, state["mode"],
                        q_current=current_q,
                    )
                    if now - last_status >= 0.5:
                        print(
                            f"{state['mode']} | differential | "
                            f"{'LEVER | ' if lever_active else ''}"
                            f"{'UR_ASSIST | ' if ur_assist else ''}"
                            f"位置误差={position_error*1000:.2f} mm | "
                            f"姿态误差={np.rad2deg(orientation_error):.2f}° | "
                            f"最小余量={minimum_margin*1000:.2f} mm"
                        )
                        last_status = now

                if differential is not None:
                    # 微分IK本身已经限制为小步，直接显示并作为下一帧状态。
                    current_q = desired_q.copy()
                else:
                    current_q += (
                        args.joint_smoothing * (desired_q - current_q)
                    )
                set_independent_q(model, data, current_q)
                handle.user_scn.ngeom = 0
                visible_points = interactive_detection_points(
                    model, data, bottom_id, top_id, origin_ratio,
                    channel.frame.origin_world_m,
                    channel.frame.rotation_world_from_channel[:, 2],
                )[:-1]
                if state["traditional_rcm"]:
                    add_geom(
                        handle.user_scn,
                        mujoco.mjtGeom.mjGEOM_SPHERE,
                        [0.003, 0.0, 0.0],
                        channel.frame.origin_world_m,
                        np.eye(3),
                        [1.0, 0.15, 0.15, 0.95],
                    )
                    rcm_inside = (
                        differential.rcm_axis_error_m()
                        <= differential.rcm_tolerance_m + 1e-12
                    )
                    inside_allowed_region = np.full(
                        len(visible_points), rcm_inside, dtype=bool
                    )
                else:
                    draw_c4(handle.user_scn, channel, workspace)
                    inside_allowed_region = (
                        open_cone_sphere_margins(
                            visible_points, channel, workspace
                        ) >= -1e-9
                    )
                for point, inside in zip(
                    visible_points, inside_allowed_region
                ):
                    add_geom(
                        handle.user_scn,
                        mujoco.mjtGeom.mjGEOM_SPHERE,
                        [0.0012, 0.0, 0.0], point, np.eye(3),
                        (
                            [0.1, 1.0, 0.2, 0.9]
                            if inside
                            else [1.0, 0.1, 0.1, 0.9]
                        ),
                    )
                actual_tip_position = data.site_xpos[tip_id].copy()
                actual_tip_rotation = (
                    data.site_xmat[tip_id].reshape(3, 3).copy()
                )
                # mocap本体已经显示黄色球和RGB坐标轴；这里只额外显示
                # 实际末端坐标轴，便于直接比较二者位姿。
                draw_coordinate_frame(
                    handle.user_scn,
                    actual_tip_position, actual_tip_rotation,
                    length=0.008, radius=0.00038, alpha=1.0,
                )
                # Viewer默认使用鼠标点中的局部位置作为旋转支点。直接将
                # perturb支点设为body原点，不与Viewer争抢mocap_pos。
                handle.perturb.localpos[:] = 0.0
                # Viewer可能在选中对象时重新打开选择/perturb标记；
                # 每帧关闭半透明红色方块、支点球和扰动力可视化。
                handle.opt.flags[mujoco.mjtVisFlag.mjVIS_SELECT] = 0
                handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTOBJ] = 0
                handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTFORCE] = 0
                handle.sync()
                time.sleep(0.01)
    finally:
        if solver is not None:
            solver.stop()


if __name__ == "__main__":
    main()
