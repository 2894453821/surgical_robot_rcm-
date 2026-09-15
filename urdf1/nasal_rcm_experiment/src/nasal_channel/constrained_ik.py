"""基于MuJoCo正运动学的12自由度圆台-椭球约束逆运动学。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import mujoco
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from .dof_mapping import MUJOCO_JOINT_NAMES, expand_12_to_14


@dataclass
class IKResult:
    success: bool
    message: str
    q12: np.ndarray
    position_error_m: float
    orientation_error_rad: float
    minimum_margin_m: float
    iterations: int
    evaluations: int


def set_independent_q(model, data, q12):
    """设置12维独立状态，同时显式满足两组关节耦合。"""
    q14 = expand_12_to_14(q12)
    for name, value in zip(MUJOCO_JOINT_NAMES, q14):
        joint_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, name
        )
        if joint_id == -1:
            raise RuntimeError(f"模型缺少关节: {name}")
        data.qpos[model.jnt_qposadr[joint_id]] = value
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)


def independent_bounds(model):
    """从14个关节限位构造12个独立变量的上下界。"""
    limits = {}
    for name in MUJOCO_JOINT_NAMES:
        joint_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, name
        )
        if not model.jnt_limited[joint_id]:
            limits[name] = (-np.inf, np.inf)
        else:
            limits[name] = tuple(model.jnt_range[joint_id])

    result = [limits[name] for name in MUJOCO_JOINT_NAMES[:8]]
    result.append((
        max(limits["sg1"][0], limits["sg3"][0]),
        min(limits["sg1"][1], limits["sg3"][1]),
    ))
    result.append((
        max(limits["sg2"][0], limits["sg4"][0]),
        min(limits["sg2"][1], limits["sg4"][1]),
    ))
    result.extend((limits["sg5"], limits["sg6"]))
    return result


def scene_margins(points_world, channel, workspace):
    """返回检测点到圆台或收缩椭球可行域边界的有符号近似距离。"""
    local = np.atleast_2d(channel.frame.world_to_channel(points_world))
    z = local[:, 2]
    z_clipped = np.clip(z, 0.0, channel.length_m)
    radius = channel.entrance_radius_m + z_clipped / channel.length_m * (
        channel.deep_radius_m - channel.entrance_radius_m
    )
    radial = np.linalg.norm(local[:, :2], axis=1)
    radial_margin = radius - radial - channel.required_radius_m
    cone_margin = np.minimum.reduce(
        (radial_margin, z, channel.length_m - z)
    )

    effective_axes = workspace.semi_axes_m - channel.required_radius_m
    if np.any(effective_axes <= 0.0):
        raise ValueError("椭球半轴无法容纳器械半径和安全距离")
    normalized = np.sqrt(np.sum(
        ((local - workspace.center_local_m) / effective_axes) ** 2,
        axis=1,
    ))
    ellipsoid_margin = (1.0 - normalized) * np.min(effective_axes)
    return np.maximum(cone_margin, ellipsoid_margin)


def solve_constrained_ik(
    model,
    data,
    q12_initial,
    target_position_world,
    target_rotation_world,
    tip_site_id,
    detection_points_fn: Callable[[], np.ndarray],
    channel,
    workspace,
    position_scale_m=0.001,
    orientation_scale_rad=np.deg2rad(2.0),
    regularization=1e-3,
    max_iterations=250,
    active_mask=None,
    locked_q12=None,
):
    """使用SLSQP求解带关节限位和通道硬约束的末端位姿。"""
    q0 = np.asarray(q12_initial, dtype=float)
    target_position = np.asarray(target_position_world, dtype=float)
    target_rotation = np.asarray(target_rotation_world, dtype=float)
    if q0.shape != (12,):
        raise ValueError("q12_initial必须是12维")
    if active_mask is None:
        active = np.ones(12, dtype=bool)
    else:
        active = np.asarray(active_mask, dtype=bool)
        if active.shape != (12,):
            raise ValueError("active_mask必须是12维")
    if locked_q12 is None:
        locked = q0.copy()
    else:
        locked = np.asarray(locked_q12, dtype=float)
        if locked.shape != (12,):
            raise ValueError("locked_q12必须是12维")
    all_bounds = independent_bounds(model)
    active_indices = np.flatnonzero(active)

    def expand_active(x):
        q12 = locked.copy()
        q12[active_indices] = x
        return q12

    evaluations = 0

    def state(q12):
        set_independent_q(model, data, q12)
        position = data.site_xpos[tip_site_id].copy()
        rotation = data.site_xmat[tip_site_id].reshape(3, 3).copy()
        position_error = target_position - position
        orientation_error = Rotation.from_matrix(
            target_rotation @ rotation.T
        ).as_rotvec()
        return position_error, orientation_error

    def objective_active(x):
        nonlocal evaluations
        evaluations += 1
        q12 = expand_active(x)
        position_error, orientation_error = state(q12)
        return float(
            np.dot(position_error, position_error) / position_scale_m**2
            + np.dot(orientation_error, orientation_error)
            / orientation_scale_rad**2
            + regularization * np.dot(q12 - q0, q12 - q0)
        )

    def constraints_active(x):
        q12 = expand_active(x)
        set_independent_q(model, data, q12)
        return scene_margins(
            detection_points_fn(), channel, workspace
        )

    if active_indices.size:
        optimization = minimize(
            objective_active,
            q0[active_indices],
            method="SLSQP",
            bounds=[all_bounds[index] for index in active_indices],
            constraints={"type": "ineq", "fun": constraints_active},
            options={
                "maxiter": max_iterations,
                "ftol": 1e-10,
                "disp": False,
            },
        )
        q_solution = expand_active(optimization.x)
        message = str(optimization.message)
        iterations = int(optimization.nit)
    else:
        q_solution = locked.copy()
        message = "No active degrees of freedom"
        iterations = 0
    position_error, orientation_error = state(q_solution)
    margins = constraints_active(q_solution[active_indices])
    return IKResult(
        # SLSQP可能在非光滑的“圆台∪椭球”交界处达到迭代上限，
        # 最终是否有效应由任务误差和硬约束本身判定。
        success=bool(
            np.linalg.norm(position_error) <= position_scale_m
            and np.linalg.norm(orientation_error) <= orientation_scale_rad
            and np.min(margins) >= -1e-8
        ),
        message=message,
        q12=q_solution,
        position_error_m=float(np.linalg.norm(position_error)),
        orientation_error_rad=float(np.linalg.norm(orientation_error)),
        minimum_margin_m=float(np.min(margins)),
        iterations=iterations,
        evaluations=evaluations,
    )
