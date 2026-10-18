#!/usr/bin/env python3
"""Velocity-level programmable RCM controller for the left AUBO arm."""

from __future__ import annotations

from dataclasses import dataclass
import warnings

import mujoco
import numpy as np
from scipy.optimize import minimize, OptimizeResult
from scipy.spatial.transform import Rotation
from continuum_state import BENDING_GROUPS


INDEPENDENT_JOINTS = (
    "left_j1",
    "left_j2",
    "left_j3",
    "left_j4",
    "left_j5",
    "left_j6",
    "left_ee_line",
    "left_ee_xz",
    "left_ee_sg1",
    "left_ee_sg2",
    "left_ee_sg7",
    "left_ee_sg8",
)

ACTUATORS = (
    "left_act_j1",
    "left_act_j2",
    "left_act_j3",
    "left_act_j4",
    "left_act_j5",
    "left_act_j6",
    "left_ee_line",
    "left_ee_xz",
    "left_ee_seg1_odd",
    "left_ee_seg1_even",
    "left_ee_seg2_odd",
    "left_ee_seg2_even",
)

# Each command is an incremental position target, not a velocity sent directly
# to hardware.  Values correspond to a 100 Hz controller update.


STEP_LIMITS = np.array([
    0.006, 0.008, 0.006, 0.008, 0.008, 0.008,
    0.00045, 0.008, 0.012, 0.012, 0.012, 0.012,
])



MU_STEP_LIMIT = 0.035
MAX_RCM_CORRECTION_STEP_M = 0.00030
RCM_RECOVERY_THRESHOLD_M = 0.00030

# Level-3 redundancy allocation weights.  RCM and tip tracking are resolved
# before these weights are considered, so they cannot trade away either
# higher-priority task.  The larger AUBO weights make the distal continuum
# absorb tip-pose corrections whenever the constrained Jacobian has a genuine
# choice, without rewarding gratuitous bending.
REDUNDANCY_WEIGHTS = np.array([
    4.0, 4.0, 4.0, 4.0, 4.0, 4.0,
    4.0, 4.0,
    1.0, 1.0, 1.0, 1.0,
    0.25,
])
# Match the damping of the previously validated controller at level 2.  The
# level-3 equality preserves its resulting Cartesian step exactly, so this
# damping controls transient aggressiveness without defeating allocation.
TRACKING_REGULARIZATION = 3e-3
POSTURE_REGULARIZATION = 2e-4
CONTROLLER_MODES = ("baseline", "coordinated")


@dataclass(frozen=True)
class RCMControlResult:
    q_target: np.ndarray
    mu: float
    rcm_error_m: float
    position_error_m: float
    orientation_error_rad: float
    success: bool
    message: str


def object_id(model: mujoco.MjModel, object_type, name: str) -> int:
    result = mujoco.mj_name2id(model, object_type, name)
    if result < 0:
        raise RuntimeError(f"模型缺少对象: {name}")
    return result


def allocate_redundancy(weights, smoothing, scales, previous, drift, ranges,
                        matrix, rhs, lower, upper, feasible):
    """Solve allocation in normalized coordinates with independent equalities.

    Orthonormal rows handle redundant constraints at straight configurations.
    The level-2 Cartesian solution remains the checked fallback.
    """
    posture = np.r_[scales[:-1] / ranges, 0.0]
    hessian = weights + smoothing + POSTURE_REGULARIZATION * posture ** 2
    gradient = -smoothing * previous / scales
    gradient[:-1] += POSTURE_REGULARIZATION * posture[:-1] * drift / ranges
    a = matrix * scales
    row_norm = np.maximum(np.linalg.norm(a, axis=1), 1e-14)
    a, b = a / row_norm[:, None], rhs / row_norm
    u, singular, vt = np.linalg.svd(a, full_matrices=False)
    rank = int(np.sum(singular > singular[0] * 1e-10)) if singular[0] else 0
    constraints = vt[:rank]
    target = (u[:, :rank].T @ b) / singular[:rank]
    inverse_h = 1.0 / hessian
    unconstrained = -inverse_h * gradient
    if rank:
        schur = (constraints * inverse_h) @ constraints.T
        unconstrained += inverse_h * (constraints.T @ np.linalg.solve(
            schur, target - constraints @ unconstrained))
    lo, hi = lower / scales, upper / scales
    if np.all(unconstrained >= lo) and np.all(unconstrained <= hi):
        result = OptimizeResult(x=unconstrained, success=True, message="analytic allocation")
    else:
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Values in x were outside bounds", category=RuntimeWarning)
            result = minimize(
                lambda z: float(0.5 * np.dot(hessian * z, z) + np.dot(gradient, z)),
                np.clip(feasible / scales, lo, hi),
                jac=lambda z: hessian * z + gradient,
                method="SLSQP", bounds=list(zip(lo, hi)),
                constraints=({"type": "eq", "fun": lambda z: constraints @ z - target,
                              "jac": lambda z: constraints},) if rank else (),
                options={"maxiter": 60, "ftol": 1e-11, "disp": False},
            )
    result.x = result.x * scales
    return result


class LeftRCMController:
    """Coordinate the left AUBO and surgical tip around one fixed RCM point."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        left_config: dict,
        controller_mode: str = "coordinated",
        side: str = "left",
    ) -> None:
        if controller_mode not in CONTROLLER_MODES:
            raise ValueError(
                f"未知RCM控制器模式: {controller_mode}; "
                f"可选值为 {CONTROLLER_MODES}"
            )
        self.model = model
        self.data = data
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        self.side = side
        self.controller_mode = controller_mode
        self.allocation_weights = REDUNDANCY_WEIGHTS.copy()
        self.allocation_smoothing = 0.0
        self.orientation_tracking_gain = 0.16
        self.position_tracking_gain = 0.28
        self.rcm_tracking_gain = 0.85
        self.maximum_orientation_step_rad = np.deg2rad(1.5)
        self.rcm_point = np.asarray(left_config["point_world_m"], dtype=float)
        self.mu = float(left_config["shaft_interpolation_mu"])
        self.tolerance_m = 0.0002

        joint_names = tuple(
            name.replace("left_", f"{side}_") for name in INDEPENDENT_JOINTS)
        actuator_names = tuple(
            name.replace("left_", f"{side}_") for name in ACTUATORS)
        self.joint_ids = np.array([
            object_id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in joint_names
        ])
        self.qpos_addresses = model.jnt_qposadr[self.joint_ids].copy()
        self.dof_addresses = model.jnt_dofadr[self.joint_ids].copy()
        self.actuator_ids = np.array([
            object_id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in actuator_names
        ])

        self.tip_id = object_id(
            model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_ee_ee_site"
        )
        self.bottom_id = object_id(
            model,
            mujoco.mjtObj.mjOBJ_SITE,
            left_config["shaft_bottom_site"],
        )
        self.top_id = object_id(
            model,
            mujoco.mjtObj.mjOBJ_SITE,
            left_config["shaft_top_site"],
        )

        self.velocity_map = np.zeros((model.nv, len(INDEPENDENT_JOINTS)))
        for column, dof_address in enumerate(self.dof_addresses):
            self.velocity_map[dof_address, column] = 1.0
        # Include every constrained follower in the reduced Jacobian.
        for column, (_, indices) in enumerate(BENDING_GROUPS, start=8):
            for index in indices[1:]:
                follower_id = object_id(
                    model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_ee_sg{index}"
                )
                self.velocity_map[model.jnt_dofadr[follower_id], column] = 1.0

        self.bounds = np.column_stack((
            model.jnt_range[self.joint_ids, 0],
            model.jnt_range[self.joint_ids, 1],
        ))
        self.reference_q = self.read_q()
        self.previous_step = np.zeros(len(INDEPENDENT_JOINTS) + 1)

        self.jac_tip_position = np.zeros((3, model.nv))
        self.jac_tip_rotation = np.zeros((3, model.nv))
        self.jac_bottom = np.zeros((3, model.nv))
        self.jac_top = np.zeros((3, model.nv))
        self.unused_rotation = np.zeros((3, model.nv))

    def read_q(self) -> np.ndarray:
        return self.data.qpos[self.qpos_addresses].copy()

    def prefer_master_motion(self, translation_m: np.ndarray, rotation_rad: np.ndarray) -> None:
        """Smoothly bias redundant motion according to the operator's input.

        This affects only level 3: RCM and achieved tip pose retain priority.
        """
        linear = np.linalg.norm(translation_m) / 0.002
        angular = np.linalg.norm(rotation_rad) / np.deg2rad(5.0)
        if linear + angular < 1e-6:
            return
        fraction = angular / (linear + angular)
        translation_weights = np.array([4.] * 6 + [0.5, 4., 6., 6., 6., 6., 0.25])
        wrist_weights = np.array([8.] * 6 + [2., 0.5, 2., 2., 0.5, 0.5, 0.25])
        desired = (1 - fraction) * translation_weights + fraction * wrist_weights
        self.allocation_weights += 0.15 * (desired - self.allocation_weights)

    def write_actuator_targets(self, q_target: np.ndarray) -> None:
        self.data.ctrl[self.actuator_ids] = np.asarray(q_target, dtype=float)

    def current_tip_pose(self) -> tuple[np.ndarray, np.ndarray]:
        return (
            self.data.site_xpos[self.tip_id].copy(),
            self.data.site_xmat[self.tip_id].reshape(3, 3).copy(),
        )

    def shaft_state(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        bottom = self.data.site_xpos[self.bottom_id].copy()
        top = self.data.site_xpos[self.top_id].copy()
        return bottom, top, top - bottom

    def axis_error_vector(self) -> np.ndarray:
        bottom, _, segment = self.shaft_state()
        unit = segment / np.linalg.norm(segment)
        offset = self.rcm_point - bottom
        return offset - unit * np.dot(offset, unit)

    def programmable_error_vector(self) -> np.ndarray:
        bottom, _, segment = self.shaft_state()
        return bottom + self.mu * segment - self.rcm_point

    def solve(
        self,
        target_position: np.ndarray,
        target_rotation: np.ndarray,
    ) -> RCMControlResult:
        q = self.read_q()
        # mu is an auxiliary geometric coordinate, not an actuated state.  In
        # a dynamic simulation the position actuators lag their commands, so
        # recover mu from the *actual* shaft pose every control cycle instead
        # of integrating it open-loop from the previous optimizer result.
        actual_bottom, _, actual_segment = self.shaft_state()
        segment_squared = float(np.dot(actual_segment, actual_segment))
        self.mu = float(np.clip(
            np.dot(self.rcm_point - actual_bottom, actual_segment)
            / segment_squared,
            0.0,
            1.0,
        ))
        current_position, current_rotation = self.current_tip_pose()
        position_error = np.asarray(target_position) - current_position
        orientation_error = Rotation.from_matrix(
            np.asarray(target_rotation) @ current_rotation.T
        ).as_rotvec()

        desired_position_step = self.position_tracking_gain * position_error
        position_norm = float(np.linalg.norm(desired_position_step))
        if position_norm > 0.0008:
            desired_position_step *= 0.0008 / position_norm
        desired_orientation_step = self.orientation_tracking_gain * orientation_error
        orientation_norm = float(np.linalg.norm(desired_orientation_step))
        maximum_orientation_step = self.maximum_orientation_step_rad
        if orientation_norm > maximum_orientation_step:
            desired_orientation_step *= maximum_orientation_step / orientation_norm

        mujoco.mj_jacSite(
            self.model,
            self.data,
            self.jac_tip_position,
            self.jac_tip_rotation,
            self.tip_id,
        )
        mujoco.mj_jacSite(
            self.model,
            self.data,
            self.jac_bottom,
            self.unused_rotation,
            self.bottom_id,
        )
        mujoco.mj_jacSite(
            self.model,
            self.data,
            self.jac_top,
            self.unused_rotation,
            self.top_id,
        )

        j_tip = np.vstack((
            self.jac_tip_position @ self.velocity_map,
            self.jac_tip_rotation @ self.velocity_map,
        ))
        j_bottom = self.jac_bottom @ self.velocity_map
        j_top = self.jac_top @ self.velocity_map
        bottom, _, segment = self.shaft_state()
        rcm_error = bottom + self.mu * segment - self.rcm_point
        j_rcm_q = j_bottom + self.mu * (j_top - j_bottom)
        j_rcm = np.column_stack((j_rcm_q, segment))

        task_scale = np.array([
            0.001, 0.001, 0.001,
            np.deg2rad(2.0), np.deg2rad(2.0), np.deg2rad(2.0),
        ])
        task_matrix = np.zeros((6, len(INDEPENDENT_JOINTS) + 1))
        task_matrix[:, :-1] = j_tip / task_scale[:, None]
        task_rhs = np.concatenate((
            desired_position_step,
            desired_orientation_step,
        )) / task_scale

        lower_q = np.maximum(
            -STEP_LIMITS,
            self.bounds[:, 0] - q,
        )
        upper_q = np.minimum(
            STEP_LIMITS,
            self.bounds[:, 1] - q,
        )
        lower = np.concatenate((
            lower_q,
            [max(-MU_STEP_LIMIT, -self.mu)],
        ))
        upper = np.concatenate((
            upper_q,
            [min(MU_STEP_LIMIT, 1.0 - self.mu)],
        ))
        step_scales = np.concatenate((STEP_LIMITS, [MU_STEP_LIMIT]))
        joint_ranges = np.maximum(
            self.bounds[:, 1] - self.bounds[:, 0], 1e-6
        )
        reference_drift = (q - self.reference_q) / joint_ranges

        # Level 2: after the hard RCM equality below, find the best achievable
        # Cartesian tip step.  Baseline mode retains the original reference-
        # posture drift term exactly; coordinated mode defers actuator
        # preference to the level-3 redundancy allocator.
        def tracking_objective(step: np.ndarray) -> float:
            task_residual = task_matrix @ step - task_rhs
            normalized_step = step / step_scales
            value = (
                0.5 * np.dot(task_residual, task_residual)
                + 0.5 * TRACKING_REGULARIZATION
                * np.dot(normalized_step, normalized_step)
            )
            if self.controller_mode == "baseline":
                value += 0.0005 * np.dot(reference_drift, step[:-1])
            return float(value)

        def tracking_jacobian(step: np.ndarray) -> np.ndarray:
            gradient = task_matrix.T @ (task_matrix @ step - task_rhs)
            gradient += (
                TRACKING_REGULARIZATION * step
                / (step_scales * step_scales)
            )
            if self.controller_mode == "baseline":
                gradient[:-1] += 0.0005 * reference_drift
            return gradient

        equality_rhs = -self.rcm_tracking_gain * rcm_error
        correction_norm = float(np.linalg.norm(equality_rhs))
        if correction_norm > MAX_RCM_CORRECTION_STEP_M:
            equality_rhs *= MAX_RCM_CORRECTION_STEP_M / correction_norm
        # Once the shaft has left the normal tolerance neighborhood, suspend
        # tip tracking temporarily and use all redundancy for RCM recovery.
        if np.linalg.norm(rcm_error) > RCM_RECOVERY_THRESHOLD_M:
            task_rhs.fill(0.0)
        rcm_constraint = {
            "type": "eq",
            "fun": lambda step: j_rcm @ step - equality_rhs,
            "jac": lambda step: j_rcm,
        }
        initial = np.clip(self.previous_step, lower, upper)
        with warnings.catch_warnings():
            warnings.filterwarnings(
                "ignore",
                message="Values in x were outside bounds",
                category=RuntimeWarning,
            )
            tracking_optimization = minimize(
                tracking_objective,
                initial,
                jac=tracking_jacobian,
                method="SLSQP",
                bounds=list(zip(lower, upper)),
                constraints=(rcm_constraint,),
                options={"maxiter": 45, "ftol": 1e-11, "disp": False},
            )

        tracking_success = bool(
            tracking_optimization.success
            and np.all(np.isfinite(tracking_optimization.x))
            and np.linalg.norm(
                j_rcm @ tracking_optimization.x - equality_rhs
            ) < 2e-7
        )
        if tracking_success:
            tracking_step = tracking_optimization.x

            # Preserve the original single-stage controller as a separately
            # selectable and numerically reproducible baseline.
            if self.controller_mode == "baseline":
                step = tracking_step
                self.previous_step = step.copy()
                self.mu = float(np.clip(
                    self.mu + step[-1], 0.0, 1.0
                ))
                q_target = np.clip(
                    q + step[:-1], self.bounds[:, 0], self.bounds[:, 1]
                )
                return RCMControlResult(
                    q_target=q_target,
                    mu=self.mu,
                    rcm_error_m=float(np.linalg.norm(
                        self.axis_error_vector()
                    )),
                    position_error_m=float(np.linalg.norm(position_error)),
                    orientation_error_rad=float(np.linalg.norm(
                        orientation_error
                    )),
                    success=True,
                    message="ok",
                )

            achieved_task_step = task_matrix @ tracking_step

            # Level 3: preserve the exact level-2 Cartesian result and move
            # only inside the joint-space redundancy that remains.  Higher
            # AUBO weights favor the four independent continuum bending
            # coordinates, while a small posture term prevents accumulated
            # drift toward joint limits.
            allocation_optimization = allocate_redundancy(
                self.allocation_weights, self.allocation_smoothing, step_scales,
                self.previous_step, q - self.reference_q, joint_ranges,
                np.vstack((j_rcm, task_matrix)),
                np.r_[equality_rhs, achieved_task_step], lower, upper, tracking_step,
            )

            allocation_success = bool(
                allocation_optimization.success
                and np.all(np.isfinite(allocation_optimization.x))
                and np.all(allocation_optimization.x >= lower - 1e-10)
                and np.all(allocation_optimization.x <= upper + 1e-10)
                and np.linalg.norm(
                    j_rcm @ allocation_optimization.x - equality_rhs
                ) < 2e-7
                and np.linalg.norm(
                    task_matrix @ allocation_optimization.x
                    - achieved_task_step
                ) < 2e-7
            )
            if allocation_success:
                step = allocation_optimization.x
                message = "ok"
            else:
                # Level 3 is optional: the level-2 solution already satisfies
                # the hard RCM constraint and preserves the best tip tracking.
                step = tracking_step
                message = (
                    "ok (redundancy allocation fallback: "
                    f"{allocation_optimization.message})"
                )

            success = True
            self.previous_step = step.copy()
            self.mu = float(np.clip(self.mu + step[-1], 0.0, 1.0))
            q_target = np.clip(q + step[:-1], self.bounds[:, 0], self.bounds[:, 1])
        else:
            # Holding the current position is safer than emitting a target that
            # does not satisfy the fixed RCM equality.
            step = np.zeros(len(INDEPENDENT_JOINTS) + 1)
            self.previous_step.fill(0.0)
            q_target = q
            success = False
            message = str(tracking_optimization.message)

        return RCMControlResult(
            q_target=q_target,
            mu=self.mu,
            rcm_error_m=float(np.linalg.norm(self.axis_error_vector())),
            position_error_m=float(np.linalg.norm(position_error)),
            orientation_error_rad=float(np.linalg.norm(orientation_error)),
            success=success,
            message=message,
        )
