"""Damped least-squares Cartesian servo for the offline dual-arm MuJoCo twin."""

from __future__ import annotations

import math

import mujoco
import numpy as np


class TaskSpaceServo:
    """Map two mocap target poses into safe joint-position requests.

    This is a velocity-level task-space servo for initial teleoperation
    validation.  It deliberately produces joint targets for the existing
    position controller, leaving the simulation safety supervisor in charge of
    final speed, acceleration, contact, and keep-out enforcement.
    """

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, config: dict) -> None:
        self.model = model
        self.data = data
        self.position_gain = float(config["position_gain"])
        self.orientation_gain = float(config["orientation_gain"])
        self.max_linear_speed = float(config["max_linear_speed_m_s"])
        self.max_angular_speed = float(config["max_angular_speed_rad_s"])
        self.damping = float(config["damped_least_squares_lambda"])
        self.max_joint_speed = float(config["max_joint_speed_rad_s"])
        self.qpos_addresses = np.asarray(
            [model.jnt_qposadr[model.actuator_trnid[index, 0]] for index in range(model.nu)], dtype=int
        )
        self.dof_addresses = np.asarray(
            [model.jnt_dofadr[model.actuator_trnid[index, 0]] for index in range(model.nu)], dtype=int
        )
        self.joint_ranges = np.asarray(
            [model.jnt_range[model.actuator_trnid[index, 0]] for index in range(model.nu)], dtype=float
        )
        self.tcp_sites = {
            side: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")
            for side in ("left", "right")
        }
        self.target_mocap_ids = {}
        for side in ("left", "right"):
            body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_target")
            if body_id < 0 or self.tcp_sites[side] < 0:
                raise RuntimeError(f"Task-space servo is missing {side} target or TCP")
            self.target_mocap_ids[side] = model.body_mocapid[body_id]
        self.commanded_targets = self.data.qpos[self.qpos_addresses].copy()
        self.capture_targets()

    @staticmethod
    def _cap_norm(vector: np.ndarray, maximum: float) -> np.ndarray:
        norm = np.linalg.norm(vector)
        return vector if norm <= maximum or norm == 0 else vector * (maximum / norm)

    def _site_quat(self, site_id: int) -> np.ndarray:
        quaternion = np.empty(4)
        mujoco.mju_mat2Quat(quaternion, self.data.site_xmat[site_id])
        return quaternion

    @staticmethod
    def _orientation_error_world(target_quat: np.ndarray, current_quat: np.ndarray) -> np.ndarray:
        """Return the target-current rotation vector in the world frame.

        ``mju_subQuat`` returns the incremental rotation on the *right* of the
        current quaternion (``current * delta = target``), hence the vector is
        expressed in the TCP's local frame. ``mj_jacSite`` rotational rows map
        joint rates to a world-frame angular velocity, so this conversion is
        essential before applying the rotational Jacobian.
        """
        local_error = np.zeros(3)
        mujoco.mju_subQuat(local_error, target_quat, current_quat)
        world_error = np.empty(3)
        mujoco.mju_rotVecQuat(world_error, local_error, current_quat)
        return world_error

    @staticmethod
    def _quat_from_rpy(rpy_rad: np.ndarray) -> np.ndarray:
        """Return MuJoCo's ``[w, x, y, z]`` quaternion for world-frame R/P/Y."""
        roll, pitch, yaw = rpy_rad
        cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
        cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
        cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
        return np.array(
            [
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ]
        )

    @staticmethod
    def _rpy_from_quat(quaternion: np.ndarray) -> np.ndarray:
        """Return world-frame roll, pitch, yaw (rad) from ``[w, x, y, z]``."""
        w, x, y, z = quaternion
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        pitch = math.asin(float(np.clip(2.0 * (w * y - z * x), -1.0, 1.0)))
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return np.array([roll, pitch, yaw])

    def capture_targets(self) -> None:
        """Place each virtual target on the present TCP pose."""
        for side, site_id in self.tcp_sites.items():
            mocap_id = self.target_mocap_ids[side]
            self.data.mocap_pos[mocap_id] = self.data.site_xpos[site_id]
            self.data.mocap_quat[mocap_id] = self._site_quat(site_id)
        self.sync_to_current()

    def sync_to_current(self) -> None:
        """Restart target integration from the current simulated joint pose."""
        self.commanded_targets = self.data.qpos[self.qpos_addresses].copy()

    def target_positions(self) -> dict[str, np.ndarray]:
        return {side: self.data.mocap_pos[mocap_id].copy() for side, mocap_id in self.target_mocap_ids.items()}

    def target_orientations_deg(self) -> dict[str, np.ndarray]:
        """Return target orientations as editable world-frame R/P/Y angles."""
        return {
            side: np.rad2deg(self._rpy_from_quat(self.data.mocap_quat[mocap_id]))
            for side, mocap_id in self.target_mocap_ids.items()
        }

    def target_rotation_matrices(self) -> dict[str, np.ndarray]:
        """返回左右 TCP 当前目标的世界坐标系 3×3 旋转矩阵。"""
        rotations: dict[str, np.ndarray] = {}
        for side, mocap_id in self.target_mocap_ids.items():
            matrix = np.empty(9)
            mujoco.mju_quat2Mat(matrix, self.data.mocap_quat[mocap_id])
            rotations[side] = matrix.reshape(3, 3).copy()
        return rotations

    def set_target_pose_matrix(
        self, side: str, position_m: np.ndarray, rotation_matrix: np.ndarray
    ) -> None:
        """用世界坐标系位置和旋转矩阵一次更新某一侧的 6D TCP 目标。"""
        if side not in self.target_mocap_ids:
            raise ValueError(f"未知机械臂侧别：{side}")
        position = np.asarray(position_m, dtype=float)
        rotation = np.asarray(rotation_matrix, dtype=float)
        if position.shape != (3,) or rotation.shape != (3, 3):
            raise ValueError("TCP 目标必须是 3 维位置和 3×3 旋转矩阵")
        mocap_id = self.target_mocap_ids[side]
        quaternion = np.empty(4)
        mujoco.mju_mat2Quat(quaternion, rotation.reshape(9))
        self.data.mocap_pos[mocap_id] = position
        self.data.mocap_quat[mocap_id] = quaternion

    def set_target_component(self, side: str, axis_index: int, value: float) -> None:
        self.data.mocap_pos[self.target_mocap_ids[side], axis_index] = value

    def set_target_orientation_component(self, side: str, axis_index: int, value_deg: float) -> None:
        """Set one world-frame R/P/Y target component in degrees.

        Euler angles are used only by the GUI. The controller computes its
        orientation error from quaternions, so the servo itself remains smooth.
        """
        mocap_id = self.target_mocap_ids[side]
        rpy = self._rpy_from_quat(self.data.mocap_quat[mocap_id])
        rpy[axis_index] = math.radians(value_deg)
        self.data.mocap_quat[mocap_id] = self._quat_from_rpy(rpy)

    def joint_targets(self, dt: float) -> np.ndarray:
        targets = self.commanded_targets.copy()
        for side_index, side in enumerate(("left", "right")):
            indices = np.arange(side_index * 6, side_index * 6 + 6)
            site_id = self.tcp_sites[side]
            mocap_id = self.target_mocap_ids[side]
            position_error = self.data.mocap_pos[mocap_id] - self.data.site_xpos[site_id]
            current_quat = self._site_quat(site_id)
            orientation_error = self._orientation_error_world(self.data.mocap_quat[mocap_id], current_quat)
            cartesian_velocity = np.concatenate((
                self._cap_norm(self.position_gain * position_error, self.max_linear_speed),
                self._cap_norm(self.orientation_gain * orientation_error, self.max_angular_speed),
            ))
            jacobian_position = np.zeros((3, self.model.nv))
            jacobian_rotation = np.zeros((3, self.model.nv))
            mujoco.mj_jacSite(self.model, self.data, jacobian_position, jacobian_rotation, site_id)
            jacobian = np.vstack((jacobian_position[:, self.dof_addresses[indices]], jacobian_rotation[:, self.dof_addresses[indices]]))
            inverse = jacobian.T @ np.linalg.inv(jacobian @ jacobian.T + self.damping**2 * np.eye(6))
            joint_velocity = inverse @ cartesian_velocity
            joint_velocity = np.clip(joint_velocity, -self.max_joint_speed, self.max_joint_speed)
            targets[indices] += joint_velocity * dt
            targets[indices] = np.clip(targets[indices], self.joint_ranges[indices, 0], self.joint_ranges[indices, 1])
        self.commanded_targets = targets.copy()
        return targets
