"""
文件作用：
    将一台 Force Dimension 主手的位姿增量映射为 MuJoCo 中一条 AUBO
    机械臂的 TCP 目标位姿。采用“按下离合时建立主手零位”的增量映射，
    因此主手和机械臂不需要处在相同的绝对坐标位置。

输入：
    - 主手位置（m）和 3×3 旋转矩阵；
    - 当前 MuJoCo TCP 目标位姿；
    - 离合状态、平移/旋转比例及主手到世界坐标系的旋转矩阵。

输出：
    离合按下时返回新的 TCP 目标位置和旋转矩阵；离合松开或样本无效时
    返回 ``None``，机械臂保持原目标。

运行方式：
    本文件不单独运行，由项目根目录的
    ``python run_omega_mujoco.py`` 调用。

安全边界：
    本模块只计算 MuJoCo 目标，不包含 AUBO SDK、ADS 或真实机械臂指令。
    每次离合的最大平移和旋转增量都会限幅，但这不等于实机安全认证。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from input_devices.omega7_reader import Omega7Sample


@dataclass(frozen=True)
class MappedPose:
    """一次有效映射产生的世界坐标系 TCP 目标。"""

    position_m: np.ndarray
    rotation_matrix: np.ndarray
    just_engaged: bool
    translation_limited: bool = False
    rotation_limited: bool = False


class GripperClutch:
    """把 OMEGA7 夹爪相对张开位置的合拢行程转换成带回差的离合状态。

    第一个有效夹爪开度会作为初始张开参考；未接合时还会自动学习更大的
    张开位置。合拢达到 ``engage_travel_m`` 后接合，重新张开到只剩
    ``release_travel_m`` 的行程时释放，从而避免阈值附近反复切换。
    """

    def __init__(self, engage_travel_m: float, release_travel_m: float) -> None:
        if engage_travel_m <= 0.0 or release_travel_m < 0.0:
            raise ValueError("夹爪离合行程必须为非负数，接合行程必须大于零")
        if release_travel_m >= engage_travel_m:
            raise ValueError("释放行程必须小于接合行程，才能形成稳定回差")
        self.engage_travel_m = float(engage_travel_m)
        self.release_travel_m = float(release_travel_m)
        self.open_reference_m: float | None = None
        self.engaged = False

    def reset(self) -> None:
        """清除参考和离合状态；复位后应先将夹爪完全张开。"""
        self.open_reference_m = None
        self.engaged = False

    def update(self, gap_m: float | None) -> bool:
        """输入当前夹爪开度并返回离合状态。"""
        if gap_m is None or not np.isfinite(gap_m):
            self.reset()
            return False
        gap = float(gap_m)
        if self.open_reference_m is None:
            self.open_reference_m = gap
            return False

        if not self.engaged:
            self.open_reference_m = max(self.open_reference_m, gap)
            if self.open_reference_m - gap >= self.engage_travel_m:
                self.engaged = True
        elif self.open_reference_m - gap <= self.release_travel_m:
            self.engaged = False
        return self.engaged


class IncrementalPoseMapper:
    """带离合、坐标对齐和增量限幅的 6D 主从位姿映射器。"""

    def __init__(
        self,
        position_scale: float,
        orientation_scale: float,
        axis_alignment: np.ndarray,
        max_translation_m: float,
        max_rotation_rad: float,
    ) -> None:
        if position_scale <= 0.0 or orientation_scale <= 0.0:
            raise ValueError("位姿映射比例必须为正数")
        if max_translation_m <= 0.0 or max_rotation_rad <= 0.0:
            raise ValueError("单次离合的位姿范围必须为正数")

        alignment = np.asarray(axis_alignment, dtype=float)
        if alignment.shape != (3, 3):
            raise ValueError("axis_alignment 必须是 3×3 矩阵")
        if not np.allclose(alignment.T @ alignment, np.eye(3), atol=1e-6):
            raise ValueError("axis_alignment 必须是正交旋转矩阵")
        if not np.isclose(np.linalg.det(alignment), 1.0, atol=1e-6):
            raise ValueError("axis_alignment 的行列式必须为 +1，不能使用镜像矩阵")

        self.position_scale = float(position_scale)
        self.orientation_scale = float(orientation_scale)
        self.axis_alignment = alignment
        self.max_translation_m = float(max_translation_m)
        self.max_rotation_rad = float(max_rotation_rad)
        self._engaged = False
        self._master_position_anchor = np.zeros(3)
        self._master_rotation_anchor = np.eye(3)
        self._target_position_anchor = np.zeros(3)
        self._target_rotation_anchor = np.eye(3)

    @property
    def engaged(self) -> bool:
        """离合当前是否处于按下并完成对零的状态。"""
        return self._engaged

    def release(self) -> None:
        """释放离合；下次按下时会在当前位置重新对零。"""
        self._engaged = False

    @staticmethod
    def _scaled_rotation(
        rotation: np.ndarray, scale: float, max_angle: float
    ) -> tuple[np.ndarray, bool]:
        """通过轴角缩放旋转量，并限制单次离合最大转角。"""
        trace_cosine = float(np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0))
        angle = float(np.arccos(trace_cosine))
        if angle < 1e-9:
            return np.eye(3), False

        axis_vector = np.array(
            [
                rotation[2, 1] - rotation[1, 2],
                rotation[0, 2] - rotation[2, 0],
                rotation[1, 0] - rotation[0, 1],
            ],
            dtype=float,
        )
        axis_norm = float(np.linalg.norm(axis_vector))
        if axis_norm < 1e-8:
            eigenvalues, eigenvectors = np.linalg.eig(rotation)
            axis = np.real(eigenvectors[:, np.argmin(np.abs(eigenvalues - 1.0))])
            axis /= np.linalg.norm(axis)
        else:
            axis = axis_vector / axis_norm

        requested_angle = angle * scale
        rotation_limited = requested_angle > max_angle
        scaled_angle = min(requested_angle, max_angle)
        skew = np.array(
            [[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]]
        )
        scaled_rotation = (
            np.eye(3)
            + np.sin(scaled_angle) * skew
            + (1.0 - np.cos(scaled_angle)) * (skew @ skew)
        )
        return scaled_rotation, rotation_limited

    def update(
        self,
        sample: Omega7Sample,
        target_position_m: np.ndarray,
        target_rotation_matrix: np.ndarray,
        clutch_pressed: bool,
    ) -> MappedPose | None:
        """根据一帧主手数据更新目标；首次按下只建立零位，不产生跳变。"""
        if not sample.valid or not clutch_pressed:
            self.release()
            return None

        target_position = np.asarray(target_position_m, dtype=float)
        target_rotation = np.asarray(target_rotation_matrix, dtype=float)
        if not self._engaged:
            self._master_position_anchor = sample.position_m.copy()
            self._master_rotation_anchor = sample.rotation_matrix.copy()
            self._target_position_anchor = target_position.copy()
            self._target_rotation_anchor = target_rotation.copy()
            self._engaged = True
            return MappedPose(target_position.copy(), target_rotation.copy(), True)

        translation = self.axis_alignment @ (sample.position_m - self._master_position_anchor)
        translation *= self.position_scale
        norm = float(np.linalg.norm(translation))
        translation_limited = norm > self.max_translation_m
        if translation_limited:
            translation *= self.max_translation_m / norm

        master_delta = sample.rotation_matrix @ self._master_rotation_anchor.T
        world_delta = self.axis_alignment @ master_delta @ self.axis_alignment.T
        scaled_delta, rotation_limited = self._scaled_rotation(
            world_delta, self.orientation_scale, self.max_rotation_rad
        )
        return MappedPose(
            position_m=self._target_position_anchor + translation,
            rotation_matrix=scaled_delta @ self._target_rotation_anchor,
            just_engaged=False,
            translation_limited=translation_limited,
            rotation_limited=rotation_limited,
        )
