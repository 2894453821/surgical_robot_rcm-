"""
文件作用：
    使用合成主手样本检查增量位姿映射器，不连接 OMEGA、AUBO 或 ADS。

输入：
    程序内部生成的位置、绕 Z 轴旋转、离合状态和无效样本。

输出：
    全部断言通过时打印 ``PASS``；计算、离合或限幅错误时抛出断言异常。

运行方式：
    ``python test_pose_mapper.py``

安全边界：
    纯数学离线测试，不加载 DHD 动态库，不打开设备，也不输出任何力。
"""

from __future__ import annotations

import math

import numpy as np

from input_devices.omega7_reader import Omega7Sample
from teleoperation.pose_mapper import GripperClutch, IncrementalPoseMapper


def _sample(position: np.ndarray, rotation: np.ndarray, valid: bool = True) -> Omega7Sample:
    return Omega7Sample(
        timestamp_s=0.0,
        device_id=0,
        position_m=np.asarray(position, dtype=float),
        rotation_matrix=np.asarray(rotation, dtype=float),
        gripper_gap_m=None,
        button_pressed=True,
        communication_frequency_hz=1000.0,
        valid=valid,
        error_message="" if valid else "synthetic fault",
    )


def _z_rotation(angle_rad: float) -> np.ndarray:
    cosine, sine = math.cos(angle_rad), math.sin(angle_rad)
    return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]])


def main() -> None:
    gripper_clutch = GripperClutch(engage_travel_m=0.004, release_travel_m=0.002)
    assert not gripper_clutch.update(0.030)
    assert not gripper_clutch.update(0.027)
    assert gripper_clutch.update(0.025)
    assert gripper_clutch.update(0.027)
    assert not gripper_clutch.update(0.029)
    gripper_clutch.reset()
    assert not gripper_clutch.engaged and gripper_clutch.open_reference_m is None

    mapper = IncrementalPoseMapper(
        position_scale=2.0,
        orientation_scale=0.5,
        axis_alignment=np.eye(3),
        max_translation_m=0.15,
        max_rotation_rad=math.radians(30.0),
    )
    target_position = np.array([0.4, -0.2, 1.0])
    target_rotation = np.eye(3)
    anchor = _sample(np.array([0.01, 0.02, 0.03]), np.eye(3))

    assert mapper.update(anchor, target_position, target_rotation, False) is None
    first = mapper.update(anchor, target_position, target_rotation, True)
    assert first is not None and first.just_engaged
    np.testing.assert_allclose(first.position_m, target_position)

    moved = _sample(np.array([0.03, 0.02, 0.03]), _z_rotation(math.radians(10.0)))
    result = mapper.update(moved, target_position, target_rotation, True)
    assert result is not None and not result.just_engaged
    np.testing.assert_allclose(result.position_m, target_position + np.array([0.04, 0.0, 0.0]))
    np.testing.assert_allclose(result.rotation_matrix, _z_rotation(math.radians(5.0)), atol=1e-7)

    far = _sample(np.array([1.0, 0.02, 0.03]), _z_rotation(math.radians(100.0)))
    limited = mapper.update(far, target_position, target_rotation, True)
    assert limited is not None
    assert limited.translation_limited
    assert limited.rotation_limited
    assert np.isclose(np.linalg.norm(limited.position_m - target_position), 0.15)
    np.testing.assert_allclose(limited.rotation_matrix, _z_rotation(math.radians(30.0)), atol=1e-7)

    assert mapper.update(_sample(np.zeros(3), np.eye(3), valid=False), target_position, target_rotation, True) is None
    assert not mapper.engaged
    print("PASS: 按键/夹爪离合、平移/姿态增量映射和单次范围限幅均正确")


if __name__ == "__main__":
    main()
