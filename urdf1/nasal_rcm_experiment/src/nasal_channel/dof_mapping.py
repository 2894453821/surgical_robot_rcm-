"""12个独立自由度与MuJoCo 14个关节坐标之间的映射。"""

from __future__ import annotations

import numpy as np


INDEPENDENT_DOF_NAMES = (
    "uR1", "uR2", "uR3", "uR4", "uR5", "uR6",
    "line", "xz", "sg1_sg3", "sg2_sg4", "sg5", "sg6",
)

MUJOCO_JOINT_NAMES = (
    "uR1", "uR2", "uR3", "uR4", "uR5", "uR6",
    "line", "xz", "sg1", "sg2", "sg3", "sg4", "sg5", "sg6",
)


def expand_12_to_14(q_independent) -> np.ndarray:
    """将12维独立变量展开为满足蛇骨耦合关系的14维关节向量。"""
    q12 = np.asarray(q_independent, dtype=float)
    if q12.shape != (12,):
        raise ValueError("独立关节向量必须是12维")
    q14 = np.empty(14, dtype=float)
    q14[:8] = q12[:8]
    q14[8] = q12[8]   # sg1
    q14[9] = q12[9]   # sg2
    q14[10] = q12[8]  # sg3 = sg1
    q14[11] = q12[9]  # sg4 = sg2
    q14[12:] = q12[10:]
    return q14


def reduce_14_to_12(q_mujoco, tolerance=1e-9) -> np.ndarray:
    """将已满足耦合关系的14维关节向量还原为12维独立变量。"""
    q14 = np.asarray(q_mujoco, dtype=float)
    if q14.shape != (14,):
        raise ValueError("MuJoCo关节向量必须是14维")
    if not np.isclose(q14[10], q14[8], atol=tolerance, rtol=0.0):
        raise ValueError("sg3与sg1不满足耦合关系")
    if not np.isclose(q14[11], q14[9], atol=tolerance, rtol=0.0):
        raise ValueError("sg4与sg2不满足耦合关系")
    return np.concatenate((q14[:10], q14[12:]))


def expansion_matrix() -> np.ndarray:
    """返回常量映射矩阵q14=M*q12，供约束IK雅可比降维。"""
    matrix = np.zeros((14, 12), dtype=float)
    matrix[:8, :8] = np.eye(8)
    matrix[8, 8] = 1.0
    matrix[9, 9] = 1.0
    matrix[10, 8] = 1.0
    matrix[11, 9] = 1.0
    matrix[12, 10] = 1.0
    matrix[13, 11] = 1.0
    return matrix
