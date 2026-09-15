#!/usr/bin/env python3
"""校验实验MJCF的两组耦合和12维坐标映射。"""

from pathlib import Path
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from nasal_channel import (
    INDEPENDENT_DOF_NAMES,
    MUJOCO_JOINT_NAMES,
    expand_12_to_14,
    expansion_matrix,
)

MODEL_PATH = ROOT / "models" / "mjmodel_12dof.xml"


def main():
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    missing = [
        name for name in MUJOCO_JOINT_NAMES
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) == -1
    ]
    if missing:
        raise RuntimeError(f"实验模型缺少关节: {missing}")
    ee_site_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_SITE, "ee_site"
    )
    if ee_site_id == -1:
        raise RuntimeError("实验模型缺少真实尖端ee_site")

    equality_names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_EQUALITY, index)
        for index in range(model.neq)
    ]
    expected = {"couple_sg1_sg3", "couple_sg2_sg4"}
    if not expected.issubset(equality_names):
        raise RuntimeError(f"缺少耦合约束，当前约束: {equality_names}")

    actuator_names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, index)
        for index in range(model.nu)
    ]
    expected_tendon_actuators = {"sg13_tendon", "sg24_tendon"}
    if model.nu != 12:
        raise RuntimeError(f"控制输入应为12，实际nu={model.nu}")
    if not expected_tendon_actuators.issubset(actuator_names):
        raise RuntimeError(f"缺少tendon执行器: {actuator_names}")
    forbidden = {"sg1", "sg2", "sg3", "sg4"} & set(actuator_names)
    if forbidden:
        raise RuntimeError(f"仍存在独立蛇骨执行器: {sorted(forbidden)}")

    q12 = np.array([
        0.0314, -0.88, -0.628, 0.314, -1.51, 0.0,
        0.1, 0.0, 0.1, -0.1, 0.05, -0.05,
    ])
    q14 = expand_12_to_14(q12)
    for name, value in zip(MUJOCO_JOINT_NAMES, q14):
        joint_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, name
        )
        data.qpos[model.jnt_qposadr[joint_id]] = value
    mujoco.mj_forward(model, data)

    matrix = expansion_matrix()
    assert matrix.shape == (14, 12)
    assert np.allclose(q14, matrix @ q12)
    assert q14[8] == q14[10] and q14[9] == q14[11]
    print(f"模型加载成功: {MODEL_PATH}")
    print(
        f"运动关节坐标: {len(MUJOCO_JOINT_NAMES)}, "
        f"独立自由度: {len(INDEPENDENT_DOF_NAMES)}, "
        f"控制输入: {model.nu}, 等式约束: {model.neq}"
    )
    print("耦合关系: sg3=sg1, sg4=sg2")
    print("tendon驱动: tendon_sg13, tendon_sg24")
    print(
        "真实尖端ee_site世界坐标: "
        f"{np.round(data.site_xpos[ee_site_id], 6)} m"
    )
    print("12自由度模型验证通过。")


if __name__ == "__main__":
    main()
