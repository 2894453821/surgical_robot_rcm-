# -*- coding: utf-8 -*-
from dataclasses import dataclass
from typing import List

@dataclass
class JointConfig:
    joint_names: List[str]
    start_qpos: List[float]
    end_qpos: List[float]
    main_arm_joints: List[str]

DEFAULT_JOINTS = JointConfig(
    joint_names=[
        "uR1","uR2","uR3","uR4","uR5","uR6",
        "line","xz",
        "sg1","sg2","sg3","sg4","sg5","sg6"
    ],
    start_qpos=[
        0.0314, -0.88, -0.628, 0.314, -1.51, 0.0,
        0.0, 0.0,
        0, 0, 0, 0, 0, 0
    ],
    end_qpos=[
        0.0314, -0.88, -0.628, 0.314, -1.51, 0.0,
        0.1, 0.0,
        0, 0, 0, 0, 0, 0
    ],
    main_arm_joints=["uR1","uR2","uR3","uR4","uR5","uR6"]
)

# 常用的 site/body 名称
SITE_RCM_NAME = "rcm_site"
BODY_EE_NAME  = "sg6_Link"
