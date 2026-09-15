# -*- coding: utf-8 -*-
import time
import numpy as np
import mujoco
from mujoco.viewer import launch_passive

from .config import DEFAULT_JOINTS, SITE_RCM_NAME, BODY_EE_NAME

class MjSimCtx:
    """封装 MuJoCo 的 model/data + 常用 ID 查找与 viewer。"""
    def __init__(self, model_path, joints=DEFAULT_JOINTS):
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data  = mujoco.MjData(self.model)
        self.viewer = None

        self.joint_names = joints.joint_names
        self.joint_ids = {
            name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in self.joint_names
        }
        missing = [name for name, jid in self.joint_ids.items() if jid == -1]
        if missing:
            raise RuntimeError(f"模型缺少关节: {', '.join(missing)}")
        self.qpos_addrs = {
            name: int(self.model.jnt_qposadr[jid])
            for name, jid in self.joint_ids.items()
        }
        self.dof_addrs = {
            name: int(self.model.jnt_dofadr[jid])
            for name, jid in self.joint_ids.items()
        }
        self.rcm_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, SITE_RCM_NAME)
        self.ee_body_id  = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, BODY_EE_NAME)

        if self.rcm_site_id == -1:
            raise RuntimeError(f"未找到 RCM site: {SITE_RCM_NAME}")
        if self.ee_body_id == -1:
            raise RuntimeError(f"未找到末端 body: {BODY_EE_NAME}")

    def set_qpos_vector(self, qpos_vec):
        for j, name in enumerate(self.joint_names):
            self.data.qpos[self.qpos_addrs[name]] = qpos_vec[j]
        mujoco.mj_forward(self.model, self.data)

    def get_body_pos(self, body_id):
        return self.data.xpos[body_id].copy()

    def get_site_pos(self, site_id):
        return self.data.site_xpos[site_id].copy()

    def start_viewer(self):
        if self.viewer is None:
            self.viewer = launch_passive(self.model, self.data)
        return self.viewer

    def sync(self, dt=None):
        if self.viewer:
            self.viewer.sync()
            if dt is not None and dt > 0:
                time.sleep(dt)

    def close(self):
        if self.viewer:
            self.viewer.close()
            self.viewer = None
