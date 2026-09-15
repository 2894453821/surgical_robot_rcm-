# -*- coding: utf-8 -*-
import time
import numpy as np
from scipy.spatial.transform import Rotation as R

from .config import DEFAULT_JOINTS
from .sim_io import MjSimCtx
from .ik import dual_constraint_ik, apply_joint_limits

class TrueSurgicalRCMController:
    """真实手术 RCM 控制器（模块化版）"""

    def __init__(self, model_path, joints=DEFAULT_JOINTS):
        self.ctx = MjSimCtx(model_path, joints=joints)
        self.joints = joints

        # 主臂关节 ID 列表（只控制这些）
        self.main_arm_dof_addrs = [
            self.ctx.dof_addrs[name] for name in self.joints.main_arm_joints
        ]
        self.main_arm_qpos_addrs = [
            self.ctx.qpos_addrs[name] for name in self.joints.main_arm_joints
        ]

        # 运行时参数
        self.target_rcm_world_pos = None
        self.initial_ee_distance  = None

        print("🏥 真实手术RCM控制器（模块化）")
        print(f"   主控关节: {self.joints.main_arm_joints}")
        print("   策略: 主臂协调运动保持RCM点固定")

    # ---------- 初始化 / 基础动作 ----------
    def move_to_initial_position(self):
        """移动到初始位置"""
        self.ctx.set_qpos_vector(self.joints.start_qpos)
        init_pos = self.ctx.get_body_pos(self.ctx.ee_body_id)
        print(f"初始sg6位置: {np.round(init_pos, 6)}")
        return init_pos

    def execute_line_extension(self, steps=200, duration=3.0):
        """执行 line 关节伸长（线性插值整组关节）"""
        print("🔄 执行line关节伸长...")
        traj = []
        for i in range(steps + 1):
            a = i / steps
            q = [
                self.joints.start_qpos[j] + a * (self.joints.end_qpos[j] - self.joints.start_qpos[j])
                for j in range(len(self.joints.start_qpos))
            ]
            traj.append(q)

        dt = duration / len(traj)
        for q in traj:
            self.ctx.set_qpos_vector(q)
            if self.ctx.viewer:
                self.ctx.sync(dt)

        final_pos = self.ctx.get_body_pos(self.ctx.ee_body_id)
        print(f"line伸长完成！最终sg6位置: {np.round(final_pos, 6)}")

    # ---------- RCM 约束 ----------
    def setup_rcm_constraint(self):
        """设置 RCM 目标位置 & 初始末端距离"""
        if self.ctx.rcm_site_id == -1:
            print("❌ 未找到RCM site")
            return False

        current_rcm = self.ctx.get_site_pos(self.ctx.rcm_site_id)
        self.target_rcm_world_pos = current_rcm

        ee_pos = self.ctx.get_body_pos(self.ctx.ee_body_id)
        self.initial_ee_distance = float(np.linalg.norm(ee_pos - current_rcm))

        print("🎯 RCM约束设置完成:")
        print(f"   目标RCM(世界): {np.round(self.target_rcm_world_pos, 6)}")
        print(f"   当前末端: {np.round(ee_pos, 6)}")
        print(f"   RCM到末端距离: {self.initial_ee_distance:.6f} m")
        return True

    # ---------- 核心 IK 步进 ----------
    def _ik_step(self, target_direction, max_iter=30, tol=2e-3):
        ok, rcm_err, ee_err = dual_constraint_ik(
            model=self.ctx.model,
            data=self.ctx.data,
            rcm_site_id=self.ctx.rcm_site_id,
            ee_body_id=self.ctx.ee_body_id,
            main_arm_dof_addrs=self.main_arm_dof_addrs,
            main_arm_qpos_addrs=self.main_arm_qpos_addrs,
            target_rcm_world_pos=self.target_rcm_world_pos,
            target_ee_direction=target_direction,
            initial_ee_distance=self.initial_ee_distance,
            max_iter=max_iter,
            tolerance=tol
        )
        apply_joint_limits(self.ctx.model, self.ctx.data, self.ctx.joint_ids)
        return ok, float(rcm_err), float(ee_err)

    # ---------- 真实手术 RCM 演示 ----------
    def run_surgical_rcm_motion(self, seconds=20.0, amp_deg=12.0, freq=0.15, dt=0.016):
        if not self.setup_rcm_constraint():
            return

        steps = int(seconds / dt)
        amp = np.deg2rad(amp_deg)

        # 初始方向
        ee0   = self.ctx.get_body_pos(self.ctx.ee_body_id)
        init_dir = (ee0 - self.target_rcm_world_pos) / self.initial_ee_distance

        print("\n🏥 开始真实手术RCM运动:")
        print(f"   摆动参数: 幅度={amp_deg}°, 频率={freq}Hz")
        print(f"   控制策略: 仅UR1-UR6协调运动")
        print(f"   约束目标: RCM点固定在 {np.round(self.target_rcm_world_pos, 4)}")
        print("="*80)

        succ, rcm_sum, ee_sum = 0, 0.0, 0.0

        for k in range(steps):
            t = k * dt
            alpha = amp * np.sin(2*np.pi*freq*t)
            beta  = amp * np.cos(2*np.pi*freq*t)

            rot = R.from_euler('xy', [alpha, beta])
            target_dir = rot.apply(init_dir)

            ok, rcm_err, ee_err = self._ik_step(target_dir)
            if ok: succ += 1
            rcm_sum += rcm_err
            ee_sum  += ee_err

            # 状态统计
            current_rcm = self.ctx.get_site_pos(self.ctx.rcm_site_id)
            current_ee  = self.ctx.get_body_pos(self.ctx.ee_body_id)
            dist = float(np.linalg.norm(current_ee - current_rcm))
            dist_err = abs(dist - self.initial_ee_distance)

            if k % int(2.0/dt) == 0 and k > 0:
                rate = 100.0 * succ / k
                avg_rcm = rcm_sum / k
                avg_ee  = ee_sum / k
                print(f"[{t:5.2f}s] α={np.rad2deg(alpha):6.2f}°, β={np.rad2deg(beta):6.2f}°, "
                      f"RCM漂移={avg_rcm:.5f}m, 距离={dist:.4f}m, 距离误差={dist_err:.5f}m, IK成功={rate:.1f}%")

            self.ctx.sync(dt)

        # 总结
        final_rcm = self.ctx.get_site_pos(self.ctx.rcm_site_id)
        final_ee  = self.ctx.get_body_pos(self.ctx.ee_body_id)
        final_dist = float(np.linalg.norm(final_ee - final_rcm))
        rcm_total_drift = float(np.linalg.norm(final_rcm - self.target_rcm_world_pos))
        distance_accuracy = (1 - abs(final_dist - self.initial_ee_distance) / self.initial_ee_distance) * 100
        final_rate = 100.0 * succ / steps

        print("\n" + "="*80)
        print("🏥 真实手术RCM运动完成！")
        print(f"   IK成功率: {final_rate:.1f}%")
        print(f"   RCM点稳定性: {rcm_total_drift*1000:.2f} mm 漂移")
        print(f"   距离保持精度: {distance_accuracy:.1f}%")
        print(f"   最终RCM位置: {np.round(final_rcm, 6)}")
        print(f"   目标RCM位置: {np.round(self.target_rcm_world_pos, 6)}")
        print(f"   RCM固定效果: {'✅ 优秀' if rcm_total_drift < 0.005 else '⚠️  需改进'}")

    # ---------- Viewer ----------
    @property
    def viewer(self):
        return self.ctx.viewer

    @viewer.setter
    def viewer(self, v):
        self.ctx.viewer = v

    def launch_viewer(self):
        return self.ctx.start_viewer()

    def close(self):
        self.ctx.close()
