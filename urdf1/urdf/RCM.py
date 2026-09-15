import mujoco
import numpy as np
import os
import time
from mujoco import viewer

class LineBasedRCMController:
    def __init__(self, model_path):
        # 1) 加载模型
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data  = mujoco.MjData(self.model)

        # 2) 关节配置
        self.control_joint_names = ['uR1','uR2','uR3','uR4','uR5','uR6','line','sg6']
        self.fixed_joint_names   = ['xz','sg1','sg2','sg3','sg4','sg5']
        self.fixed_joint_values  = {n:0.0 for n in self.fixed_joint_names}
        self.all_joint_names     = self.control_joint_names + self.fixed_joint_names
        self.line_joint_idx      = self.control_joint_names.index('line')
        self.line_setpoint       = 0.1   # ✅ 初始化后固定在 0.1

        # 3) 建索引映射（jid / qposadr / dofadr / 维度由类型推断）
        self.jname2jid      = {}
        self.jname2qposadr  = {}
        self.jname2qposnum  = {}
        self.jname2dofadr   = {}
        self.jname2dofnum   = {}

        def nums_from_type(jtype):
            if jtype in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE):
                return 1,1   # dofnum, qposnum
            elif jtype == mujoco.mjtJoint.mjJNT_BALL:
                return 3,4
            elif jtype == mujoco.mjtJoint.mjJNT_FREE:
                return 6,7
            raise ValueError(f"未知关节类型: {int(jtype)}")

        for n in self.all_joint_names:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)
            if jid == -1:
                raise ValueError(f"未找到关节 {n}")
            self.jname2jid[n]     = jid
            dofnum,qposnum        = nums_from_type(self.model.jnt_type[jid])
            self.jname2qposadr[n] = int(self.model.jnt_qposadr[jid])
            self.jname2qposnum[n] = qposnum
            self.jname2dofadr[n]  = int(self.model.jnt_dofadr[jid])
            self.jname2dofnum[n]  = dofnum

        # 4) 轨迹与初值
        self.rcm_joint_config  = [0.0314,-0.88,-0.628,0.314,-1.51,0,0,0]    # 计算 RCM 点用（line=0）
        self.init_joint_config = [0.0314,-0.88,-0.628,0.314,-1.51,0,0.1,0]  # 目标起始（line=0.1）
        self.start_joint_config= [0.0]*len(self.control_joint_names)
        self.current_joint_config = self.start_joint_config.copy()

        # 5) 仿真参数
        self.dt = 0.02
        self.sim_time = 80.0
        self.num_steps = int(self.sim_time/self.dt)
        self.transition_duration = 6.0
        self.transition_steps = int(self.transition_duration/self.dt)
        self.transition_step  = 0
        self.n_control = len(self.control_joint_names)
        self.line_min, self.line_max = 0.0, 0.15

        self.transition_trajectories = [
            np.linspace(self.start_joint_config[i], self.init_joint_config[i], self.transition_steps)
            for i in range(self.n_control)
        ]

        # 6) 控制增益
        self.Vu = np.array([0.0, 0.3, 0.0])  # 期望“微位移”方向（等价微速度*dt）
        self.K_task = np.diag([0.3,0.3,0.3])
        self.K_rcm  = np.diag([5.0,5.0,5.0]) # 优先保证 RCM

        # 7) 状态
        self.initialization_done = False
        self.sim_done = False
        self.rcm_deviation_history = []

        # 8) 摄像机
        self.cam_azimuth   = 135
        self.cam_elevation = -15
        self.cam_distance  = 2.5

        # 9) 计算 RCM 点（用 line=0 的 rcm_joint_config）
        self.rcm_point = self.calculate_rcm_point()
        print(f"✅ RCM点: {np.round(self.rcm_point,4)}")

        # 10) 验证初始直线是否穿过 RCM
        self.verify_initial_line_through_rcm()

    # ---------- 工具：列出（可选是否包含 line 的）控制 DoF 列 ----------
    def _control_dof_indices(self, include_line: bool):
        names = self.control_joint_names[:] if include_line else \
                [n for n in self.control_joint_names if n != 'line']
        cols=[]
        for n in names:
            a = self.jname2dofadr[n]
            k = self.jname2dofnum[n]
            cols.extend(range(a, a+k))
        return np.asarray(cols, dtype=int)

    # ---------- 写控制关节 qpos（仅支持 1-qpos 关节） ----------
    def _write_control_qpos(self, q_list):
        for q,n in zip(q_list, self.control_joint_names):
            if self.jname2qposnum[n] != 1:
                raise ValueError(f"关节 {n} 不是 1-qpos，当前实现仅支持 1")
            self.data.qpos[self.jname2qposadr[n]] = float(q)

    def _apply_fixed(self):
        for n,v in self.fixed_joint_values.items():
            if self.jname2qposnum[n] != 1:
                raise ValueError(f"固定关节 {n} 不是 1-qpos")
            self.data.qpos[self.jname2qposadr[n]] = float(v)

    # ---------- 把不含 line 的 qdot 扩展回完整 8 维 ----------
    def _expand_qdot(self, qdot_reduced, include_line: bool):
        """include_line=False 时将 7 维速度补成 8 维，line 处为 0"""
        if include_line:
            return qdot_reduced
        full = np.zeros(self.n_control, dtype=float)
        mask = [i for i,n in enumerate(self.control_joint_names) if n != 'line']
        full[mask] = qdot_reduced
        # full[self.line_joint_idx] = 0.0  # 明示：不主动改 line
        return full

    # ---------- RCM 点计算 ----------
    def calculate_rcm_point(self):
        self._write_control_qpos(self.rcm_joint_config)
        self._apply_fixed()
        mujoco.mj_forward(self.model, self.data)
        sg6 = self._get_sg6_body_id()
        return self.data.xpos[sg6].copy()

    # ---------- 直线是否穿过 RCM ----------
    def verify_initial_line_through_rcm(self):
        self._write_control_qpos(self.init_joint_config)
        self._apply_fixed()
        mujoco.mj_forward(self.model, self.data)
        sg5 = self._get_sg5_body_id()
        sg6 = self._get_sg6_body_id()
        a   = self.data.xpos[sg5].copy()
        b   = self.data.xpos[sg6].copy()
        ab  = b-a
        ar  = self.rcm_point-a
        cross = np.linalg.norm(np.cross(ab, ar))
        msg = "✅ 穿过" if cross<1e-3 else "⚠️ 可能不穿过"
        print(f"{msg} RCM（共线误差 {cross:.6f}）")

    def _get_sg6_body_id(self):
        bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'sg6_Link')
        if bid == -1:
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'sg6')
        if bid == -1:
            raise ValueError("未找到 sg6 body")
        return bid

    def _get_sg5_body_id(self):
        bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'sg5_Link')
        if bid == -1:
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'sg5')
        if bid == -1:
            raise ValueError("未找到 sg5 body")
        return bid

    # ---------- 计算（sg6位置）雅可比，裁剪控制列 ----------
    def _jac_pos_sg6_cols(self, include_line: bool):
        J = np.zeros((3, self.model.nv))
        mujoco.mj_jacBody(self.model, self.data, J, None, self._get_sg6_body_id())
        cols = self._control_dof_indices(include_line)
        return J[:, cols]

    # ---------- RCM 控制（初始化后固定 line，不再参与控制） ----------
    def rcm_control(self):
        # 末端当前/期望微位移
        x  = self.data.xpos[self._get_sg6_body_id()].copy()
        xd = x + self.Vu*self.dt
        e_task = xd - x
        # RCM 误差
        e_rcm  = self.rcm_point - x

        # —— 列选择：初始化阶段允许动 line；之后移除 line 列 —— 
        include_line = (not self.initialization_done)
        J_task = self._jac_pos_sg6_cols(include_line)
        J_rcm  = self._jac_pos_sg6_cols(include_line)
        J_ext  = np.vstack((J_task, J_rcm))            # 6×nu
        e_ext  = np.hstack((e_task, e_rcm))            # 6

        # 增益与阻尼伪逆
        K = np.block([
            [self.K_task,               np.zeros((3,3))],
            [np.zeros((3,3)),           self.K_rcm     ],
        ])
        A = J_ext @ J_ext.T
        lam = 1e-4
        J_pinv = J_ext.T @ np.linalg.inv(A + lam*np.eye(A.shape[0]))
        qdot_reduced = J_pinv @ (K @ e_ext)

        # 限幅
        qdot_reduced = np.clip(qdot_reduced, -0.1, 0.1)

        # ✅ 扩展回完整 8 维（line 处为 0）
        qdot_full = self._expand_qdot(qdot_reduced, include_line)
        return qdot_full

    # ---------- 关节限位检查 ----------
    def check_joint_limits(self, q):
        limits=[]
        for n in self.control_joint_names:
            if n=='line': limits.append([self.line_min,self.line_max])
            else:        limits.append([-1.57,1.57])
        limits = np.asarray(limits)
        for i,val in enumerate(q):
            if val < limits[i,0]+1e-2 or val > limits[i,1]-1e-2:
                return True
        return False

    # ---------- 单步仿真 ----------
    def simulate_step(self):
        if not self.initialization_done:
            # 线性过渡到 init_joint_config（line 会随轨迹到 0.1）
            if self.transition_step < self.transition_steps:
                for i in range(self.n_control):
                    self.current_joint_config[i] = self.transition_trajectories[i][self.transition_step]
                self._write_state_from_current()
                self.transition_step += 1
                if self.transition_step % 50 == 0:
                    prog = int(self.transition_step/self.transition_steps*100)
                    print(f"📈 初始化进度: {prog}% | line={self.current_joint_config[self.line_joint_idx]:.3f}")
                if self.transition_step == self.transition_steps:
                    # ✅ 初始化完成：把 line 固定为 setpoint
                    self.current_joint_config[self.line_joint_idx] = self.line_setpoint
                    self._write_state_from_current()
                    self.initialization_done = True
                    print("✅ 初始化完成，后续固定 line=0.1，不再参与控制")
            return True

        if not self.sim_done:
            step = self.transition_step - self.transition_steps
            if step < self.num_steps:
                try:
                    qdot = self.rcm_control()                         # 8 维
                    next_q = self.current_joint_config + qdot*self.dt

                    # ✅ 双保险：写回前强制固定 line
                    next_q[self.line_joint_idx] = self.line_setpoint

                    if self.check_joint_limits(next_q):
                        self.Vu = -0.9*self.Vu  # 避免撞限

                    self.current_joint_config = next_q
                    self._write_state_from_current()
                    self.transition_step += 1

                    dev = np.linalg.norm(self.rcm_point - self.data.xpos[self._get_sg6_body_id()])
                    self.rcm_deviation_history.append(dev)
                    return True
                except Exception as e:
                    print(f"❌ 仿真出错: {e}")
                    return False
            else:
                self.sim_done = True
                avg = float(np.mean(self.rcm_deviation_history)) if self.rcm_deviation_history else 0.0
                print(f"📊 仿真完成，RCM平均偏差: {avg:.6f} m")
                return True

        # 结束后保持姿态
        self._write_state_from_current()
        return True

    # ---------- 把 current_joint_config 写到 data 并 forward ----------
    def _write_state_from_current(self):
        self._write_control_qpos(self.current_joint_config)
        self._apply_fixed()
        mujoco.mj_forward(self.model, self.data)

    # ---------- 主循环 ----------
    def simulate(self):
        print("🚀 启动 RCM 仿真（初始化到 line=0.1，随后固定 line）")
        print(f"📌 目标起始 line: {self.line_setpoint}")
        with viewer.launch_passive(self.model, self.data) as v:
            v.cam.azimuth   = self.cam_azimuth
            v.cam.elevation = self.cam_elevation
            v.cam.distance  = self.cam_distance
            v.cam.lookat[:] = self.rcm_point
            while v.is_running():
                if not self.simulate_step():
                    break
                v.sync()
                time.sleep(self.dt if not self.sim_done else 0.2)
        print("🔚 结束")

if __name__ == "__main__":
    urdf_path = r"C:\Users\Lenovo\Desktop\URDF1\urdf\mjmodel.xml"  # 替换为你的路径
    if not os.path.exists(urdf_path):
        print(f"❌ 未找到: {urdf_path}")
    else:
        try:
            LineBasedRCMController(urdf_path).simulate()
        except Exception as e:
            print(f"❌ 启动失败: {e}")
