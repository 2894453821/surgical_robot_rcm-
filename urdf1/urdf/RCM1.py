import time
import numpy as np
import mujoco
from mujoco.viewer import launch_passive
from scipy.spatial.transform import Rotation as R


class TrueSurgicalRCMController:
    def __init__(self, model_path):
        """真实手术RCM控制器 - UR1-UR6协调运动保持RCM点固定"""
        # 加载模型
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.viewer = None

        # 关节配置
        self.joint_names = ["uR1", "uR2", "uR3", "uR4", "uR5", "uR6", "line", "xz", 
                           "sg1", "sg2", "sg3", "sg4", "sg5", "sg6"]
        self.joint_ids = {
            name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in self.joint_names
        }

        # 关键体ID
        self.sg6_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "sg6_Link")
        
        # RCM site ID
        self.rcm_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rcm_site")
        
        # 初始配置
        self.start_joint_config = [0.0314, -0.88, -0.628, 0.314, -1.51, 0,  # uR1-uR6
                                  0, 0,                                      # line, xz  
                                  0, 0, 0, 0, 0, 0]                         # sg1-sg6
        self.end_joint_config = [0.0314, -0.88, -0.628, 0.314, -1.51, 0,    # uR1-uR6
                                0.1, 0,                                      # line=0.1, xz
                                0, 0, 0, 0, 0, 0]                           # sg1-sg6
        
        # RCM控制参数
        self.target_rcm_world_pos = None  # 目标RCM点世界坐标
        self.initial_ee_distance = None   # 初始末端距离
        
        # 平滑控制参数
        self.prev_joint_pos = None        # 上一时刻关节位置
        self.target_joint_pos = None      # 目标关节位置
        self.interpolation_steps = 3      # 插值步数
        self.max_joint_velocity = 0.5     # 最大关节角速度 (rad/s)
        
        # 关键：只控制主臂关节UR1-UR6，保持其他关节不动
        self.main_arm_joints = ["uR1", "uR2", "uR3", "uR4", "uR5", "uR6"]
        
        print("🏥 真实手术RCM控制器")
        print(f"   主控关节: {self.main_arm_joints}")
        print("   策略: 主臂协调运动保持RCM点固定")

    def move_to_initial_position(self):
        """移动到初始位置"""
        for j, name in enumerate(self.joint_names):
            jid = self.joint_ids[name]
            if jid != -1:
                self.data.qpos[jid] = self.start_joint_config[j]
        mujoco.mj_forward(self.model, self.data)
        
        initial_sg6_pos = self.data.xpos[self.sg6_id]
        print(f"初始sg6位置: {np.round(initial_sg6_pos, 6)}")
        return initial_sg6_pos

    def execute_line_extension(self, steps=200, duration=3.0):
        """执行line关节伸长"""
        print("🔄 执行line关节伸长...")
        trajectory = []
        for i in range(steps + 1):
            alpha = i / steps
            current_config = [
                self.start_joint_config[j] + alpha * (self.end_joint_config[j] - self.start_joint_config[j])
                for j in range(len(self.start_joint_config))
            ]
            trajectory.append(current_config)
        
        step_interval = duration / len(trajectory)
        for config in trajectory:
            for j, name in enumerate(self.joint_names):
                jid = self.joint_ids[name]
                if jid != -1:
                    self.data.qpos[jid] = config[j]
            
            mujoco.mj_forward(self.model, self.data)
            
            if self.viewer:
                self.viewer.sync()
                time.sleep(step_interval)
        
        final_sg6_pos = self.data.xpos[self.sg6_id]
        print(f"line伸长完成！最终sg6位置: {np.round(final_sg6_pos, 6)}")

    def setup_rcm_constraint(self):
        """设置RCM约束 - 记录当前RCM点位置作为目标"""
        if self.rcm_site_id == -1:
            print("❌ 未找到RCM site")
            return False
        
        # 获取当前RCM site的世界坐标作为目标位置
        current_rcm_pos = self.data.site_xpos[self.rcm_site_id].copy()
        self.target_rcm_world_pos = current_rcm_pos
        
        # 获取当前末端位置
        ee_pos = self.data.xpos[self.sg6_id].copy()
        self.initial_ee_distance = np.linalg.norm(ee_pos - current_rcm_pos)
        
        print(f"🎯 RCM约束设置完成:")
        print(f"   目标RCM位置(世界坐标): {np.round(self.target_rcm_world_pos, 6)}")
        print(f"   当前末端位置: {np.round(ee_pos, 6)}")
        print(f"   RCM到末端距离: {self.initial_ee_distance:.6f}m")
        
        return True

    def dual_constraint_ik(self, target_ee_direction, max_iter=30, tolerance=0.002, dt=0.016):
        """双约束IK：1)RCM点固定 2)末端按指定方向运动 - 添加平滑插值"""
        if self.target_rcm_world_pos is None:
            return False, float('inf'), float('inf')

        # 主臂关节ID（只控制这些关节）
        main_arm_ids = [self.joint_ids[name] for name in self.main_arm_joints 
                       if self.joint_ids[name] != -1]
        n_joints = len(main_arm_ids)
        
        best_qpos = self.data.qpos.copy()
        best_total_error = float('inf')
        
        # 获取当前关节位置
        current_joint_pos = np.array([self.data.qpos[jid] for jid in main_arm_ids])
        
        for iteration in range(max_iter):
            # 当前状态
            current_rcm_pos = self.data.site_xpos[self.rcm_site_id].copy()
            current_ee_pos = self.data.xpos[self.sg6_id].copy()
            
            # 约束1：RCM点位置误差
            rcm_error = self.target_rcm_world_pos - current_rcm_pos
            rcm_error_norm = np.linalg.norm(rcm_error)
            
            # 约束2：末端位置误差
            target_ee_pos = self.target_rcm_world_pos + self.initial_ee_distance * target_ee_direction
            ee_error = target_ee_pos - current_ee_pos
            ee_error_norm = np.linalg.norm(ee_error)
            
            total_error = rcm_error_norm + ee_error_norm
            
            # 更新最优解
            if total_error < best_total_error:
                best_total_error = total_error
                best_qpos = self.data.qpos.copy()
            
            # 检查收敛
            if rcm_error_norm < tolerance and ee_error_norm < tolerance:
                return True, rcm_error_norm, ee_error_norm
            
            # 计算雅可比矩阵
            # RCM点的雅可比
            J_rcm = np.zeros((3, self.model.nv))
            mujoco.mj_jacSite(self.model, self.data, J_rcm, None, self.rcm_site_id)
            J_rcm_main = J_rcm[:, main_arm_ids]
            
            # 末端的雅可比
            J_ee = np.zeros((3, self.model.nv))
            mujoco.mj_jacBodyCom(self.model, self.data, J_ee, None, self.sg6_id)
            J_ee_main = J_ee[:, main_arm_ids]
            
            # 组合约束
            # 权重：RCM约束更重要
            w_rcm = 2.0  # RCM约束权重
            w_ee = 1.0   # 末端约束权重
            
            J_combined = np.vstack([w_rcm * J_rcm_main, w_ee * J_ee_main])
            error_combined = np.hstack([w_rcm * rcm_error, w_ee * ee_error])
            
            # 使用阻尼最小二乘法求解
            damping = 0.01
            try:
                JTJ = J_combined.T @ J_combined
                JT_error = J_combined.T @ error_combined
                dq = np.linalg.solve(JTJ + damping**2 * np.eye(n_joints), JT_error)
                
                # 限制步长 - 更保守
                max_step = 0.02
                if np.linalg.norm(dq) > max_step:
                    dq = dq * max_step / np.linalg.norm(dq)
                
                # 计算目标关节位置
                target_joint_pos = current_joint_pos + 0.3 * dq  # 减小步长
                
                # 使用平滑插值更新关节位置
                smoothed_pos = self.smooth_joint_interpolation(target_joint_pos, dt)
                current_joint_pos = smoothed_pos
                
                # 应用关节限制
                self._apply_joint_limits()
                mujoco.mj_forward(self.model, self.data)
                
            except Exception as e:
                print(f"   IK求解异常: {e}")
                break
        
        # 使用最优解
        self.data.qpos[:] = best_qpos
        mujoco.mj_forward(self.model, self.data)
        return best_total_error < tolerance * 3, rcm_error_norm, ee_error_norm

    def _apply_joint_limits(self):
        """应用关节限制"""
        for name, joint_id in self.joint_ids.items():
            if joint_id != -1 and joint_id < self.model.nq:
                if hasattr(self.model, 'jnt_limited') and joint_id < len(self.model.jnt_limited):
                    jnt_limited = self.model.jnt_limited[joint_id]
                    if jnt_limited:
                        jnt_range = self.model.jnt_range[joint_id]
                        self.data.qpos[joint_id] = np.clip(
                            self.data.qpos[joint_id], 
                            jnt_range[0], 
                            jnt_range[1]
                        )

    def smooth_joint_interpolation(self, target_positions, dt):
        """平滑关节插值，避免突然跳跃"""
        main_arm_ids = [self.joint_ids[name] for name in self.main_arm_joints 
                       if self.joint_ids[name] != -1]
        
        current_positions = np.array([self.data.qpos[jid] for jid in main_arm_ids])
        
        if self.prev_joint_pos is None:
            self.prev_joint_pos = current_positions.copy()
        
        # 计算位置差
        position_diff = target_positions - current_positions
        
        # 限制角速度
        max_change = self.max_joint_velocity * dt
        position_diff = np.clip(position_diff, -max_change, max_change)
        
        # 应用平滑滤波 - 简单的指数移动平均
        alpha = 0.7  # 平滑系数 (0-1，越小越平滑)
        smoothed_diff = alpha * position_diff + (1 - alpha) * (current_positions - self.prev_joint_pos)
        
        # 更新关节位置
        new_positions = current_positions + smoothed_diff
        
        # 应用到仿真
        for i, joint_id in enumerate(main_arm_ids):
            if joint_id < len(self.data.qpos):
                self.data.qpos[joint_id] = new_positions[i]
        
        self.prev_joint_pos = new_positions.copy()
        return new_positions

    def run_surgical_rcm_motion(self, seconds=20.0, amp_deg=12.0, freq=0.15, dt=0.016):
        """运行真实手术RCM运动 - 优化流畅度和摆动幅度"""
        if not self.setup_rcm_constraint():
            return
        
        steps = int(seconds / dt)
        amp = np.deg2rad(amp_deg)
        
        # 获取初始末端方向
        initial_ee_pos = self.data.xpos[self.sg6_id].copy()
        initial_direction = (initial_ee_pos - self.target_rcm_world_pos) / self.initial_ee_distance
        
        print(f"\n🏥 开始真实手术RCM运动:")
        print(f"   摆动参数: 幅度={amp_deg}°, 频率={freq}Hz")
        print(f"   控制策略: 仅UR1-UR6协调运动")
        print(f"   约束目标: RCM点固定在 {np.round(self.target_rcm_world_pos, 4)}")
        print("="*80)
        
        success_count = 0
        rcm_drift_sum = 0
        ee_error_sum = 0
        
        for k in range(steps):
            t = k * dt
            
            # 生成圆锥运动
            alpha = amp * np.sin(2*np.pi*freq*t)
            beta = amp * np.cos(2*np.pi*freq*t)
            
            # 目标方向
            rotation = R.from_euler('xy', [alpha, beta])
            target_direction = rotation.apply(initial_direction)
            
            # 双约束IK求解 - 传入dt参数用于平滑
            success, rcm_error, ee_error = self.dual_constraint_ik(target_direction, max_iter=25, dt=dt)
            if success:
                success_count += 1
            
            rcm_drift_sum += rcm_error
            ee_error_sum += ee_error
            
            # 计算实际状态
            current_rcm = self.data.site_xpos[self.rcm_site_id]
            current_ee = self.data.xpos[self.sg6_id]
            actual_distance = np.linalg.norm(current_ee - current_rcm)
            distance_error = abs(actual_distance - self.initial_ee_distance)
            
            # 定期报告 - 降低输出频率避免信息过载
            if k % int(2.0/dt) == 0:  # 每2秒一次
                success_rate = success_count / max(k, 1) * 100
                avg_rcm_drift = rcm_drift_sum / max(k, 1)
                avg_ee_error = ee_error_sum / max(k, 1)
                
                print(f"[{t:5.2f}s] α={np.rad2deg(alpha):6.2f}°, β={np.rad2deg(beta):6.2f}°, "
                      f"RCM漂移={avg_rcm_drift:.5f}m, 距离={actual_distance:.4f}m, "
                      f"距离误差={distance_error:.5f}m, IK成功={success_rate:.1f}%")
            
            # 同步显示
            if self.viewer:
                self.viewer.sync()
                time.sleep(dt)
        
        # 最终统计
        final_success_rate = success_count / steps * 100
        final_rcm_drift = rcm_drift_sum / steps
        final_ee_error = ee_error_sum / steps
        
        final_rcm = self.data.site_xpos[self.rcm_site_id]
        final_ee = self.data.xpos[self.sg6_id]
        final_distance = np.linalg.norm(final_ee - final_rcm)
        
        rcm_total_drift = np.linalg.norm(final_rcm - self.target_rcm_world_pos)
        distance_accuracy = (1 - abs(final_distance - self.initial_ee_distance) / self.initial_ee_distance) * 100
        
        print("\n" + "="*80)
        print("🏥 真实手术RCM运动完成！")
        print(f"   IK成功率: {final_success_rate:.1f}%")
        print(f"   RCM点稳定性: {rcm_total_drift*1000:.2f}mm 漂移")
        print(f"   距离保持精度: {distance_accuracy:.1f}%")
        print(f"   最终RCM位置: {np.round(final_rcm, 6)}")
        print(f"   目标RCM位置: {np.round(self.target_rcm_world_pos, 6)}")
        print(f"   RCM固定效果: {'✅ 优秀' if rcm_total_drift < 0.005 else '⚠️  需改进'}")

    def close(self):
        """关闭仿真"""
        if self.viewer:
            self.viewer.close()


# ===================== 运行示例 =====================
if __name__ == "__main__":
    try:
        model_path = r"C:\Users\Lenovo\Desktop\URDF1\urdf\mjmodel.xml"
        robot = TrueSurgicalRCMController(model_path)
        
        print("🏥 真实手术RCM控制系统")
        print("="*60)
        
        # 初始化
        robot.move_to_initial_position()
        robot.execute_line_extension()
        
        # 启动viewer
        robot.viewer = launch_passive(robot.model, robot.data)
        
        print("\n👁️  优化观察要点:")
        print("   🔴 红色RCM球应该保持完全静止")
        print("   🤖 UR1-UR6主臂协调运动幅度更大")
        print("   📏 末端执行器做大幅度圆锥运动")
        print("   ⚡ 60FPS流畅仿真体验")
        
        # 执行真实手术RCM控制 - 超平滑参数
        robot.run_surgical_rcm_motion(
            seconds=30.0,   # 30秒展示
            amp_deg=18.0,   # 18度大幅摆动
            freq=0.08,      # 0.08Hz超慢频率，观察平滑运动
            dt=0.012        # 12ms = ~83FPS 超流畅体验
        )
        
        input("\n按回车键结束...")
        
    except Exception as e:
        print(f"❌ 错误: {str(e)}")
        import traceback
        traceback.print_exc()
    finally:
        if 'robot' in locals():
            robot.close()