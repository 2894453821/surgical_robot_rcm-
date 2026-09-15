import time
import numpy as np
import mujoco
from mujoco.viewer import launch_passive
from scipy.spatial.transform import Rotation as R

class WorkingDualCircleRCM:
    def __init__(self, model_path):
        """真正能动的双圆面约束RCM控制器（含插值平滑）"""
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
        
        # 关键体/site ID
        self.sg6_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "sg6_Link")
        self.rcm_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rcm_site")
        self.rcm_a_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rcm_a_site")
        
        # 儿童鼻孔参数
        self.cylinder_radius = 0.020  # 12mm
        
        # 圆柱空间参数
        self.axis_unit = None
        self.axis_length = None
        self.top_circle_center = None
        self.bottom_circle_center = None
        self.initial_tool_direction = None  # 初始杆方向
        self.tool_length = None  # 杆长度
        
        # 初始配置
        self.start_joint_config = [0.0314, -0.88, -0.628, 0.314, -1.51, 0,
                                     0, 0, 0, 0, 0, 0, 0, 0]
        self.end_joint_config = [0.0314, -0.88, -0.628, 0.314, -1.51, 0,
                                     0.1, 0, 0, 0, 0, 0, 0, 0]
        
        self.main_arm_joints = ["uR1", "uR2", "uR3", "uR4", "uR5", "uR6"]
        self.main_arm_ids = [self.joint_ids[n] for n in self.main_arm_joints if self.joint_ids[n] != -1]
        
        # 插值参数（可调节）
        self.ik_step_divisor = 3  # 关节增量拆分步数（越大越丝滑，建议2-5）
        self.waypoint_interval = 0.05  # 期望方向关键帧间隔（秒，越小越平滑）
        
        print(" 工作版双圆面约束RCM控制器（含插值平滑）")
        print(f"   鼻孔约束半径: {self.cylinder_radius*1000:.1f}mm")
        print(f"   插值参数：关节分步={self.ik_step_divisor}步，关键帧间隔={self.waypoint_interval}s")
    
    def move_to_initial_position(self):
        """移动到初始位置（添加关节插值）"""
        # 生成初始位置插值轨迹
        init_steps = 100  # 初始移动插值步数
        init_trajectory = np.linspace(
            [self.data.qpos[jid] for jid in self.joint_ids.values() if jid != -1],
            self.start_joint_config,
            init_steps
        )
        
        for config in init_trajectory:
            idx = 0
            for name in self.joint_names:
                jid = self.joint_ids[name]
                if jid != -1:
                    self.data.qpos[jid] = config[idx]
                    idx += 1
            mujoco.mj_forward(self.model, self.data)
            if self.viewer:
                self.viewer.sync()
            time.sleep(0.005)
        
        mujoco.mj_forward(self.model, self.data)
        print(f"初始sg6位置: {np.round(self.data.xpos[self.sg6_id], 6)}")
    
    def execute_line_extension(self, steps=150, duration=3.0):
        """执行line关节伸长（优化插值）"""
        print(" 执行line关节伸长...")
        # 用numpy批量生成插值轨迹，更高效
        trajectory = np.linspace(self.start_joint_config, self.end_joint_config, steps+1)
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
        print(f"line伸长完成！")
    
    def setup_dual_circle_constraint(self):
        """建立双圆面约束并记录初始状态"""
        if self.rcm_site_id == -1 or self.rcm_a_site_id == -1:
            print("❌ 未找到rcm_site或rcm_a_site")
            return False
        
        # 读取圆柱定义
        self.top_circle_center = self.data.site_xpos[self.rcm_site_id].copy()
        self.bottom_circle_center = self.data.site_xpos[self.rcm_a_site_id].copy()
        
        axis_vec = self.top_circle_center - self.bottom_circle_center
        self.axis_length = np.linalg.norm(axis_vec)
        self.axis_unit = axis_vec / self.axis_length
        
        # 记录初始杆的方向和长度
        initial_top = self.data.site_xpos[self.rcm_site_id].copy()
        initial_bottom = self.data.site_xpos[self.rcm_a_site_id].copy()
        tool_vec = initial_top - initial_bottom
        self.tool_length = np.linalg.norm(tool_vec)
        self.initial_tool_direction = tool_vec / self.tool_length
        
        print(f" 双圆面约束建立:")
        print(f"   顶圆中心: {np.round(self.top_circle_center, 5)}")
        print(f"   底圆中心: {np.round(self.bottom_circle_center, 5)}")
        print(f"   圆半径: {self.cylinder_radius*1000:.1f}mm")
        print(f"   杆长度: {self.tool_length*1000:.1f}mm")
        print(f"   初始方向: {np.round(self.initial_tool_direction, 3)}")
        return True
    
    def project_to_circle(self, point, circle_center):
        """将点投影到圆面内"""
        vec_to_point = point - circle_center
        projection_on_axis = np.dot(vec_to_point, self.axis_unit)
        planar_vec = vec_to_point - projection_on_axis * self.axis_unit
        
        dist = np.linalg.norm(planar_vec)
        if dist > self.cylinder_radius:
            planar_vec = planar_vec * (self.cylinder_radius / dist)
        
        return circle_center + planar_vec
    
    def compute_target_endpoints(self, desired_tool_direction):
        """基于期望杆方向计算两端点的理想位置"""
        # 计算杆中点的参考位置（圆柱轴中点）
        cylinder_midpoint = (self.top_circle_center + self.bottom_circle_center) / 2
        
        # 基于期望方向计算两端点的理想位置
        half_length = self.tool_length / 2
        ideal_top = cylinder_midpoint + half_length * desired_tool_direction
        ideal_bottom = cylinder_midpoint - half_length * desired_tool_direction
        
        # 投影到各自的圆面内
        target_top = self.project_to_circle(ideal_top, self.top_circle_center)
        target_bottom = self.project_to_circle(ideal_bottom, self.bottom_circle_center)
        
        return target_top, target_bottom
    
    def dual_circle_ik_with_pose(self, desired_tool_direction, max_iter=20, tolerance=0.003):
        """改进的IK：基于期望姿态（含关节分步更新）"""
        n_joints = len(self.main_arm_ids)
        
        # 计算目标端点位置
        target_top, target_bottom = self.compute_target_endpoints(desired_tool_direction)
        
        for iteration in range(max_iter):
            # 获取当前端点位置
            current_top = self.data.site_xpos[self.rcm_site_id].copy()
            current_bottom = self.data.site_xpos[self.rcm_a_site_id].copy()
            
            # 计算误差
            error_top = target_top - current_top
            error_bottom = target_bottom - current_bottom
            total_error = np.concatenate([error_top, error_bottom])
            err_norm = np.linalg.norm(total_error)
            
            if err_norm < tolerance:
                return True, err_norm
            
            # 双点雅可比
            J_top = np.zeros((3, self.model.nv))
            J_bottom = np.zeros((3, self.model.nv))
            mujoco.mj_jacSite(self.model, self.data, J_top, None, self.rcm_site_id)
            mujoco.mj_jacSite(self.model, self.data, J_bottom, None, self.rcm_a_site_id)
            
            J_top_main = J_top[:, self.main_arm_ids]
            J_bottom_main = J_bottom[:, self.main_arm_ids]
            J_stacked = np.vstack([J_top_main, J_bottom_main])
            
            # 阻尼最小二乘
            damping = 0.06
            dq = np.linalg.solve(
                J_stacked.T @ J_stacked + damping**2 * np.eye(n_joints),
                J_stacked.T @ total_error
            )
            
            # 关节增量拆分（核心插值：分步更新）
            dq_step = dq / self.ik_step_divisor
            dq_step = np.clip(dq_step, -0.2, 0.2)  # 单步增量限制，避免抖动
            
            for _ in range(self.ik_step_divisor):
                for i, jid in enumerate(self.main_arm_ids):
                    self.data.qpos[jid] += dq_step[i]
                mujoco.mj_forward(self.model, self.data)
        
        return False, err_norm
    
    def generate_smooth_direction_trajectory(self, seconds, amp_deg, freq, dt):
        """生成平滑的期望方向轨迹（关键帧插值）"""
        # 生成关键帧时间点
        waypoint_times = np.arange(0, seconds, self.waypoint_interval)
        waypoint_directions = []
        
        amp = np.deg2rad(amp_deg)
        # 计算所有关键帧的期望方向
        for t in waypoint_times:
            alpha = amp * np.sin(2*np.pi*freq*t)
            beta = amp * np.cos(2*np.pi*freq*t)
            rotation = R.from_euler('xy', [alpha, beta])
            waypoint_dir = rotation.apply(self.initial_tool_direction)
            waypoint_directions.append(waypoint_dir)
        
        # 生成每帧的插值方向
        frame_directions = []
        total_frames = int(seconds / dt)
        frame_times = np.linspace(0, seconds, total_frames)
        
        for t in frame_times:
            # 找到当前帧所在的关键帧区间
            if t >= waypoint_times[-1]:
                frame_dir = waypoint_directions[-1]
            else:
                idx = np.where(waypoint_times <= t)[0][-1]
                t0, t1 = waypoint_times[idx], waypoint_times[idx+1]
                dir0, dir1 = waypoint_directions[idx], waypoint_directions[idx+1]
                # 线性插值
                alpha = (t - t0) / (t1 - t0)
                frame_dir = (1 - alpha) * dir0 + alpha * dir1
                # 归一化方向向量
                frame_dir = frame_dir / np.linalg.norm(frame_dir)
            frame_directions.append(frame_dir)
        
        return frame_directions
    
    def run_nasal_motion_with_pose(self, seconds=30.0, amp_deg=8.0, freq=0.3, dt=0.002):
        """运行经鼻入路运动（基于姿态控制+双插值）"""
        if not self.setup_dual_circle_constraint():
            return
        
        # 预生成平滑的期望方向轨迹（关键帧插值）
        print(" 生成平滑运动轨迹...")
        frame_directions = self.generate_smooth_direction_trajectory(seconds, amp_deg, freq, dt)
        steps = len(frame_directions)
        
        print(f"\n 开始经鼻入路运动（姿态控制+双插值）:")
        print(f"   摆动幅度: {amp_deg}°")
        print(f"   运动频率: {freq}Hz")
        print(f"   总帧数: {steps}")
        print("="*80)
        
        success_count = 0
        for k in range(steps):
            t = k * dt
            # 获取插值后的期望方向
            desired_direction = frame_directions[k]
            
            # 使用改进的IK（含关节分步更新）
            success, err = self.dual_circle_ik_with_pose(desired_direction)
            
            if success:
                success_count += 1
            
            # 降低打印频率（每2秒打印1次）
            if k % int(2.0/dt) == 0:
                top_pos = self.data.site_xpos[self.rcm_site_id]
                bottom_pos = self.data.site_xpos[self.rcm_a_site_id]
                
                # 计算实际偏差
                top_vec = top_pos - self.top_circle_center
                top_planar = top_vec - np.dot(top_vec, self.axis_unit) * self.axis_unit
                top_dist = np.linalg.norm(top_planar)
                
                bottom_vec = bottom_pos - self.bottom_circle_center
                bottom_planar = bottom_vec - np.dot(bottom_vec, self.axis_unit) * self.axis_unit
                bottom_dist = np.linalg.norm(bottom_planar)
                
                # 计算杆的实际方向
                actual_tool_vec = top_pos - bottom_pos
                actual_dir = actual_tool_vec / np.linalg.norm(actual_tool_vec)
                angle_error = np.rad2deg(np.arccos(np.clip(
                    np.dot(actual_dir, desired_direction), -1, 1
                )))
                
                violation = "✅" if (top_dist <= self.cylinder_radius*1.02 and 
                                   bottom_dist <= self.cylinder_radius*1.02) else "⚠️"
                
                print(f"[{t:5.2f}s] α={np.rad2deg(np.arcsin(desired_direction[0])):6.2f}°, "
                      f"β={np.rad2deg(np.arccos(desired_direction[1])):6.2f}°, "
                      f"顶={top_dist*1000:.2f}mm, 底={bottom_dist*1000:.2f}mm, "
                      f"角度误差={angle_error:.2f}° {violation}")
            
            if self.viewer:
                self.viewer.sync()
            time.sleep(dt)
        
        success_rate = 100 * success_count / steps
        print(f"\n🏁 运动完成！成功率: {success_rate:.1f}%")
        print(f"   运动已通过双插值优化，更丝滑无卡顿！")
    
    def close(self):
        if self.viewer:
            self.viewer.close()


# ===================== 运行示例 =====================
if __name__ == "__main__":
    try:
        model_path = r"/home/lmy/urdf1/urdf/mjmodel.xml"
        robot = WorkingDualCircleRCM(model_path)
        
        print(" 工作版经鼻入路RCM控制（插值平滑版）")
        print("="*60)
        
        robot.move_to_initial_position()
        robot.execute_line_extension()
        
        robot.viewer = launch_passive(robot.model, robot.data)
        
        # 运行插值优化后的运动
        robot.run_nasal_motion_with_pose(
            seconds=30.0,
            amp_deg=18.0,
            freq=0.6,
            dt=0.006
        )
        
        input("\n按回车键结束...")
    
    except Exception as e:
        print(f" 错误: {str(e)}")
        import traceback
        traceback.print_exc()
    finally:
        if 'robot' in locals():
            robot.close()