import mujoco
import numpy as np
from mujoco import viewer
import pinocchio
from numpy.linalg import norm, solve, inv
import time
from collections import deque

# ================= 配置路径 =================
URDF_FILENAME = '/home/lmy/urdf1/urdf/urdf1.urdf'
XML_FILENAME = '/home/lmy/urdf1/urdf/mjmodel.xml'

# ================= 1. 初始化 =================
pin_model = pinocchio.buildModelFromUrdf(URDF_FILENAME)
pin_data = pin_model.createData()

# ================= 2. 数学工具 =================
def get_frame_jacobian(model, data, frame_id, q):
    pinocchio.forwardKinematics(model, data, q)
    pinocchio.updateFramePlacements(model, data)
    pos = data.oMf[frame_id].translation.copy()
    rot = data.oMf[frame_id].rotation.copy()
    J_6d = pinocchio.computeFrameJacobian(model, data, q, frame_id, 
                                          pinocchio.ReferenceFrame.LOCAL_WORLD_ALIGNED)
    return pos, rot, J_6d[:3, :], J_6d[3:, :]

def align_vector_to_z(v_target):
    v_target = v_target / np.linalg.norm(v_target)
    z_axis = np.array([0, 0, 1])
    if np.allclose(v_target, z_axis): return np.eye(3)
    if np.allclose(v_target, -z_axis): return np.diag([1, -1, -1])
    axis = np.cross(z_axis, v_target)
    angle = np.arccos(np.dot(z_axis, v_target))
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)

def weighted_pinv(J, weights, damp=1e-3):
    n_row = J.shape[0]
    weights = np.maximum(weights, 1e-6)
    W_inv = np.diag(1.0 / weights)
    JWJt = J @ W_inv @ J.T
    H = JWJt + damp * np.eye(n_row)
    return W_inv @ J.T @ inv(H)

# ================= 3. IK 算法 =================
def solve_trocar_ik_final(current_q, target_pos_world, target_rot_world, 
                          cyl_top_world, cyl_btm_world, cyl_radius, 
                          is_fine_mode, model=pin_model, data=pin_data):
    q = current_q.copy()
    dt = 0.005
    
    vec_cyl = cyl_top_world - cyl_btm_world
    height = norm(vec_cyl)
    if height < 1e-5: return q, "Error", 0
    
    base_id = model.getFrameId("xz_Link")
    tip_id = model.getFrameId("fix_Link")
    nq = model.nq
    
    joint_weights = np.ones(nq)
    
    if is_fine_mode:
        joint_weights[0:6] = 1000.0
        joint_weights[6:] = 0.1
    else:
        joint_weights[0:6] = 0.1
        joint_weights[6:] = 2.0     

    K_pos, K_rot, K_wall, damp = 6.0, 0.0, 80.0, 1e-3
    lever_trigger_dist, K_lever = 0.005, 8.0               
    debug_status = "Free"

    for _ in range(10): 
        p_base, _, J_base_pos, _ = get_frame_jacobian(model, data, base_id, q)
        p_tip, R_tip, J_tip_pos, J_tip_rot = get_frame_jacobian(model, data, tip_id, q)
        
        constraint_J_rows = []
        constraint_v_rows = []
        lever_vel_base = np.zeros(3)

        vec_shaft = p_tip - p_base
        len_shaft = norm(vec_shaft)
        if len_shaft > 1e-4:
            u_shaft = vec_shaft / len_shaft
            check_points = [cyl_btm_world, cyl_top_world]
            for p_fixed_center in check_points:
                vec_base_to_center = p_fixed_center - p_base
                k = np.dot(vec_base_to_center, u_shaft)
                p_on_shaft = p_base + k * u_shaft
                vec_diff = p_on_shaft - p_fixed_center
                dist_error = norm(vec_diff)
                safe_radius = cyl_radius - 0.002
                
                if dist_error > safe_radius:
                    debug_status = "WALL HIT"
                    alpha = k / len_shaft
                    J_on_shaft = (1.0 - alpha) * J_base_pos + alpha * J_tip_pos
                    u_push = -vec_diff / dist_error
                    v_req = K_wall * (dist_error - safe_radius)
                    constraint_J_rows.append(u_push.T @ J_on_shaft)
                    constraint_v_rows.append(v_req)

            if not is_fine_mode:
                vec_b2c = cyl_btm_world - p_base
                k_btm = np.dot(vec_b2c, u_shaft)
                p_on_shaft_btm = p_base + k_btm * u_shaft
                dist_btm = norm(p_on_shaft_btm - cyl_btm_world)
                dist_to_wall = cyl_radius - dist_btm
                if 0 < dist_to_wall < lever_trigger_dist and dist_btm > 1e-6:
                     debug_status = "LEVER"
                     u_out = (p_on_shaft_btm - cyl_btm_world) / dist_btm
                     lever_vel_base = -u_out * K_lever * (1.0 - dist_to_wall / lever_trigger_dist)

        if len(constraint_J_rows) > 0:
            J1 = np.vstack(constraint_J_rows)
            v1 = np.array(constraint_v_rows)
            J1_pinv = weighted_pinv(J1, joint_weights, damp=1e-4)
            dq1 = J1_pinv @ v1
            P_null = np.eye(nq) - J1_pinv @ J1
        else:
            dq1 = np.zeros(nq)
            P_null = np.eye(nq)
            if debug_status == "WALL HIT": pass 
            else: debug_status = "Free"

        e_pos = target_pos_world - p_tip
        if norm(e_pos) > 0.02: e_pos = e_pos / norm(e_pos) * 0.02
        
        R_err = target_rot_world @ R_tip.T
        e_rot = pinocchio.log3(R_err)
        
        v_aug = np.concatenate([K_pos*e_pos, K_rot*e_rot, lever_vel_base])
        J_aug = np.vstack([J_tip_pos, J_tip_rot, J_base_pos])
        
        J2_proj = J_aug @ P_null
        rhs = v_aug - J_aug @ dq1
        H = J2_proj.T @ J2_proj + np.diag(joint_weights * damp)
        g = J2_proj.T @ rhs
        dq2 = solve(H, g)
        
        dq_total = dq1 + P_null @ dq2
        dq_total = np.clip(dq_total, -0.5, 0.5)
        q = pinocchio.integrate(model, q, dq_total * dt)
        q = np.minimum(np.maximum(q, model.lowerPositionLimit), model.upperPositionLimit)

    return q, debug_status, norm(target_pos_world - p_tip)

# ================= 4. Viewer 类 =================

class CustomViewer:
    def __init__(self, model, data, q0, world_offset):
        self.model = model
        self.data = data
        self.world_offset = world_offset 
        self.q0 = q0.copy()
        self.q = q0.copy()
        self.cyl_radius = 0.02
        self.last_print_time = 0.0
        self.is_fine_mode = False

        self.data.qpos[:len(q0)] = self.q
        mujoco.mj_forward(self.model, self.data)
        
        # 记录末端Frame ID
        self.tip_id_pin = pin_model.getFrameId("fix_Link")
        
        pinocchio.forwardKinematics(pin_model, pin_data, self.q)
        pinocchio.updateFramePlacements(pin_model, pin_data)
        
        self.center_pos = pin_data.oMf[self.tip_id_pin].translation.copy()
        self.fixed_rot = pin_data.oMf[self.tip_id_pin].rotation.copy()
        
        self.circle_radius = 0.02   
        self.circle_speed = 1.0     
        
        self.traj_points = deque(maxlen=1000)

        # 获取圆柱体位置
        id_top = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "cyl_top")
        id_btm = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "cyl_bottom")
        if id_top != -1:
            self.fixed_p_top_mj = self.data.site_xpos[id_top].copy()
            self.fixed_p_btm_mj = self.data.site_xpos[id_btm].copy()
        else:
            self.fixed_p_top_mj = np.array([0,0,0.5])
            self.fixed_p_btm_mj = np.array([0,0,0.3]) 
        self.fixed_p_top_pin = self.fixed_p_top_mj - self.world_offset
        self.fixed_p_btm_pin = self.fixed_p_btm_mj - self.world_offset

        print("\n=== 初始化 Viewer... ===")
        self.handle = viewer.launch_passive(model, data, key_callback=self.key_callback)
        self.handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTFORCE] = 0
        self.handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTOBJ] = 0
        print(">>> 自动画圆模式 (YZ平面 + 黄色轨迹拖尾)。")

    def key_callback(self, keycode):
        if keycode == 98 or keycode == 66: # B
            self.is_fine_mode = not self.is_fine_mode
            print(f">>> 模式切换: {self.is_fine_mode}")

    def draw_cylinder(self, p_start, p_end, radius, status, is_fine):
        center = (p_start + p_end) / 2.0
        vec = p_end - p_start
        height = np.linalg.norm(vec)
        if height < 1e-6: return
        R_mat = align_vector_to_z(vec)
        self.handle.user_scn.ngeom += 1
        geom_id = self.handle.user_scn.ngeom - 1
        
        if status == "WALL HIT": rgba = np.array([1.0, 0.2, 0.2, 0.5]) 
        elif is_fine: rgba = np.array([0.2, 1.0, 0.2, 0.3]) 
        elif status == "LEVER": rgba = np.array([1.0, 0.8, 0.0, 0.4]) 
        else: rgba = np.array([0.2, 0.6, 1.0, 0.3]) 

        mujoco.mjv_initGeom(
            self.handle.user_scn.geoms[geom_id],
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=np.array([radius, height / 2.0, 0]),
            pos=center, mat=R_mat.flatten(), rgba=rgba
        )

    def draw_trajectory(self):
        # 黄色半透明
        rgba = np.array([1.0, 1.0, 0.0, 0.5]) 
        
        for point in self.traj_points:
            self.handle.user_scn.ngeom += 1
            geom_id = self.handle.user_scn.ngeom - 1
            mujoco.mjv_initGeom(
                self.handle.user_scn.geoms[geom_id],
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=np.array([0.002, 0, 0]), 
                pos=point,
                mat=np.eye(3).flatten(),
                rgba=rgba
            )

    def run_loop(self):
        dt = 0.01 
        
        while self.handle.is_running():
            step_start = time.time() 

            self.data.time += dt
            t = self.data.time
            
            # --- YZ 平面画圆 ---
            offset_y = self.circle_radius * np.cos(self.circle_speed * t)
            offset_z = self.circle_radius * np.sin(self.circle_speed * t)
            target_pos = self.center_pos + np.array([0.0, offset_y, offset_z])
            
            # IK 解算
            q_sol, status, err = solve_trocar_ik_final(
                self.q, target_pos, self.fixed_rot,
                self.fixed_p_top_pin, self.fixed_p_btm_pin, self.cyl_radius,
                self.is_fine_mode 
            )
            
            self.q = q_sol
            self.data.qpos[:len(self.q)] = self.q
            self.data.qvel[:] = 0 

            # --- [修复点] 记录轨迹逻辑 ---
            # 必须使用 Pinocchio 的全局对象，不能用 self.model (MuJoCo)
            pinocchio.forwardKinematics(pin_model, pin_data, self.q)  # <--- 已修复
            pinocchio.updateFramePlacements(pin_model, pin_data)      # <--- 已修复
            
            # 从 Pinocchio 获取坐标
            actual_pos_pin = pin_data.oMf[self.tip_id_pin].translation # <--- 已修复
            # 转换到 MuJoCo
            actual_pos_mj = actual_pos_pin + self.world_offset
            
            self.traj_points.append(actual_pos_mj)

            # --- 绘图 ---
            self.handle.user_scn.ngeom = 0 
            self.draw_cylinder(self.fixed_p_btm_mj, self.fixed_p_top_mj, 
                               self.cyl_radius, status, self.is_fine_mode)
            self.draw_trajectory()

            mujoco.mj_forward(self.model, self.data)
            self.handle.sync()
            
            if t - self.last_print_time >= 0.5:
                print(f"Time: {t:.2f}s | dY: {offset_y*1000:.1f}mm | dZ: {offset_z*1000:.1f}mm | Status: {status}")
                self.last_print_time = t

            time_until_next_step = dt - (time.time() - step_start)
            if time_until_next_step > 0:
                time.sleep(time_until_next_step)

# ================= 5. 主程序 =================
if __name__ == '__main__':
    mj_model = mujoco.MjModel.from_xml_path(XML_FILENAME)
    mj_data = mujoco.MjData(mj_model)

    end_joint_config = np.array([
        0.0314, -0.88, -0.628, 0.314, -1.51, 0,
        0.1, 0, 0, 0, 0, 0, 0, 0
    ], dtype=float)
    
    mj_data.qpos[:pin_model.nq] = end_joint_config
    mujoco.mj_forward(mj_model, mj_data) 
    
    pinocchio.forwardKinematics(pin_model, pin_data, end_joint_config)
    pinocchio.updateFramePlacements(pin_model, pin_data)

    mj_body_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, 'sg6_Link')
    pin_frame_id = pin_model.getFrameId("sg6_Link")
    world_offset = mj_data.xpos[mj_body_id] - pin_data.oMf[pin_frame_id].translation

    print(">>> 启动修正版画圆代码 (修复变量名错误)")
    viewer_app = CustomViewer(mj_model, mj_data, end_joint_config, world_offset)
    
    viewer_app.handle.cam.lookat = viewer_app.fixed_p_btm_mj
    viewer_app.handle.cam.distance = 0.8
    viewer_app.handle.cam.elevation = -20
    
    viewer_app.run_loop()