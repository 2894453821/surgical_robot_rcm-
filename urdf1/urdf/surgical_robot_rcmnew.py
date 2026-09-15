import mujoco
import numpy as np
from mujoco import viewer
import pinocchio
from numpy.linalg import norm, solve, inv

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
    W_inv = np.diag(1.0 / weights)
    JWJt = J @ W_inv @ J.T
    H = JWJt + damp * np.eye(n_row)
    return W_inv @ J.T @ inv(H)

# ================= 3. IK 算法 (修改点：全身无限长约束) =================
def solve_trocar_ik_final(current_q, target_pos_world, target_rot_world, 
                          cyl_top_world, cyl_btm_world, cyl_radius, 
                          is_fine_mode, model=pin_model, data=pin_data):
    q = current_q.copy()
    dt = 0.005
    
    # 算出圆柱的轴向供参考（虽然主要用点到直线距离）
    vec_cyl = cyl_top_world - cyl_btm_world
    height = norm(vec_cyl)
    if height < 1e-5: return q, "Error", 0
    
    base_id = model.getFrameId("xz_Link")
    tip_id = model.getFrameId("fix_Link")

    nq = model.nq
    joint_weights = np.ones(nq)
    
    # --- 权重修改：为了让约束生效，必须降低 UR 的权重 ---
    if is_fine_mode:
        joint_weights[0:6] = 1.0e10 # 锁死 UR
        joint_weights[6:] = 0.5     # Tool 灵活
    else:
        joint_weights[0:6] = 30   # [修改] 降低 UR 权重，允许它为了满足约束而摆动
        joint_weights[6:] = 0.5

    K_pos, K_rot, K_wall, damp = 4.0, 2.0, 60.0, 2e-2
    lever_trigger_dist, K_lever = 0.005, 8.0               
    debug_status = "Free"

    for _ in range(2): 
        # 获取当前帧的状态
        p_base, _, J_base_pos, _ = get_frame_jacobian(model, data, base_id, q)
        p_tip, R_tip, J_tip_pos, J_tip_rot = get_frame_jacobian(model, data, tip_id, q)
        
        constraint_J_rows = []
        constraint_v_rows = []
        lever_vel_base = np.zeros(3)

        # --- [核心修改] 1. 构建无限长直杆向量 ---
        vec_shaft = p_tip - p_base
        len_shaft = norm(vec_shaft)
        if len_shaft < 1e-4: continue
        u_shaft = vec_shaft / len_shaft # 杆子的单位方向向量

        # --- [核心修改] 2. 双环约束检测 (Bottom & Top) ---
        # 不再检测 Tip 是否在高度范围内，而是检测杆子直线是否穿过这两个圆心
        check_points = [cyl_btm_world, cyl_top_world]
        
        for p_fixed_center in check_points:
            # 计算圆心在杆子直线上的投影点位置 k (p_proj = p_base + k * u)
            vec_base_to_center = p_fixed_center - p_base
            k = np.dot(vec_base_to_center, u_shaft)
            
            # 杆子上离这个圆心最近的虚拟点
            p_on_shaft = p_base + k * u_shaft
            
            # 计算偏差向量 (从虚拟点指向圆心，或者反过来)
            # 这里向量方向：从 杆子 垂直指向 圆心
            # 实际上我们需要把它推回圆心，所以误差向量 = 圆心 - 杆子
            # 但为了计算距离，先算 diff
            vec_diff = p_on_shaft - p_fixed_center
            dist_error = norm(vec_diff)
            
            # 如果偏差超过半径 (留2mm缓冲)，说明撞壁了
            safe_radius = cyl_radius - 0.002
            
            if dist_error > safe_radius:
                debug_status = "WALL HIT"
                
                # 计算这个虚拟点 (p_on_shaft) 的雅可比
                # 线性插值公式: J_virtual = (1-alpha)*J_base + alpha*J_tip
                alpha = k / len_shaft
                J_on_shaft = (1.0 - alpha) * J_base_pos + alpha * J_tip_pos
                
                # 计算推回方向 (指向圆心)
                u_push = -vec_diff / dist_error
                
                # 构建约束行
                # v_req = K * (当前距离 - 安全距离)
                penetration = dist_error - safe_radius
                v_req = K_wall * penetration
                
                constraint_J_rows.append(u_push.T @ J_on_shaft)
                constraint_v_rows.append(v_req)

        # --- [保留] 杠杆效应逻辑 (可选保留，稍微调整判断条件) ---
        # 如果你想保留之前的杠杆手感，可以用其中一个圆环(比如Bottom)来触发
        if not is_fine_mode:
            # 简单复用上面的计算结果 (针对 Bottom)
            vec_b2c = cyl_btm_world - p_base
            k_btm = np.dot(vec_b2c, u_shaft)
            p_on_shaft_btm = p_base + k_btm * u_shaft
            dist_btm = norm(p_on_shaft_btm - cyl_btm_world)
            
            dist_to_wall = cyl_radius - dist_btm
            if 0 < dist_to_wall < lever_trigger_dist:
                 debug_status = "LEVER"
                 # 方向：杆子偏离圆心的方向
                 if dist_btm > 1e-6:
                     u_out = (p_on_shaft_btm - cyl_btm_world) / dist_btm
                     intensity = 1.0 - (dist_to_wall / lever_trigger_dist)
                     # 反向移动基座
                     lever_vel_base = -u_out * K_lever * intensity

        # --- 3. 求解 IK (保持原有架构) ---
        if len(constraint_J_rows) > 0:
            J1 = np.vstack(constraint_J_rows)
            v1 = np.array(constraint_v_rows)
            J1_pinv = weighted_pinv(J1, joint_weights, damp=1e-3)
            dq1 = J1_pinv @ v1
            P_null = np.eye(nq) - J1_pinv @ J1
        else:
            dq1 = np.zeros(nq)
            P_null = np.eye(nq)
            if debug_status == "WALL HIT": pass 
            else: debug_status = "Free"

        e_pos = target_pos_world - p_tip
        if norm(e_pos) > 0.05: e_pos = e_pos / norm(e_pos) * 0.05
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
        dq_total = np.clip(dq_total, -1.2, 1.2)
        q = pinocchio.integrate(model, q, dq_total * dt)
        q = np.minimum(np.maximum(q, model.lowerPositionLimit), model.upperPositionLimit)

    return q, debug_status, norm(e_pos)

# ================= 4. Viewer 类 (带调试) =================

class CustomViewer:
    def __init__(self, model, data, q0, target_id, world_offset):
        self.model = model
        self.data = data
        self.target_id = target_id      
        self.world_offset = world_offset 
        self.q0 = q0.copy()
        self.q = q0.copy()
        self.cyl_radius = 0.015 
        self.last_print_time = 0.0
        self.is_fine_mode = False

        self.data.qpos[:len(q0)] = self.q
        mujoco.mj_forward(self.model, self.data)
        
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

        # 启动 Viewer 并绑定回调
        print("\n=== 初始化 Viewer... ===")
        self.handle = viewer.launch_passive(
            model, 
            data, 
            key_callback=self.key_callback
        )
        self.handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTFORCE] = 0
        self.handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTOBJ] = 0
        
        print(">>> Viewer 已启动。")
        print("⚠️ 请现在用鼠标【点击一次仿真画面】，确保它接收键盘输入！")
        print("⚠️ 然后按下 'B' 键，看控制台有没有反应。")

    def key_callback(self, keycode):
        # ★★★ 调试打印：显示任何按下的键 ★★★
        try:
            char_pressed = chr(keycode)
        except:
            char_pressed = "?"
            
        print(f"[DEBUG] 检测到按键 | 数值: {keycode} | 字符: '{char_pressed}'")

        # 检测 'b' (98) 或者 'B' (66)
        if keycode == 98 or keycode == 66:
            self.is_fine_mode = not self.is_fine_mode
            mode_str = "🔒 精细模式 (UR锁定)" if self.is_fine_mode else "🕹️ 粗调模式 (UR配合)"
            print(f">>> 模式切换成功: {mode_str}")

    def draw_cylinder(self, p_start, p_end, radius, status, is_fine):
        center = (p_start + p_end) / 2.0
        vec = p_end - p_start
        height = np.linalg.norm(vec)
        if height < 1e-6: return
        R_mat = align_vector_to_z(vec)
        self.handle.user_scn.ngeom += 1
        geom_id = self.handle.user_scn.ngeom - 1
        
        if status == "WALL HIT":
            rgba = np.array([1.0, 0.2, 0.2, 0.5]) 
        elif is_fine:
            rgba = np.array([0.2, 1.0, 0.2, 0.3]) # 绿色
        elif status == "LEVER":
            rgba = np.array([1.0, 0.8, 0.0, 0.4]) 
        else:
            rgba = np.array([0.2, 0.6, 1.0, 0.3]) # 蓝色

        mujoco.mjv_initGeom(
            self.handle.user_scn.geoms[geom_id],
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=np.array([radius, height / 2.0, 0]),
            pos=center, mat=R_mat.flatten(), rgba=rgba
        )

    def run_loop(self):
        while self.handle.is_running():
            mujoco.mj_forward(self.model, self.data)

            target_pos = self.data.xpos[self.target_id] - self.world_offset
            target_rot = self.data.xmat[self.target_id].reshape(3, 3)
            
            q_sol, status, err = solve_trocar_ik_final(
                self.q, target_pos, target_rot,
                self.fixed_p_top_pin, self.fixed_p_btm_pin, self.cyl_radius,
                self.is_fine_mode 
            )
            
            self.q = q_sol
            self.data.qpos[:len(self.q)] = self.q
            self.data.qvel[:] = 0
            
            self.handle.user_scn.ngeom = 0 
            self.draw_cylinder(self.fixed_p_btm_mj, self.fixed_p_top_mj, 
                               self.cyl_radius, status, self.is_fine_mode)

            if self.data.time - self.last_print_time >= 1.0:
                mode_icon = "🔒" if self.is_fine_mode else "🕹️"
                status_icon = "💥" if status == "WALL HIT" else ("⚖️" if status=="LEVER" else "✨")
                print(f"{mode_icon} {status_icon} Status: {status} | Err: {err*1000:.1f}mm")
                self.last_print_time = self.data.time

            mujoco.mj_forward(self.model, self.data)
            self.handle.sync()

# ================= 5. 主程序 =================

if __name__ == '__main__':
    print(">>> Loading Models...")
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

    # --- [修改点] Mocap 姿态对齐 ---
    move_body_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, "move")
    if move_body_id != -1:
        mocap_id = mj_model.body_mocapid[move_body_id]
        id_tip = pin_model.getFrameId("fix_Link")
        
        # 获取 Pinocchio 的初始末端状态
        pos_tip_pin = pin_data.oMf[id_tip].translation
        rot_tip_pin = pin_data.oMf[id_tip].rotation
        
        visual_offset_local = np.array([0, 0, -0.005]) 
        pos_tip_visual = pos_tip_pin + rot_tip_pin @ visual_offset_local
        pos_mj_final = pos_tip_visual + world_offset
        
        # 计算四元数 (修复旋转弯曲问题)
        quat_tip = np.zeros(4)
        mujoco.mju_mat2Quat(quat_tip, rot_tip_pin.flatten())
        
        # 应用
        mj_data.mocap_pos[mocap_id] = pos_mj_final
        mj_data.mocap_quat[mocap_id] = quat_tip # 同步姿态
        
        mujoco.mj_forward(mj_model, mj_data)
        print(">>> Mocap Initialized (Pos & Rot Aligned).")

    viewer_app = CustomViewer(mj_model, mj_data, end_joint_config, move_body_id, world_offset)
    viewer_app.handle.cam.lookat = viewer_app.fixed_p_btm_mj
    viewer_app.handle.cam.distance = 0.8
    viewer_app.handle.cam.elevation = -20
    
    viewer_app.run_loop()