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

# ================= 3. IK 算法 =================
def solve_trocar_ik_final(current_q, target_pos_world, target_rot_world, 
                          cyl_top_world, cyl_btm_world, cyl_radius, 
                          is_fine_mode, model=pin_model, data=pin_data):
    q = current_q.copy()
    dt = 0.005
    vec_cyl = cyl_top_world - cyl_btm_world
    height = norm(vec_cyl)
    if height < 1e-5: return q, "Error", 0
    axis_n = vec_cyl / height
    base_id = model.getFrameId("xz_Link")
    tip_id = model.getFrameId("fix_Link")

    nq = model.nq
    joint_weights = np.ones(nq)
    
    # 模式切换逻辑
    if is_fine_mode:
        joint_weights[0:6] = 1.0e10 # 锁死 UR
        joint_weights[6:] = 0.5     # Tool 灵活
    else:
        joint_weights[0:6] = 20.0   # UR 懒惰
        joint_weights[6:] = 0.5

    K_pos, K_rot, K_wall, damp = 4.0, 2.0, 60.0, 2e-2
    lever_trigger_dist, K_lever = 0.005, 8.0               
    debug_status = "Free"

    for _ in range(2): 
        p_base, _, J_base_pos, _ = get_frame_jacobian(model, data, base_id, q)
        p_tip, R_tip, J_tip_pos, J_tip_rot = get_frame_jacobian(model, data, tip_id, q)
        constraint_J_rows, constraint_v_rows = [], []
        lever_vel_base = np.zeros(3)

        vec_pb_tip = p_tip - cyl_btm_world
        axial_tip = np.dot(vec_pb_tip, axis_n)
        vec_perp_tip = vec_pb_tip - axial_tip * axis_n
        rad_tip = norm(vec_perp_tip)
        if rad_tip < 1e-6: u_perp_tip = np.zeros(3)
        else: u_perp_tip = vec_perp_tip / rad_tip

        if -0.05 < axial_tip < height + 0.05:
            if rad_tip > (cyl_radius - 0.002):
                v_req = -K_wall * (rad_tip - (cyl_radius - 0.002))
                constraint_J_rows.append(u_perp_tip.T @ J_tip_pos)
                constraint_v_rows.append(v_req)
                debug_status = "WALL"

        vec_pb_base = p_base - cyl_btm_world
        vec_perp_base = vec_pb_base - np.dot(vec_pb_base, axis_n) * axis_n
        rad_base = norm(vec_perp_base)
        if rad_base > (cyl_radius - 0.002):
             if rad_base > 1e-6: u_perp_base = vec_perp_base / rad_base
             else: u_perp_base = np.zeros(3)
             v_req = -K_wall * (rad_base - (cyl_radius - 0.002))
             constraint_J_rows.append(u_perp_base.T @ J_base_pos)
             constraint_v_rows.append(v_req)

        if not is_fine_mode:
            if -0.05 < axial_tip < height + 0.05:
                dist_to_wall = cyl_radius - rad_tip
                if dist_to_wall < lever_trigger_dist:
                    debug_status = "LEVER"
                    intensity = 1.0 - (max(0, dist_to_wall) / lever_trigger_dist)
                    lever_vel_base = -u_perp_tip * K_lever * intensity

        if len(constraint_J_rows) > 0:
            J1 = np.vstack(constraint_J_rows)
            v1 = np.array(constraint_v_rows)
            J1_pinv = weighted_pinv(J1, joint_weights, damp=1e-3)
            dq1 = J1_pinv @ v1
            P_null = np.eye(nq) - J1_pinv @ J1
        else:
            dq1 = np.zeros(nq)
            P_null = np.eye(nq)
            if debug_status == "WALL": pass 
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
        self.cyl_radius = 0.022 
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
            mode_str = "������ 精细模式 (UR锁定)" if self.is_fine_mode else "������️ 粗调模式 (UR配合)"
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
                mode_icon = "������" if self.is_fine_mode else "������️"
                status_icon = "������" if status == "WALL HIT" else ("������" if status=="LEVER" else "������")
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

    move_body_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, "move")
    if move_body_id != -1:
        mocap_id = mj_model.body_mocapid[move_body_id]
        id_tip = pin_model.getFrameId("fix_Link")
        pos_tip_pin = pin_data.oMf[id_tip].translation
        rot_tip_pin = pin_data.oMf[id_tip].rotation
        
        visual_offset_local = np.array([0, 0, -0.005]) 
        pos_tip_visual = pos_tip_pin + rot_tip_pin @ visual_offset_local
        pos_mj_final = pos_tip_visual + world_offset
        
        quat_tip = np.zeros(4)
        mujoco.mju_mat2Quat(quat_tip, rot_tip_pin.flatten())
        mj_data.mocap_pos[mocap_id] = pos_mj_final
        mj_data.mocap_quat[mocap_id] = quat_tip
        mujoco.mj_forward(mj_model, mj_data)

    viewer_app = CustomViewer(mj_model, mj_data, end_joint_config, move_body_id, world_offset)
    viewer_app.handle.cam.lookat = viewer_app.fixed_p_btm_mj
    viewer_app.handle.cam.distance = 0.8
    viewer_app.handle.cam.elevation = -20
    
    viewer_app.run_loop()