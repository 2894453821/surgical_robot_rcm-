import mujoco
import numpy as np
from mujoco import viewer
import pinocchio
from numpy.linalg import norm, solve, inv
import time

# ================= 配置路径 =================
URDF_FILENAME = '/home/lmy/urdf1/urdf/urdf1.urdf'
XML_FILENAME = '/home/lmy/urdf1/urdf/mjmodel.xml'

# ================= 1. 初始化 =================
pin_model = pinocchio.buildModelFromUrdf(URDF_FILENAME)
pin_data = pin_model.createData()

# ================= 2. 数学工具 =================
def get_rotation_matrix(u_from, u_to):
    """ 计算旋转矩阵：将 u_from 对齐到 u_to """
    u_from = u_from / (np.linalg.norm(u_from) + 1e-8)
    u_to = u_to / (np.linalg.norm(u_to) + 1e-8)
    dot = np.dot(u_from, u_to)
    if dot > 0.99999: return np.eye(3)
    if dot < -0.99999: return -np.eye(3)
    axis = np.cross(u_from, u_to)
    axis = axis / np.linalg.norm(axis)
    angle = np.arccos(dot)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)

def align_vector_to_z(v_target):
    v_target = v_target / np.linalg.norm(v_target)
    z_axis = np.array([0, 0, 1])
    if np.allclose(v_target, z_axis): return np.eye(3)
    if np.allclose(v_target, -z_axis): return np.diag([1, -1, -1])
    axis = np.cross(z_axis, v_target)
    angle = np.arccos(np.dot(z_axis, v_target))
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)

def get_frame_jacobian(model, data, frame_id, q):
    pinocchio.forwardKinematics(model, data, q)
    pinocchio.updateFramePlacements(model, data)
    pos = data.oMf[frame_id].translation.copy()
    rot = data.oMf[frame_id].rotation.copy()
    J_6d = pinocchio.computeFrameJacobian(model, data, q, frame_id, pinocchio.ReferenceFrame.LOCAL_WORLD_ALIGNED)
    return pos, rot, J_6d[:3, :], J_6d[3:, :]

def weighted_pinv(J, weights, damp=1e-3):
    n_row = J.shape[0]
    W_inv = np.diag(1.0 / weights)
    JWJt = J @ W_inv @ J.T
    H = JWJt + damp * np.eye(n_row)
    return W_inv @ J.T @ inv(H)

# ================= 3. IK 求解器 =================
def solve_trocar_ik_final(current_q, target_pos_world, 
                          cyl_top_world, cyl_btm_world, cyl_radius, 
                          model=pin_model, data=pin_data):
    q = current_q.copy()
    dt = 0.005
    
    base_id = model.getFrameId("xz_Link")
    tip_id = model.getFrameId("fix_Link")
    nq = model.nq
    
    # 权重设置：
    # UR (0-6) 权重较高，保持稳定
    # Tool (6+) 权重极低 (0.1)，鼓励末端大幅度弯曲以达到目标
    joint_weights = np.ones(nq)
    joint_weights[0:6] = 20.0 
    joint_weights[6:] = 0.1   

    K_pos, K_wall = 4.0, 60.0
    debug_status = "Free"

    for _ in range(3): 
        p_base, _, J_base_pos, _ = get_frame_jacobian(model, data, base_id, q)
        p_tip, _, J_tip_pos, _ = get_frame_jacobian(model, data, tip_id, q)
        
        constraint_J_rows = []
        constraint_v_rows = []

        vec_shaft = p_tip - p_base
        len_shaft = norm(vec_shaft)
        if len_shaft < 1e-4: continue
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
                penetration = dist_error - safe_radius
                v_req = K_wall * penetration
                constraint_J_rows.append(u_push.T @ J_on_shaft)
                constraint_v_rows.append(v_req)

        if len(constraint_J_rows) > 0:
            J1 = np.vstack(constraint_J_rows)
            v1 = np.array(constraint_v_rows)
            J1_pinv = weighted_pinv(J1, joint_weights)
            dq1 = J1_pinv @ v1
            P_null = np.eye(nq) - J1_pinv @ J1
        else:
            dq1 = np.zeros(nq)
            P_null = np.eye(nq)
            debug_status = "Free"

        e_pos = target_pos_world - p_tip
        
        J2_proj = J_tip_pos @ P_null
        rhs = K_pos * e_pos - J_tip_pos @ dq1
        H = J2_proj.T @ J2_proj + np.diag(joint_weights * 1e-3)
        g = J2_proj.T @ rhs
        dq2 = solve(H, g)
        
        dq_total = dq1 + P_null @ dq2
        dq_total = np.clip(dq_total, -1.5, 1.5)
        q = pinocchio.integrate(model, q, dq_total * dt)
        q = np.minimum(np.maximum(q, model.lowerPositionLimit), model.upperPositionLimit)

    return q, debug_status

# ================= 4. 工作空间生成器 (最大化版) =================
def generate_maximized_cloud(p_trocar_top, p_trocar_btm, robot_base_pos, 
                             L_tool_total, flex_offsets, 
                             q_init, cyl_radius, count=80):
    
    print(f"\n>>> 开始生成最大化点云 (包含柔性末端全范围运动)...")
    print(f"    目标数量: {count}, 柔性形态库大小: {len(flex_offsets)}")
    
    cloud_whole = []
    cloud_candidates = [] # 备用
    
    vec_trocar = p_trocar_btm - p_trocar_top
    u_trocar = vec_trocar / np.linalg.norm(vec_trocar)
    # 强制向下
    if u_trocar[2] > 0: u_trocar = -u_trocar

    dist_base = np.linalg.norm(robot_base_pos - p_trocar_btm)
    max_reach_rough = dist_base + 0.8 
    
    attempts = 0
    valid_points = 0
    tip_id = pin_model.getFrameId("fix_Link")
    
    while valid_points < count and attempts < count * 30:
        attempts += 1
        
        # --- A. 几何构造 ---
        # 1. 杆子摆动 (锥形)
        max_cone_angle = np.deg2rad(50)
        z_axis = u_trocar
        tmp = np.array([1,0,0]) if abs(z_axis[0]) < 0.9 else np.array([0,1,0])
        x_axis = np.cross(z_axis, tmp); x_axis /= np.linalg.norm(x_axis)
        y_axis = np.cross(z_axis, x_axis)
        
        theta = np.random.uniform(0, max_cone_angle)
        phi = np.random.uniform(0, 2*np.pi)
        u_shaft = z_axis * np.cos(theta) + (x_axis * np.cos(phi) + y_axis * np.sin(phi)) * np.sin(theta)
        u_shaft /= np.linalg.norm(u_shaft)
        
        # 2. 插入深度
        depth = np.random.uniform(0.05, L_tool_total - 0.05)
        
        # 3. 刚性末端位置 (法兰盘推算)
        len_outside = L_tool_total - depth
        p_flange_est = p_trocar_btm - u_shaft * len_outside
        
        if np.linalg.norm(p_flange_est - robot_base_pos) > max_reach_rough:
            continue
            
        # 4. 【关键】叠加柔性弯曲
        # 将随机采样的柔性偏移量 (p_rel) 旋转到当前杆子方向
        R_align = get_rotation_matrix(np.array([0,0,1]), u_shaft)
        
        # 随机取一个极限弯曲姿态
        random_flex = flex_offsets[np.random.randint(0, len(flex_offsets))]
        
        # 目标点 = 法兰位置 + 旋转后的柔性偏移
        # 这样生成的点，不仅包含杆子的移动，还包含了末端乱动的范围
        p_candidate = p_flange_est + R_align @ random_flex
        
        cloud_candidates.append(p_candidate)

        # --- B. IK 验证 ---
        q_test = q_init.copy()
        
        # 给予更多迭代次数，让柔性关节有时间弯曲到位
        for _ in range(120):
            q_test, _ = solve_trocar_ik_final(
                q_test, p_candidate, 
                p_trocar_top, p_trocar_btm, cyl_radius
            )
            
        pinocchio.forwardKinematics(pin_model, pin_data, q_test)
        pinocchio.updateFramePlacements(pin_model, pin_data)
        p_tip_actual = pin_data.oMf[tip_id].translation
        
        error = np.linalg.norm(p_tip_actual - p_candidate)
        
        # 允许 5mm 误差
        if error <= 0.005: 
            cloud_whole.append(p_candidate)
            valid_points += 1
            print(f"   [OK] 误差 {error*1000:.1f}mm | 此点需要柔性关节配合")
        
    print(f">>> 生成结束。尝试: {attempts}, 有效: {valid_points}")
    
    if len(cloud_whole) == 0:
        print("❌ 未找到有效点，返回候选点供调试。")
        return np.array(cloud_candidates[-20:])
        
    return np.array(cloud_whole)

# ================= 5. Viewer 类 =================
class CustomViewer:
    def __init__(self, model, data, p_top, p_btm, cloud_points, world_offset):
        self.model = model
        self.data = data
        self.p_top = p_top
        self.p_btm = p_btm
        self.cloud_points = cloud_points
        self.world_offset = world_offset
        self.cyl_radius = 0.015 

        print("\n=== Viewer 启动中... ===")
        self.handle = viewer.launch_passive(model, data)

    def draw_cylinder(self, p_start, p_end, radius, status):
        center = (p_start + p_end) / 2.0
        vec = p_end - p_start
        height = np.linalg.norm(vec)
        if height < 1e-6: return
        R_mat = align_vector_to_z(vec)
        
        self.handle.user_scn.ngeom += 1
        geom_id = self.handle.user_scn.ngeom - 1
        
        if status == "WALL HIT":
            rgba = np.array([1.0, 0.2, 0.2, 0.5]) 
        elif status == "LEVER":
             rgba = np.array([1.0, 0.8, 0.0, 0.4]) 
        else:
            rgba = np.array([0.2, 0.6, 1.0, 0.3]) 

        mujoco.mjv_initGeom(
            self.handle.user_scn.geoms[geom_id],
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=np.array([radius, height / 2.0, 0]),
            pos=center, mat=R_mat.flatten(), rgba=rgba
        )

    def draw_points(self):
        step = 1 
        for p in self.cloud_points[::step]:
            p_mj = p + self.world_offset
            self.handle.user_scn.ngeom += 1
            geom_id = self.handle.user_scn.ngeom - 1
            
            # 绿色点云
            mujoco.mjv_initGeom(
                self.handle.user_scn.geoms[geom_id],
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=np.array([0.001, 0.001, 0.001]), 
                pos=p_mj, mat=np.eye(3).flatten(),
                rgba=np.array([0.2, 1.0, 0.2, 0.5])
            )

# ================= 6. 主程序 =================
if __name__ == '__main__':
    print(">>> Loading Models...")
    mj_model = mujoco.MjModel.from_xml_path(XML_FILENAME)
    mj_data = mujoco.MjData(mj_model)

    # 1. 初始姿态 (0.1)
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

    # 2. XML Site Trocar
    id_top = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SITE, "cyl_top")
    id_btm = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SITE, "cyl_bottom")
    
    if id_top == -1 or id_btm == -1:
        print("❌ 错误：未找到 site。")
        exit()
        
    p_top_mj = mj_data.site_xpos[id_top].copy()
    p_btm_mj = mj_data.site_xpos[id_btm].copy()
    p_top_pin = p_top_mj - world_offset
    p_btm_pin = p_btm_mj - world_offset
    print(f"[Info] XML Trocar Length: {np.linalg.norm(p_top_pin - p_btm_pin):.4f} m")

    # 3. 辅助信息
    id_base_link = pin_model.getFrameId("xz_Link") # 杆子根部 (法兰)
    id_tip_link = pin_model.getFrameId("fix_Link") # 工具尖端
    id_robot_base = pin_model.getFrameId("base_link")
    robot_base_pos = pin_data.oMf[id_robot_base].translation

    # 4. 【全范围】采样柔性偏移
    # 这一步是为了获取工具末端相对于杆子的最大活动范围
    print("[Info] 正在全范围采样柔性段形态 (用于计算最大工作空间)...")
    flex_offsets = []
    idx_flex_start = 6 
    q_temp = np.zeros(pin_model.nq)
    
    # 增加采样数到 1000，确保覆盖极限位置
    for _ in range(1000):
        # 在关节极限范围内完全随机采样
        rand_flex = np.random.uniform(
            pin_model.lowerPositionLimit[idx_flex_start:], 
            pin_model.upperPositionLimit[idx_flex_start:]
        )
        q_temp[idx_flex_start:] = rand_flex
        pinocchio.forwardKinematics(pin_model, pin_data, q_temp)
        pinocchio.updateFramePlacements(pin_model, pin_data)
        
        # 计算 Tip 相对于 Shaft Base (xz_Link) 的位移
        # 注意：这里我们假设 xz_Link 到 fix_Link 包含了柔性形变
        M_base = pin_data.oMf[id_base_link]
        M_tip = pin_data.oMf[id_tip_link]
        p_rel = (M_base.inverse() * M_tip).translation
        flex_offsets.append(p_rel)
    
    # 重新计算工具的最大理论长度 (伸直状态)
    q_temp[:] = 0 # 伸直
    pinocchio.forwardKinematics(pin_model, pin_data, q_temp)
    pinocchio.updateFramePlacements(pin_model, pin_data)
    p_straight_base = pin_data.oMf[id_base_link].translation
    p_straight_tip = pin_data.oMf[id_tip_link].translation
    L_tool_total = np.linalg.norm(p_straight_tip - p_straight_base)
    print(f"[Info] 工具最大延伸长度: {L_tool_total:.4f} m")

    # 5. 生成最大化点云
    cloud_points = generate_maximized_cloud(
        p_top_pin, p_btm_pin, robot_base_pos, 
        L_tool_total, flex_offsets, 
        end_joint_config, 0.015, count=20
    )

    # 6. 启动 Viewer
    viewer_app = CustomViewer(mj_model, mj_data, p_top_pin, p_btm_pin, cloud_points, world_offset)
    viewer_app.handle.cam.lookat = p_btm_mj
    viewer_app.handle.cam.distance = 1.0
    viewer_app.handle.cam.azimuth = 135
    
    # 7. 演示
    print(f"\n>>> 开始演示: 移动到 {len(cloud_points)} 个极限点...")
    q_current = end_joint_config.copy()
    
    for i, target_pin in enumerate(cloud_points):
        target_mj = target_pin + world_offset
        print(f"[{i+1}/{len(cloud_points)}] 移动中... (观察末端弯曲)")

        # 给更多时间让它弯过去
        for step in range(80):
            q_next, status = solve_trocar_ik_final(
                q_current, target_pin,
                p_top_pin, p_btm_pin, 0.015 
            )
            q_current = q_next
            
            mj_data.qpos[:len(q_current)] = q_current
            mj_data.qvel[:] = 0
            mujoco.mj_forward(mj_model, mj_data)
            
            viewer_app.handle.user_scn.ngeom = 0 
            
            # 画圆柱
            p_start_mj = p_btm_pin + world_offset
            p_end_mj = p_top_pin + world_offset
            viewer_app.draw_cylinder(p_start_mj, p_end_mj, 0.015, status)
            
            # 画目标 (黄色)
            viewer_app.handle.user_scn.ngeom += 1
            geom_id = viewer_app.handle.user_scn.ngeom - 1
            mujoco.mjv_initGeom(
                viewer_app.handle.user_scn.geoms[geom_id],
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=np.array([0.005, 0.005, 0.005]), 
                pos=target_mj, mat=np.eye(3).flatten(),
                rgba=np.array([1.0, 1.0, 0.0, 1.0]) 
            )
            
            # 画点云
            viewer_app.draw_points()
            
            viewer_app.handle.sync()
            time.sleep(0.01)
            
        time.sleep(0.5)

    print(">>> 演示结束。")