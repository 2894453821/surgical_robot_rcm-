import mujoco
import numpy as np
from mujoco import viewer
import pinocchio
from numpy.linalg import norm, solve

# ================= 配置路径 =================
URDF_FILENAME = '/home/lmy/urdf1/urdf/urdf1.urdf'
XML_FILENAME = '/home/lmy/urdf1/urdf/mjmodel.xml'

# ================= 1. 初始化 Pinocchio 模型 =================
pin_model = pinocchio.buildModelFromUrdf(URDF_FILENAME)
pin_data = pin_model.createData()

# ================= 2. 核心算法函数 =================

def get_frame_jacobian(model, data, frame_id, q):
    """ 
    获取指定 Frame 的详细信息 (包含旋转):
    - pos: 位置 (3,)
    - rot: 旋转矩阵 (3,3)
    - J_pos: 线速度雅可比 (3, nq)
    - J_rot: 角速度雅可比 (3, nq)
    """
    pinocchio.forwardKinematics(model, data, q)
    pinocchio.updateFramePlacements(model, data)
    
    # 位置和旋转
    pos = data.oMf[frame_id].translation.copy()
    rot = data.oMf[frame_id].rotation.copy()
    
    # 6D 雅可比 (World Aligned)
    J_6d = pinocchio.computeFrameJacobian(model, data, q, frame_id, 
                                          pinocchio.ReferenceFrame.LOCAL_WORLD_ALIGNED)
    
    J_pos = J_6d[:3, :] # 线速度部分
    J_rot = J_6d[3:, :] # 角速度部分
    
    return pos, rot, J_pos, J_rot

# def solve_rcm_ik(current_q, target_pos_pin, target_rot_pin, rcm_pos_pin, 
#                  model=pin_model, data=pin_data):
#     q = current_q.copy()
#     dt = 0.02
    
#     base_id = model.getFrameId("xz_Link")
#     shaft_end_id = model.getFrameId("sg6_Link")
#     tip_id = model.getFrameId("fix_Link")

#     # 增加迭代次数，用小步快跑代替大步乱跑
#     for _ in range(10): 
#         p_base, _, J_base_pos, _ = get_frame_jacobian(model, data, base_id, q)
#         p_shaft, _, J_shaft_pos, _ = get_frame_jacobian(model, data, shaft_end_id, q)
#         p_tip, R_tip, J_tip_pos, J_tip_rot = get_frame_jacobian(model, data, tip_id, q)
        
#         # --- Task 1: RCM (带奇异保护) ---
#         axis_vec = p_shaft - p_base
#         axis_len2 = np.dot(axis_vec, axis_vec)
        
#         # 保护：如果杆子长度计算异常，忽略 RCM 任务，防止除零爆炸
#         if axis_len2 < 1e-4: 
#             J_near = np.zeros((3, model.nq))
#             err_rcm = np.zeros(3)
#         else:
#             vec_rcm = rcm_pos_pin - p_base
#             k = np.dot(vec_rcm, axis_vec) / axis_len2
#             p_near = p_base + k * axis_vec
#             J_near = (1.0 - k) * J_base_pos + k * J_shaft_pos
#             err_rcm = rcm_pos_pin - p_near
        
#         # --- Task 2: Pos ---
#         err_pos = target_pos_pin - p_tip
        
#         # --- Task 3: Rot ---
#         R_err_mat = target_rot_pin @ R_tip.T
#         err_rot = pinocchio.log3(R_err_mat)
        
#         # --- 权重与求解 ---
#         # 适当降低 RCM 权重，防止为了满足 RCM 而牺牲一切
#         w_rcm = 20.0  
#         w_pos = 2.0
#         w_rot = 1.0
        
#         A = np.vstack([w_rcm * J_near, w_pos * J_tip_pos, w_rot * J_tip_rot])
#         b = np.concatenate([w_rcm * err_rcm, w_pos * err_pos, w_rot * err_rot])
        
#         # [关键修改] 大幅增加阻尼，牺牲一点收敛速度换取稳定性
#         damp = 0.1 
#         dq = solve(A.T @ A + damp * np.eye(model.nq), A.T @ b)
        
#         # [关键修改] 速度截断 (Clamping)，防止瞬移
#         max_step = 0.05 # 每次迭代最大只允许关节动 0.05 弧度
#         dq = np.clip(dq, -max_step, max_step)
        
#         q = pinocchio.integrate(model, q, dq * dt)
#         q = np.minimum(np.maximum(q, model.lowerPositionLimit), model.upperPositionLimit)

#     return q, norm(err_rcm), norm(err_pos)

# ================= 3. Viewer 类 =================
def solve_rcm_ik(current_q, target_pos_pin, target_rot_pin, rcm_pos_pin, 
                 model=pin_model, data=pin_data):
    q = current_q.copy()
    dt = 0.02
    
    base_id = model.getFrameId("xz_Link")
    shaft_end_id = model.getFrameId("sg6_Link")
    tip_id = model.getFrameId("fix_Link")

    # ================= CLIK 增益参数 (论文公式 14 中的 K) =================
    # K 值越大，修正误差越快，但容易震荡；K 值越小，运动越平滑，但追得慢。
    K_rcm = 20.0   # RCM 任务的反馈增益
    K_pos = 8.0   # 位置追踪反馈增益
    K_rot = 3.0   # 姿态追踪反馈增益

    # 阻尼 (用于求逆稳定)
    damp_track = 1e-2

    for _ in range(5): 
        # 1. 刷新运动学数据
        p_base, _, J_base_pos, _ = get_frame_jacobian(model, data, base_id, q)
        p_shaft, _, J_shaft_pos, _ = get_frame_jacobian(model, data, shaft_end_id, q)
        p_tip, R_tip, J_tip_pos, J_tip_rot = get_frame_jacobian(model, data, tip_id, q)
        
        # --- 准备工作：计算杆方向 ---
        axis_vec = p_shaft - p_base
        axis_len = np.linalg.norm(axis_vec)
        if axis_len < 1e-4: continue 
        axis_unit = axis_vec / axis_len 
        
        # =================== 任务 1: RCM (CLIK 实现) ===================
        # 1.1 计算误差 e_rcm
        vec_rcm = rcm_pos_pin - p_base
        k = np.dot(vec_rcm, axis_unit)
        p_near = p_base + k * axis_unit
        
        e_rcm = rcm_pos_pin - p_near  # 位置误差 (Position Error)
        
        # 1.2 计算期望速度 v_rcm (公式 14)
        # v_ref = 0 (因为 RCM 点本身是静止的)
        # v_command = v_ref + K * e
        v_rcm_command = 0 + K_rcm * e_rcm
        
        # 1.3 雅可比投影 (去除轴向滑动约束)
        ratio = k / axis_len
        J_near = (1.0 - ratio) * J_base_pos + ratio * J_shaft_pos
        projection_matrix = np.eye(3) - np.outer(axis_unit, axis_unit)
        J_rcm_task = projection_matrix @ J_near
        
        # 1.4 求解第一层速度 dq_1
        # 使用 SVD 求伪逆
        U, S, Vt = np.linalg.svd(J_rcm_task, full_matrices=False)
        S_inv = np.zeros_like(S)
        S_inv[S > 1e-5] = 1.0 / S[S > 1e-5]
        J_rcm_pinv = Vt.T @ np.diag(S_inv) @ U.T
        
        dq_1 = J_rcm_pinv @ v_rcm_command  # <--- 这里就是 CLIK 的应用
        
        # 1.5 计算零空间投影矩阵 P
        P_null = np.eye(model.nq) - J_rcm_pinv @ J_rcm_task
        
        # =================== 任务 2: 末端追踪 (CLIK 实现) ===================
        # 2.1 计算误差 e_pos, e_rot
        e_pos = target_pos_pin - p_tip
        
        R_err_mat = target_rot_pin @ R_tip.T
        e_rot = pinocchio.log3(R_err_mat)
        
        # 2.2 计算期望速度 v_track (公式 14)
        # 假设目标 Mocap 是静止的，或者你拖动它的速度忽略不计，则 v_ref = 0
        v_pos_command = 0 + K_pos * e_pos
        v_rot_command = 0 + K_rot * e_rot
        
        v_track_command = np.concatenate([v_pos_command, v_rot_command]) # 6维向量
        
        # 2.3 雅可比与求解
        J_track = np.vstack([J_tip_pos, J_tip_rot])
        
        # 投影到零空间
        J_track_proj = J_track @ P_null
        rhs_track = v_track_command - J_track @ dq_1 # 减去 RCM 任务已消耗的速度
        
        # 求解第二层速度 dq_2
        H = J_track_proj.T @ J_track_proj
        g = J_track_proj.T @ rhs_track
        dq_2 = solve(H + damp_track * np.eye(model.nq), g)
        
        # =================== 总速度合成 ===================
        dq_total = dq_1 + P_null @ dq_2
        
        # [安全保护] 速度限幅 (Saturation)
        # 如果误差 e 很大，K*e 会算出巨大的速度，导致仿真炸飞。这里做个限制。
        dq_total = np.clip(dq_total, -1.0, 1.0) 
        
        # 积分更新
        q = pinocchio.integrate(model, q, dq_total * dt)
        q = np.minimum(np.maximum(q, model.lowerPositionLimit), model.upperPositionLimit)

    return q, norm(e_rcm), norm(e_pos)

class CustomViewer:
    def __init__(self, model, data, q0, target_id, rcm_pos_pin, world_offset):
        self.model = model
        self.data = data
        self.handle = viewer.launch_passive(model, data)
        
        # 关闭拖拽时的系统阴影
        self.handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTFORCE] = 0
        self.handle.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTOBJ] = 0
        self.handle.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = 0

        self.target_id = target_id      
        self.rcm_pos_pin = rcm_pos_pin  
        self.world_offset = world_offset 
        self.q0 = q0.copy()
        self.q = q0.copy()
        
        # 状态标志位
        self.is_activated = False

        print("\n===============================================")
        print("   【安全模式已启动】")
        print("   机器人当前锁定在初始位置。")
        print("   >>> 激活方法：请将绿球拖拽至钻头尖端附近 (<2cm) <<<")
        print("===============================================\n")

        # 初始化显示
        self.data.qpos[:len(q0)] = self.q
        mujoco.mj_forward(self.model, self.data)

    def is_running(self):
        return self.handle.is_running()

    def run_loop(self):
        frame_cnt = 0
        while self.is_running():
            frame_cnt += 1
            mujoco.mj_forward(self.model, self.data)

            # 1. 获取 Mocap 数据
            target_pos_mj = self.data.xpos[self.target_id].copy()
            target_pos_pin = target_pos_mj - self.world_offset
            
            target_rot_flat = self.data.xmat[self.target_id].copy()
            target_rot_pin = target_rot_flat.reshape(3, 3)
            
            # 2. IK 解算 (后台计算)
            q_sol, rcm_err, track_err = solve_rcm_ik(
                self.q, target_pos_pin, target_rot_pin, self.rcm_pos_pin
            )

            # 3. 激活逻辑
            if not self.is_activated:
                # 计算当前机器人实际末端位置 (基于 q0)
                pinocchio.forwardKinematics(pin_model, pin_data, self.q0)
                pinocchio.updateFramePlacements(pin_model, pin_data)
                tip_id = pin_model.getFrameId("fix_Link")
                
                # ★★★ 修正点：之前这里写错了，现在修正为 pin_data.oMf ★★★
                current_tip_pos = pin_data.oMf[tip_id].translation
                
                # 计算距离
                dist = np.linalg.norm(target_pos_pin - current_tip_pos)
                
                if dist < 0.01: # 2cm 激活
                    self.is_activated = True
                    print("\n>>> 检测到接触！系统已激活，开始控制。")
                else:
                    # 未激活：强制保持初始姿态
                    self.q = self.q0
            else:
                # 已激活：应用解算结果
                self.q = q_sol
            
            # 4. 更新关节
            self.data.qpos[:len(self.q)] = self.q
            self.data.qvel[:] = 0
            
            if frame_cnt % 60 == 0 and self.is_activated:
                print(f"RCM Err: {rcm_err*1000:.2f} mm | Pos Err: {track_err*1000:.2f} mm")

            mujoco.mj_forward(self.model, self.data)
            self.handle.sync()

# ================= 4. 主程序 =================

if __name__ == '__main__':
    print(">>> Loading Models...")
    mj_model = mujoco.MjModel.from_xml_path(XML_FILENAME)
    mj_data = mujoco.MjData(mj_model)

    # 1. 设置初始关节角
    end_joint_config = np.array([
        0.0314, -0.88, -0.628, 0.314, -1.51, 0,
        0.1, 0, 0, 0, 0, 0, 0, 0
    ], dtype=float)

    mj_data.qpos[:pin_model.nq] = end_joint_config
    mujoco.mj_forward(mj_model, mj_data) 
    pinocchio.forwardKinematics(pin_model, pin_data, end_joint_config)
    pinocchio.updateFramePlacements(pin_model, pin_data)

    # 2. 坐标校准
    mj_body_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, 'sg6_Link')
    pin_frame_id = pin_model.getFrameId("sg6_Link")
    world_offset = mj_data.xpos[mj_body_id] - pin_data.oMf[pin_frame_id].translation
    print(f">>> World Offset: {world_offset}")

    # 3. 计算 RCM 点
    id_xz = pin_model.getFrameId("xz_Link")
    p_xz_pin = pin_data.oMf[id_xz].translation
    R_xz_pin = pin_data.oMf[id_xz].rotation
    local_rcm_offset = np.array([0.0, 0.0, 0.35]) 
    RCM_pin = p_xz_pin + R_xz_pin @ local_rcm_offset 

    rcm_body_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, "rcm_marker")
    if rcm_body_id != -1:
        rcm_mocap_id = mj_model.body_mocapid[rcm_body_id]
        mj_data.mocap_pos[rcm_mocap_id] = RCM_pin + world_offset
        mujoco.mj_forward(mj_model, mj_data) 

    # 4. 设置 Mocap 位置 (Offset 3cm)
    move_body_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, "move")
    if move_body_id != -1:
        mocap_id = mj_model.body_mocapid[move_body_id]
        
        id_tip = pin_model.getFrameId("fix_Link")
        pos_tip_pin = pin_data.oMf[id_tip].translation
        rot_tip_pin = pin_data.oMf[id_tip].rotation
        
        # 微调 3cm
        visual_offset_local = np.array([0, 0, -0.005]) 
        pos_tip_visual = pos_tip_pin + rot_tip_pin @ visual_offset_local
        pos_mj_final = pos_tip_visual + world_offset
        
        quat_tip = np.zeros(4)
        mujoco.mju_mat2Quat(quat_tip, rot_tip_pin.flatten())
        
        mj_data.mocap_pos[mocap_id] = pos_mj_final
        mj_data.mocap_quat[mocap_id] = quat_tip
        mujoco.mj_forward(mj_model, mj_data)
        print(f">>> Visual: Mocap placed with 3cm offset.")

    # 5. 启动仿真
    print("\n>>> Starting Simulation...")
    viewer_app = CustomViewer(
        mj_model, 
        mj_data, 
        end_joint_config, 
        move_body_id, 
        RCM_pin,      
        world_offset  
    )
    
    viewer_app.handle.cam.lookat = RCM_pin + world_offset
    viewer_app.handle.cam.distance = 1.2
    viewer_app.handle.cam.azimuth = 135
    viewer_app.handle.cam.elevation = -25
    
    viewer_app.run_loop()
