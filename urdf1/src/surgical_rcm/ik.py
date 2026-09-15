# -*- coding: utf-8 -*-
import numpy as np
import mujoco

def apply_joint_limits(model, data, joint_ids):
    """按 MuJoCo 关节上/下限裁剪 qpos。"""
    for jid in joint_ids.values():
        if jid != -1 and model.jnt_limited[jid]:
            qadr = model.jnt_qposadr[jid]
            lo, hi = model.jnt_range[jid]
            data.qpos[qadr] = np.clip(data.qpos[qadr], lo, hi)

def dual_constraint_ik(
    model, data,
    rcm_site_id, ee_body_id,
    main_arm_dof_addrs,
    main_arm_qpos_addrs,
    target_rcm_world_pos,
    target_ee_direction,
    initial_ee_distance,
    damping=1e-2,
    w_rcm=2.0, w_ee=1.0,
    max_iter=50, tolerance=2e-3, step_size=0.5, max_step=0.03
):
    """
    双约束 IK：
      1) RCM点固定在 target_rcm_world_pos
      2) 末端位于 RCM + initial_ee_distance * target_ee_direction
    仅对 main_arm_ids 关节求解。
    """
    if target_rcm_world_pos is None:
        return False, float('inf'), float('inf')

    n_joints = len(main_arm_dof_addrs)
    best_qpos = data.qpos.copy()
    best_total = float('inf')

    for _ in range(max_iter):
        # 当前状态
        current_rcm_pos = data.site_xpos[rcm_site_id].copy()
        current_ee_pos  = data.xpos[ee_body_id].copy()

        rcm_error = target_rcm_world_pos - current_rcm_pos
        rcm_norm  = np.linalg.norm(rcm_error)

        target_ee_pos = target_rcm_world_pos + initial_ee_distance * target_ee_direction
        ee_error = target_ee_pos - current_ee_pos
        ee_norm  = np.linalg.norm(ee_error)

        total = rcm_norm + ee_norm
        if total < best_total:
            best_total = total
            best_qpos = data.qpos.copy()

        if rcm_norm < tolerance and ee_norm < tolerance:
            return True, rcm_norm, ee_norm

        # 雅可比
        J_rcm = np.zeros((3, model.nv))
        mujoco.mj_jacSite(model, data, J_rcm, None, rcm_site_id)
        J_ee  = np.zeros((3, model.nv))
        mujoco.mj_jacBodyCom(model, data, J_ee, None, ee_body_id)

        J_rcm_m = J_rcm[:, main_arm_dof_addrs]
        J_ee_m  = J_ee[:, main_arm_dof_addrs]

        J = np.vstack([w_rcm * J_rcm_m, w_ee * J_ee_m])
        e = np.hstack([w_rcm * rcm_error, w_ee * ee_error])

        # 阻尼最小二乘
        JTJ = J.T @ J
        rhs = J.T @ e
        dq  = np.linalg.solve(JTJ + (damping**2) * np.eye(n_joints), rhs)

        # 限幅
        nrm = np.linalg.norm(dq)
        if nrm > max_step:
            dq = dq * (max_step / nrm)

        # 增量更新
        for i, qadr in enumerate(main_arm_qpos_addrs):
            data.qpos[qadr] += step_size * dq[i]

        mujoco.mj_forward(model, data)

    # 使用最优姿态
    data.qpos[:] = best_qpos
    mujoco.mj_forward(model, data)
    return best_total < tolerance * 3, rcm_norm, ee_norm
