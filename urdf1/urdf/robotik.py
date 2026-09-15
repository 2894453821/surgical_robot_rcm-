import mujoco
import numpy as np
from mujoco import viewer

import pinocchio
from numpy.linalg import norm, solve

# ========= Pinocchio IK =========
URDF_FILENAME = '/home/lmy/urdf1/urdf/urdf1.urdf'
pin_model = pinocchio.buildModelFromUrdf(URDF_FILENAME)
pin_data = pin_model.createData()
JOINT_ID = 14  # 末端对应的 joint/frame id（你原来用的）

def inverse_kinematics(current_q, target_dir, target_pos,
                       model=pin_model, data=pin_data):
    oMdes = pinocchio.SE3(target_dir, np.array(target_pos))

    q = current_q.copy()
    eps = 3e-2       # 收敛阈值：3cm / 角度误差小一点
    IT_MAX = 1000
    DT = 1e-2
    damp = 1e-12

    i = 0
    success = False

    while True:
        pinocchio.forwardKinematics(model, data, q)
        iMd = data.oMi[JOINT_ID].actInv(oMdes)
        err = pinocchio.log(iMd).vector
        err_norm = norm(err)

        if err_norm < eps:
            success = True
            break
        if i >= IT_MAX:
            success = False
            break

        J = pinocchio.computeJointJacobian(model, data, q, JOINT_ID)
        J = -np.dot(pinocchio.Jlog6(iMd.inverse()), J)

        v = -J.T.dot(solve(J.dot(J.T) + damp * np.eye(6), err))
        q = pinocchio.integrate(model, q, v * DT)

        lower = model.lowerPositionLimit
        upper = model.upperPositionLimit
        q = np.minimum(np.maximum(q, lower), upper)

        if not i % 50:
            print(f"{i}: error = {err.T}")
        i += 1

    print("IK success:", success, "final err =", err_norm)
    return q, success, err_norm


# ========= MuJoCo Viewer + IK 跟随 mocap =========
class CustomViewer:
    def __init__(self, model, data):
        # 注意这里用的是 mujoco.viewer.launch_passive
        self.handle = viewer.launch_passive(model, data)
        self.model = model
        self.data = data

        # IK 目标 body（mocap 对应的 body = move）
        self.target_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'move')
        print(f"Target body ID: {self.target_id}")
        if self.target_id == -1:
            raise RuntimeError("Could not find body 'move'")

        self.mocap_id = model.body_mocapid[self.target_id]
        print("Mocap id for move:", self.mocap_id)

        # 末端 body（如果需要的话，做 debug 用）
        self.end_effector_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'sg6_Link')
        print("End effector ID:", self.end_effector_id)

        # 关节初始配置
        self.q = data.qpos[:pin_model.nq].copy()

    def is_running(self):
        return self.handle.is_running()

    def sync(self):
        self.handle.sync()

    @property
    def cam(self):
        return self.handle.cam

    def run_loop(self):
        while self.is_running():
            # 1. 根据当前 mocap / 关节状态做一次 forward
            mujoco.mj_forward(self.model, self.data)

            # 2. 把 move 的位姿当作 IK 目标
            target_pos = self.data.xpos[self.target_id].copy()
            target_R_flat = self.data.xmat[self.target_id].copy()
            target_R = target_R_flat.reshape(3, 3)

            # 3. IK 解算
            q_sol, success, err_norm = inverse_kinematics(self.q, target_R, target_pos)

            # 4. 如果误差还可以就更新关节
            if err_norm < 5e-2:
                self.q = q_sol
                self.data.qpos[:pin_model.nq] = self.q
            else:
                print(f"IK did not converge enough, err = {err_norm:.4f}")

            # 5. 只做运动学更新
            self.data.qvel[:] = 0
            mujoco.mj_forward(self.model, self.data)

            # 6. 非常关键：让 viewer 处理鼠标键盘事件 + 画面刷新
            self.sync()


# ========= 主程序 =========
model = mujoco.MjModel.from_xml_path('/home/lmy/urdf1/urdf/mjmodel.xml')
data = mujoco.MjData(model)

print("nmocap:", model.nmocap)
move_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "move")
print("move body id:", move_body_id)
print("body_mocapid for move:", model.body_mocapid[move_body_id])

viewer = CustomViewer(model, data)
viewer.cam.distance = 3
viewer.cam.azimuth = 0
viewer.cam.elevation = -30
viewer.run_loop()
