import time
import numpy as np
import mujoco
from mujoco.viewer import launch_passive

# 加载模型
model_path = r"C:\Users\Lenovo\Desktop\URDF1\urdf\mjmodel.xml"  # 替换为你的模型路径
model = mujoco.MjModel.from_xml_path(model_path)
data = mujoco.MjData(model)
print("Model Loaded Successfully")
viewer = launch_passive(model, data)
viewer.cam.azimuth = 90  # 水平角度，单位为度
viewer.cam.elevation = -30  # 垂直角度，单位为度
viewer.cam.distance = 5  # 相机到模型的距离
viewer.cam.lookat[:] = [0.0, 0.0, 0.5]  # 相机目标点，设置为模型中心

# 定义关节名称
joint_names = ['UR1', 'UR2', 'UR3', 'UR4', 'UR5', 'UR6', 'line', 'xz', 'sg1', 'sg2', 'sg3', 'sg4', 'sg5', 'sg6']

# 定义最开始的初始位置和初始化后的初始位置
start_positions = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]  # 最开始的位置
initial_positions = [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0, 0, 0, 0, 0, 0, 0, 0]  # 初始化后的初始位置

# 定义六个阶段的目标位置序列
target_positions_list = [
    [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0.1, 0, 0, 0, 0, 0, 0, 0], 
    [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0.1, 0, 0.523, 0, 0.523, 0, 0.523, 0],     # 第一阶段目标
    [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0.1, 0, 0, 0, 0, 0, 0, 0],                 # 第二阶段目标
    [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0.1, 0, -0.523, 0, -0.523, 0, -0.523, 0],
     [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0.1, 0, 0, 0, 0, 0, 0, 0], # 第三阶段目标
    [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0.1, 0, 0, 0.523, 0, 0.523, 0, 0.523],       # 第四阶段目标
    [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0.1, 0, 0, 0, 0, 0, 0, 0],                   # 第五阶段目标
    [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0.1, 0, 0, -0.523, 0, -0.523, 0, -0.523], 
     [0, -0.66, -0.75, 0.47, 1.7, -0.251, 0.1, 0, 0, 0, 0, 0, 0, 0], # 第六阶段目标
    initial_positions                                                                # 回到初始化后的初始位置
]

# 创建关节名称到 ID 的映射
joint_name_to_id = {name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in joint_names}

# 设置初始位置为最开始的位置
for i, joint_name in enumerate(joint_names):
    joint_id = joint_name_to_id[joint_name]
    data.qpos[joint_id] = start_positions[i]

# 插值运动参数
duration = 4.0  # 每次运动的时间（秒）
n_steps = 400  # 每次运动的插值步数
time_step = duration / n_steps  # 每一步的时间间隔

# 函数：插值并运动到目标位置
def move_to_target_positions(current_positions, target_positions):
    # 为所有关节生成插值
    joint_trajectories = [
        np.linspace(current_positions[i], target_positions[i], n_steps)
        for i in range(len(joint_names))
    ]
    for step in range(n_steps):
        for i, joint_name in enumerate(joint_names):
            joint_id = joint_name_to_id[joint_name]
            data.qpos[joint_id] = joint_trajectories[i][step]  # 更新关节位置
        mujoco.mj_step(model, data)  # 更新仿真状态
        viewer.sync()  # 渲染仿真
        time.sleep(time_step)  # 保持运动平滑

# 从最开始的位置运动到初始化后的初始位置
print("从最开始的位置运动到初始化后的初始位置...")
move_to_target_positions(start_positions, initial_positions)

# 主逻辑：按顺序执行六个阶段的目标位置切换
current_positions = initial_positions  # 初始化后的初始位置
for idx, target_positions in enumerate(target_positions_list):
    print(f"开始第 {idx + 1} 阶段运动...")
    move_to_target_positions(current_positions, target_positions)
    current_positions = target_positions  # 更新当前关节位置

print("所有阶段运动完成！")

# 保持当前位置，进入主循环
print("保持当前位置，进入主循环...")
while True:
    for i, joint_name in enumerate(joint_names):
        joint_id = joint_name_to_id[joint_name]
        data.qpos[joint_id] = current_positions[i]  # 设置关节位置为目标位置
    mujoco.mj_step(model, data)  # 更新仿真状态
    viewer.sync()  # 渲染仿真
