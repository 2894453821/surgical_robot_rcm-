import numpy as np
import mujoco

# 加载模型
model = mujoco.MjModel.from_xml_path(r"C:\Users\Lenovo\Desktop\URDF1\urdf\mjmodel.xml")
data = mujoco.MjData(model)

# 设置初始配置
joint_names = ["uR1", "uR2", "uR3", "uR4", "uR5", "uR6", "line", "xz",
               "sg1", "sg2", "sg3", "sg4", "sg5", "sg6"]
start_config = [0.0314, -0.88, -0.628, 0.314, -1.51, 0,
                0.1, 0, 0, 0, 0, 0, 0, 0]
a=mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "rcm_site")
b=mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "rcm_a_site")
# 遍历关节名称列表，获取每个关节的ID并设置初始配置
for i, name in enumerate(joint_names):  # 使用enumerate获取关节名称及其索引
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)  # 根据关节名称获取关节ID
    if jid != -1:  # 检查关节ID是否有效（-1表示无效）
        data.qpos[jid] = start_config[i]  # 设置对应关节的初始位置值
print(f"当前rcm_site位置：{data.site_xpos[a]}")
print(f"当前rcm_a_site位置：{data.site_xpos[b]}")
# 前向运动学
mujoco.mj_forward(model, data)
print(f"之后rcm_site位置：{data.site_xpos[a]}")
print(f"之后rcm_a_site位置：{data.site_xpos[b]}")
# 获取site的世界坐标
rcm_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "rcm_site")
rcm_a_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "rcm_a_site")

top_pos = data.site_xpos[rcm_site_id].copy()
bottom_pos = data.site_xpos[rcm_a_site_id].copy()

print("="*80)
print("🎯 圆柱体精确位置（使用fromto属性）：")
print("="*80)
print(f"顶面圆心 (rcm_site):   [{top_pos[0]:.6f}, {top_pos[1]:.6f}, {top_pos[2]:.6f}]")
print(f"底面圆心 (rcm_a_site): [{bottom_pos[0]:.6f}, {bottom_pos[1]:.6f}, {bottom_pos[2]:.6f}]")
print("\n" + "="*80)
print("📋 复制到XML的代码（自动方向对齐）：")
print("="*80)
print(f'''<body name="nasal_constraint_visual" pos="0 0 0">
  <geom name="constraint_cylinder"
        type="capsule"
        fromto="{top_pos[0]:.6f} {top_pos[1]:.6f} {top_pos[2]:.6f} {bottom_pos[0]:.6f} {bottom_pos[1]:.6f} {bottom_pos[2]:.6f}"
        size="0.012"
        rgba="0.3 0.6 1.0 0.3"
        contype="0"
        conaffinity="0"
        group="1"/>
</body>''')
print("="*80)
print("\n💡 说明：")
print("   - 使用 capsule 类型（圆柱体两端带圆角，更美观）")
print("   - fromto 属性自动计算圆柱体方向和长度")
print("   - size 只需要一个值（半径）")
print("="*80)
