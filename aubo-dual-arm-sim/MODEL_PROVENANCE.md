# AUBO MuJoCo 模型来源与覆盖项

当前双臂场景从 `models/aubo_i5_mjcf/aubo_i5.xml` 生成。该目录来自
`ian-chuang/Manipulator-Mujoco` 的提交 `f2d7d776a74034387e825dec6a13a91b1e1f493e`，许可证为 MIT，全文见
`THIRD_PARTY_LICENSE_MANIPULATOR_MUJOCO.txt`。

已直接采用的源模型内容：

- 原生 MJCF 连杆层级与关节轴；
- OBJ 视觉网格、STL 碰撞网格；
- 七个刚体连杆的显式质量与惯量；每臂导入质量为约 24.002 kg；
- `visual` / `collision` 几何类别与网格缩放配置。

本项目的必要覆盖项：

- 双臂外向侧装位姿、中心立柱、支架和场地；
- i5H 产品资料中的关节范围（不使用源 i5 模型统一的 ±3.04 rad 范围）；
- 源模型原始的深灰、浅灰与橙色部件材质；深蓝棋盘格；
- 仿真位置伺服器的 PD 参数与相邻连杆接口碰撞排除，以消除非物理抖动。

该来源模型标注为 AUBO i5，而非厂家确认的 i5H CAD/MJCF。因此它适合作为当前研究仿真的动力学基线；拿到厂家 i5H CAD、惯量或校准数据后，应替换对应数据并重新验证。
