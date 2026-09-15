# 在 MuJoCo 中打开并控制 end 模型

本机已安装 MuJoCo 可执行程序时，在仓库根目录运行：

```bash
python3 end/view_mujoco.py
```

启动器加载 `end/urdf/mjmodel.xml`，也可以直接用 MuJoCo 打开这个文件。
模型使用 `end` 自己的 STL 和质量、惯量，按照
`urdf1/urdf/mjmodel.xml` 中 `xz、sg1–sg6` 的坐标系和位置控制方式建模。
保留实际的 16 节蛇骨和 17 个关节坐标，通过 12 条等式约束得到
5 个独立控制量：`xz` 自转，以及两个弯曲段各两个方向。

## 双段 tendon 控制

第一段为 `sg1–sg6`，第二段为 `sg7–sg16`。相邻关节轴正交，
因此每段的奇数关节和偶数关节分别耦合：

| Control 名称 | 耦合关节 |
| --- | --- |
| `seg1_odd` | sg1、sg3、sg5 |
| `seg1_even` | sg2、sg4、sg6 |
| `seg2_odd` | sg7、sg9、sg11、sg13、sg15 |
| `seg2_even` | sg8、sg10、sg12、sg14、sg16 |

四条 `fixed tendon` 均取组内角度的平均值，控制范围为 ±0.52 rad，
表示每个同方向铰链的目标角，**不是整段总弯角或拉索长度（米）**。
例如 `seg1_odd=0.15` 使 sg1、sg3、sg5 各转 0.15 rad；
`seg2_odd=-0.1` 可让第二段向相反方向弯曲。
每组的 follower 用 `equality/joint` 跟随首关节；单独控制 tendon 的
角度和并不能消除组内自由弯曲模式。约束是 MuJoCo 的软约束，存在数值容差。

这是交替铰链的双段**常曲率离散近似**。sg6 的加长刚体作为段间刚性
过渡保留，未改动 CAD 尺寸；未模拟真实穿绳路线、摩擦、张力或弹性杆。
两段可以有不同曲率，不强制段间曲率相等，也不是严格光滑连续的曲率场。
固定 tendon 和等式约束的定义见 [MuJoCo 官方文档](https://mujoco.readthedocs.io/en/stable/XMLreference.html#tendon-fixed)。

| 新关节 / 连杆 | 原 URDF | 建模方式 |
| --- | --- | --- |
| `xz` / `xz_Link` | `1` / `Empty_Link1` | 长杆沿局部 +Z，绕 +Z 自转 |
| `sg1`～`sg16` / `sg*_Link` | `2`～`17` / `Empty_Link2`～`Empty_Link17` | 沿局部 +X 串联，绕局部 -Z 弯曲，相邻坐标系交替旋转 ±90° |
| `fix_Link` | `18` / `Empty_Link18` | 固定末端，带 `ee_site` |

原导出坐标系中的长杆沿 +Y，直接填入 Z 轴会绕错方向；部分关节原始
姿态会翻转连杆的前进方向。新模型同时变换网格、质心和惯量，使零位
沿世界 +Z 伸直。根据 STL 的圆弧接口，蛇骨入端铰接中心取 CAD 局部
Y=6.5 mm，加长的 `Empty_Link7` 取 Y=4.5 mm；这是从网格推定的运动学
中心，精确机械标定时应再与 CAD 配合轴核对。相邻铰接中心距离为
1.5 mm，加长节到下一节为 3.5 mm。

`Empty_Link1` 已包含长管，因此不再叠加 `base_link.STL` 中重复的管体。
杆底为世界原点，第一蛇骨关节位于 Z=0.353 m。`cyl_bottom`、`cyl_top`
标记杆轴，`ee_site` 标记末端。未指定实际穿刺位置，所以未添加 RCM 约束。

原始 `end.urdf` 和旧版 `end_mujoco.xml` 保留供对照；直接加载原 URDF
仍会使用旧的导出坐标，不会自动获得这里的修正。

仅检查模型能否被 MuJoCo 编译：

```bash
python3 end/view_mujoco.py --validate-only
```

打开后，在右侧 `Control` 面板中调节 `xz` 和上表的四个分段控制量。在
`Rendering` 面板勾选 `Joint` 可以显示每个关节的位置和旋转轴。

各连杆原点默认显示小坐标系：红色为局部 +X，绿色为 +Y，蓝色为 +Z，
每根轴长 3 mm、半径 0.08 mm，随连杆运动。它们是纯显示用的 site，
不影响质量、碰撞或控制；可通过 MuJoCo 的 Site group 2 显示开关统一隐藏。

模型默认关闭重力和 mesh 碰撞，目的是稳定检查所有关节运动。需要接触
仿真时，应另外建立简化碰撞体，不建议直接让相邻的高精度 STL 互相碰撞。

关节阻尼、转子惯量和驱动力限幅沿用参考配置；tendon 位置增益按组内
关节数放大，以匹配原每个关节的位置响应。这些属于
便于运动检查的仿真参数，不代表真实器械的动力学标定。

`build_mjmodel.py` 记录转换过程，依赖 NumPy。运行
`python3 end/build_mjmodel.py --check` 可检查 XML 是否与生成逻辑一致；
`--write` 重新生成 XML，不带参数时输出完整 XML 到标准输出。

安装了 MuJoCo Python 包和 NumPy 的环境可运行
`python end/validate_mjmodel.py`，检查实际网格对齐、旋转轴、逐关节弯曲及
两段独立的正反向驱动、同时弯曲及约束扰动恢复。本机可使用
`/home/lmy/miniconda3/envs/python310/bin/python end/validate_mjmodel.py`。

启动器依次从 `PATH`、`MUJOCO_HOME/bin`、`~/mujoco/bin` 和
`~/.mujoco/bin` 查找 MuJoCo 的 `simulate`/`compile` 程序。

修改前的独立关节版本保存在 `urdf/mjmodel.before_two_segment.xml`。
