# 独立倒置位版本

本目录独立保存控制脚本、模型XML和配置；原 `dual_arm_rcm` 本次未修改。
网格、OMEGA7读取模块和SDK仍使用同级共享依赖，因此不要单独搬走本文件夹。
控制算法及两个版本的限幅策略沿用原版。

仅查看已保存构型（不连接主手，不运行动力学）：

```bash
cd /home/lmy/surgical_rcm/dual_arm_rcm_inverted/scripts
python view_inverted_model.py
```

直接用通用查看器打开XML不会读取RCM参考姿态，请使用上面的脚本。

# OMEGA7 + 双臂模型 RCM 控制

整理日期：2026-09-15。保留两个解耦版本，使用同一套控制代码、RCM参考点和模型。
**当前只控制左臂，右臂保持。两版从端都是 MuJoCo 仿真。**

## 启动

先进入脚本目录（使用已安装 MuJoCo、NumPy、SciPy 的 `python310` 环境）：

```bash
cd /home/lmy/surgical_rcm/dual_arm_rcm_inverted/scripts
```

### 真机迁移版本

这是用户确认满足当前跟随要求的无软件运动限幅版本，作为后续真机迁移基线。
版本名不表示已经接通 AUBO 或倍福硬件。

```bash
python run_hardware_migration.py --rcm-debug
```

默认配置为 `config/omega7_hardware_migration.json`，由脚本绝对路径定位，
不需要额外写 `--config`。保留当前已确认的控制行为：

- 取消主手目标速度与目标范围的软件限幅；
- 取消 Cartesian 修正上限和 RCM 误差停止阈值；
- 取消 joint/line/mu 的软件指令步长及位置边界；
- 取消腕部指令限速、限幅和左侧执行器 ctrl 截断；
- 目标在首个物理小步直接发送，继续执行 RCM 几何约束求解。

MuJoCo 的机械限位、力限值、动力学仍存在；离合、暂停、数值异常、接触、
设备故障和失联退出仍保留。无软件限幅不代表所有目标可达或零延迟。

### 有限制仿真版本

```bash
python run_omega7_decoupled.py --rcm-debug
```

默认配置为 `config/omega7_decoupled.json`。保留原默认解耦参数：

| 项目 | 有限制仿真版本 | 真机迁移版本 |
| --- | --- | --- |
| 主手位置比例 | 0.2 | 0.2 |
| 平移目标范围 | 初始参考点周围20 mm，另有离合相对范围限制 | 不作软件限幅 |
| 平移目标每周期增量 | 0.3 mm（100 Hz时30 mm/s） | 不作软件限速 |
| Cartesian修正上限 | 0.45 mm/周期 | 不作软件限幅 |
| RCM平移任务停止阈值 | 0.3 mm，超过后优先纠偏 | 不按误差阈值停止 |
| joint/line/mu软件边界 | 保留；mu在[0.05,0.95] | 不用于指令限制 |
| 腕部目标限速 | xz/整段弯曲120°/s | 不作软件限速 |
| 关节指令发送 | 五个物理小步插值 | 首个物理小步直接发送 |
| RCM渐进slowdown | 已关闭 | 已关闭 |

这里的“有限制”保留目标、指令和恢复阈值限制，**不恢复此前已经按要求取消的
渐进slowdown**。两版共用当前带符号腕部映射。迁移配置中保留的有限速字段
是共用配置结构的基础值，`decoupled_unlimited_commands=true` 会在运行时
覆盖或绕过这些限制；不要把这些基础值误认为迁移版仍有限速。

## 操作与映射

倒置位采用最新截图的侧挂安装和下垂关节构型，未旋转模型基座。
左臂六轴初始值为 `[1.19, 0.942, -0.942, 0.942, 2.45, -1.253185307] rad`。
J6 从截图的 5.03 rad 减去 2π，在当前仿真模型中保持相同几何姿态，
距最近机械限位的余量从约71.8°增加到288.2°。这不代表实物线缆允许绕转。
直线轴从0改为75 mm，为0～150 mm行程的中点；腕部为0。
RCM点按新姿态的杆上mu=0.7重新计算，世界坐标约为
`[-0.207585227, -0.348747054, 0.843731163] m`。
这是假定入口随布局重新选定；如果入口位置已固定，需要在该点约束下重新选构型。

本次改善的是关节和直线轴初始余量，不宣称全局最大RCM工作空间。
尚未进行固定入口周围的可达域、奇异性、碰撞和动态跟随验证。
右臂仍按原代码保持零位，不代表已经完成双臂协同构型规划。

运行时连接真实 OMEGA7，并使用原有主手重力补偿行为。先完全张开夹爪，
再合拢至少4 mm接合；张开至合拢量小于2 mm时释放并保持。

- 主手XYZ：控制刚性杆轴上的虚拟参考点，产生绕RCM摆动和轴向进给。
- 接合姿态下的局部x/y/z转腕：分别控制xz自转、第二段even上下弯曲、第二段odd左右弯曲。
- 第一段蛇骨保持接合时的状态；第二段每方向五个铰链，目标按整段角度折算。
- `T`：切换只转腕/完整解耦；切换后重新张开夹爪再接合。
- 空格：暂停/继续；暂停后需重新离合。
- `Q`：退出并执行主手清理。

腕部采用相对接合姿态的带符号旋转向量；单轴正反转生成正反向目标，多轴
组合的分量不是严格的欧拉RPY。重新接合从实际状态对零。
倒置版平移使用实际柔性末端的实时局部坐标：主手+X→末端−X（轴向，已反转前后）、
主手+Y→末端−Z、主手+Z→末端−Y。后两个方向位于垂直于末端轴线的平面。
该符号按当前倒置初始姿态设置：主手+Y对应主要世界+X，修正此前左右反向，
主手+Z对应主要世界+Z。屏幕方向仍受相机视角影响。
每周期累积主手平移增量，主手静止时，末端转动不会主动移动目标球。
配置项为 `translation_frame=tip_local` 和 `master_to_tip_translation`；
平移与转腕分别配置，两版的限幅策略不变。
`decoupled_wrist_axis_mapping` 的行对应xz/odd/even，列对应主手局部x/y/z；
当前交换pitch/yaw弯曲通道，保留roll方向。实际手柄正负方向需现场确认。
黄球仍控制刚性杆虚拟参考点，不是柔性尖端位置伺服。
未做内镜画面方向标定；抬动整个手柄的Z平移与上下转腕pitch是两个不同输入。

虚拟参考点位于杆顶端沿轴向前100 mm；它不是真实蛇骨尖端。
红球表示固定RCM点，黄球表示目标；仅转腕时真实蛇骨尖端可以移动。

## 调试与故障

`--rcm-debug` 每秒汇总逐控制周期的RCM误差、slowdown、Cartesian限幅系数、
alpha及限制来源、目标步长、关节目标/实际差值、求解耗时与控制频率。
主终端另显示带符号的腕输入、腕目标、腕实际、样本年龄与仿真实时率。

需要保存新运行日志时自行指定路径，例如：

```bash
python run_hardware_migration.py --rcm-debug --rcm-debug-log ../logs/migration.jsonl
```

该路径会覆盖同名日志。主手采样目标1000 Hz，RCM控制约100 Hz，物理仿真
500 Hz；它们不是同一个频率。

若出现“主手力输出/重力补偿已停止”，程序会退出；先确认设备状态。
若出现FileNotFoundError，不要在scripts目录使用工作区根目录的相对配置路径，
直接使用上面的默认入口即可。需要显式传配置时使用 `../config/文件名.json`。

## 保留的必要文件

```text
dual_arm_rcm_inverted/
├── README.md
├── HARDWARE_DECOUPLING.md                 # 真机迁移接口与标定设计说明
├── config/
│   ├── omega7_hardware_migration.json    # 真机迁移版本
│   ├── omega7_decoupled.json             # 有限制仿真版本
│   ├── rcm_points.json                   # 左侧固定点、参考姿态
│   └── 99-omega7-usb.rules               # USB权限规则参考
├── models/
│   └── dual_i5h_with_surgical_end_effectors.xml
└── scripts/
    ├── run_hardware_migration.py         # 真机迁移版本入口
    ├── run_omega7_decoupled.py           # 有限制仿真版本入口
    ├── run_omega7_rcm.py                 # 共用交互循环与指令发送
    ├── omega7_teleop.py                  # OMEGA采集、离合与目标映射
    ├── decoupled_rcm_controller.py       # 解耦求解及带符号腕部映射
    ├── left_rcm_controller.py            # 关节映射、RCM基类及原控制器
    ├── run_left_rcm_control.py           # 共用场景加载、标记及物理参数
    ├── continuum_state.py               # 双段蛇骨状态映射
    ├── rcm_diagnostics.py               # 实时诊断与后台日志
    ├── build_dual_with_end_effectors.py  # 模型重建工具
    └── select_left_rcm_point.py          # RCM选点维护工具
```

`left_rcm_controller.py` 与 `run_left_rcm_control.py` 虽然名字含left，也包含
两个保留版本需要的运行依赖，不可当作无关旧文件删除。原控制器实现作为依赖
保留，不单独维护第三套主从配置。

## 外部依赖与迁移范围

此目录不是自包含安装包，仍依赖工作区中的：

- `aubo-dual-arm-sim/`：OMEGA读取器、位姿映射器以及AUBO模型/网格；
- `end/`：双段末端模型和网格；
- `urdf1/`：模型重建时的原末端及相关网格；
- `sdk-3.17.7/`：Force Dimension SDK。

这些目录未参与清理。不要只复制dual_arm_rcm_inverted后删除其外部依赖。
真实从端的AUBO/倍福通信、驱动单位与行程标定、拉丝映射、反馈和停止联动尚未
实现，具体设计见 [HARDWARE_DECOUPLING.md](HARDWARE_DECOUPLING.md)。

## 本次清理

移除中间快速/低延迟/激进配置、旧unlimited配置名、旧六维主从配置、过期说明、
调参验证脚本、旧诊断日志、scripts.zip和Python缓存；将当前unlimited配置的
有效控制行为原样保留为“真机迁移版本”。清理前已在/tmp保存一次目录备份，
工作目录内不再保留重复调参快照。

本次仅做入口、导入与资源完整性检查，不运行动态仿真或连接设备。
