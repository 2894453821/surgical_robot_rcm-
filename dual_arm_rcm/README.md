# OMEGA7 + 双臂模型 RCM 控制

整理日期：2026-09-15。保留两个解耦版本，使用同一套控制代码、RCM参考点和模型。
**当前只控制左臂，右臂保持。两版从端都是 MuJoCo 仿真。**

## 启动

先进入脚本目录（使用已安装 MuJoCo、NumPy、SciPy 的 `python310` 环境）：

```bash
cd /home/lmy/surgical_rcm/dual_arm_rcm/scripts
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

2026-09-15 按截图更新两版共用的左臂初始构型：六轴为
`[1.45, 1.45, -0.0628, 1.51, 2.64, 4.59] rad`，直线轴和腕部为零。
这些是截图中的执行器目标值；将其作为参考关节角，通过正运动学重新计算
杆上 `mu=0.7` 处的世界 RCM 点，并保存在 `config/rcm_points.json`。
启动控制脚本时加载该构型；直接用 MuJoCo 打开 XML 不会加载这份参考姿态。

运行时连接真实 OMEGA7，并使用原有主手重力补偿行为。先完全张开夹爪，
再合拢至少4 mm接合；张开至合拢量小于2 mm时释放并保持。

- 主手XYZ：控制刚性杆轴上的虚拟参考点，产生绕RCM摆动和轴向进给。
- 接合姿态下的局部x/y/z转腕：分别控制xz自转、第二段odd弯曲、第二段even弯曲。
- 第一段蛇骨保持接合时的状态；第二段每方向五个铰链，目标按整段角度折算。
- `T`：切换只转腕/完整解耦；切换后重新张开夹爪再接合。
- 空格：暂停/继续；暂停后需重新离合。
- `Q`：退出并执行主手清理。

腕部采用相对接合姿态的带符号旋转向量；单轴正反转生成正反向目标，多轴
组合的分量不是严格的欧拉RPY。重新接合从实际状态对零。
世界坐标映射为主手+X→世界+Y、主手+Y→世界−X、主手+Z→世界+Z。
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
dual_arm_rcm/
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

这些目录未参与清理。不要只复制dual_arm_rcm后删除其外部依赖。
真实从端的AUBO/倍福通信、驱动单位与行程标定、拉丝映射、反馈和停止联动尚未
实现，具体设计见 [HARDWARE_DECOUPLING.md](HARDWARE_DECOUPLING.md)。

## 本次清理

移除中间快速/低延迟/激进配置、旧unlimited配置名、旧六维主从配置、过期说明、
调参验证脚本、旧诊断日志、scripts.zip和Python缓存；将当前unlimited配置的
有效控制行为原样保留为“真机迁移版本”。清理前已在/tmp保存一次目录备份，
工作目录内不再保留重复调参快照。

本次仅做入口、导入与资源完整性检查，不运行动态仿真或连接设备。
