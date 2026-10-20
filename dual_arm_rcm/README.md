# OMEGA7 + AUBO 右臂 RCM 控制（ROS2 Jazzy）

2026-10-20 line离合：沿用现有RCM握合状态，握合才下发line，松手/暂停
停止下发并丢弃待发目标。再次握合记录新的模型line增量零点，第一帧接续
上一条成功下发的目标，随后只累加本轮增量；不写位置0，不补发松手位移。
已进入SDK的写入仍可能完成，其成功结果由发送线程用于下一轮接续。
参考旧src动态零点逻辑，详见[LINE_ADS.md](LINE_ADS.md)。

2026-10-20 完整启动流程修复：主手样本改为共享内存单槽覆盖最新值，
保留采集时间戳；非阻塞进程锁防止读取半包，无法取得锁时仍按旧样本真实
年龄执行保护。心跳/退出仍走私有socket，不新增后台保活线程。
确认进入RCM后先完成ADS连接、读增益与位置对齐，再启动主手；
AUBO使能等待期间由当前控制线程每10 ms检查主手，确认使能后才进入
控制循环；当前line下发另受上文的握合条件控制。
正常退出也先请求停止AUBO及ADS，再等待主手关闭。50 ms样本保护及原运动
参数不变。完整离线测试范围和结果见[进程隔离记录](analysis/omega_process_20261020.md)。

2026-10-20 启动心跳修复：采集进程不再让初始化期间积压的旧心跳覆盖
初始化完成后的计时起点。已用600 ms假设备初始化复现并补充回归，
超时值及运行期间心跳保护不变。见[进程隔离记录](analysis/omega_process_20261020.md)。

2026-10-20 主手采集进程隔离：真机RCM使用独立Python进程打开OMEGA7、
读取样本并更新重力补偿，不再与控制求解共用GIL；仿真仍使用原线程。
ADS保留独立发送线程，AUBO仍由独立C++驱动发送。进程间共享槽和通道有界且
控制循环不等待通信，保留采集时间戳；堵塞或进程死亡不会伪造新鲜样本。
保留主手50 ms、AUBO80 ms及ADS未完成指令50 ms保护、前后反向和line倍率1。
新增假设备进程生命周期测试及同负载对比；128项离线回归、12项构建测试通过，
已构建安装，修复采集通道断开时的异常处理。退出旧程序后按原版本2命令重启。
未启动真机，现场效果仍待复测。
见[进程隔离记录](analysis/omega_process_20261020.md)。

2026-10-20 自动回位目标陈旧修复：固定回位目标由独立线程每20 ms刷新，
不再等Tk刷新、模型计算及新反馈帧处理后才发。驱动80 ms指令保护不变，
发布线程另检查80 ms界面心跳、100 ms反馈及控制源；异常请求停止。
摆位阶段改用保留碰撞检测的运动学更新，不执行完整动力学。
回位启动/运行/停止失败时保留控制面板显示故障，并禁用回位、进入RCM与
line清零；需检查后重启，不自动重试。关闭窗口仍正常退出。
118项完整离线回归通过，后补适配器生命周期用例后8项专项测试全部通过；
未进行真机复测，见[回位排查记录](analysis/pose_return_stream_20261020.md)。

2026-10-20 卡顿排查：原路径同步等待ADS后才发布AUBO目标，现将line写入
移至独立线程，邮箱只保留最新目标；写入失败或未完成发送超过50 ms仍停止控制。
已修正空闲时因旧成功指令变老而误报ADS超时的问题；没有待发任务时不报此错。
未放宽主手50 ms及AUBO保护。control_signals只发约30 Hz最新状态，
逐周期debug日志保留；新增ADS/AUBO分项计时及主手SDK阶段诊断。
111项Python离线测试通过，20 ms假ADS延迟下同步约33 Hz、异步约100 Hz；
尚未真机复测，不能据此宣称所有卡顿已消失。见
[排查报告](analysis/line_ads_scheduling_20261020/REPORT.md)。

2026-10-20 最新版本2：`forward_direction=-1` 反转前后推拉，
左右/上下及姿态不变；已取消line的20倍放大，
`line_ads.output_multiplier=1`，恢复原始ADS换算及首帧位置对齐。
UI显示实际发送指令；清零仍发0。前后映射比例2.0和line权重5保留。
未启动真机验证，详见 [LINE_ADS.md](LINE_ADS.md)。

2026-10-20 当前 RCM 摆位面板已加入“启动前：line发送值置0”，
无需启动 `src/surgical_robot_tele` 的旧 PLC 面板（旧面板按钮仍保留）。
按钮读取启动参数 `control_config` 指定的 JSON；已修正首版误读摆位几何参数
导致版本2显示“当前入口未启用 line ADS 清零”的问题。
只清除 line 指令并读回，不改 PLC 实际坐标；应在主从及 RCM 发送前使用。
RCM 启动时仍按 PLC 实际位置建立基准。详见 [LINE_ADS.md](LINE_ADS.md)。

2026-10-20 当前 line 观察配置：版本 2 的 `decoupled_line_motion_weight`
从首轮 1.5 增至 **5.0**。求解变量中 line 的尺度乘 sqrt(weight)，
其物理步长边界同步反向换算，原行程、步长、速度与 RCM 约束保留。
该值是分配偏好，不是 line 位移倍率。其他配置缺省仍为 1.0。
前后单独使用 `forward_position_scale=2.0`、`max_forward_translation_m=0.06`，
主手前后 5 mm 对应目标 10 mm，目标前后范围 ±60 mm。
其余方向仍用 `position_scale=0.1` 与 `max_target_translation_m=0.025`，
世界 X/Z 横向圆盘半径 25 mm。前后单独限幅，不因前后触边压缩横向。
旧配置未指定这两个新键时仍使用原来的球形范围和标量比例。当前映射为
`ΔX_world=-0.1ΔY_master`、`ΔY_world=-2.0ΔX_master`、
`ΔZ_world=0.1ΔZ_master`（未触及滤波/限幅时的目标映射）。
OMEGA.7 标准摆放时前后为设备 X，因而映射至世界 Y；
手腕转动不改变该固定基座坐标映射。历史版本冻结快照未修改。
50 ms 滤波、30 mm/s 参考速度、0～150 mm line 模型行程及全部保护仍有效；
目标范围扩大不等于保证可达或瞬时完成。模型 line 仍由六轴+line 联合求解。

查看器左上角增加 LINE ADS：最新成功写入的 `ADS raw value`、
换算后的 `PLC target (mm)`、模型 line、写入序号、K_line 和更新时间。
UI与控制观测流约30 Hz刷新最新值；每周期日志随 `line_ads` 字段
记录最近确认的写入值。仅ADS返回成功才更新，超过500 ms标记
STALE；目标值不代表电机实际反馈。详见 [LINE_ADS.md](LINE_ADS.md)。
当前 90 项离线测试通过；未进行本配置真机验证。

2026-10-20 早期ADS超时修复（同步实现阶段）：现场在重复申请line句柄时发生1861超时。
现仿照旧 src 的 AdsVariable，启动时缓存句柄、循环单次写入、退出时释放。
启动超时 1000 ms，运行超时由 5 调至 20 ms；其余运动参数不变。
当时同步ADS仍影响周期；后续独立发送线程改动见本文顶部，通信异常仍请求停止。

2026-10-20 新增[仅 line 的 ADS 下发](LINE_ADS.md)：版本 2 配置启用 `line_ads`，只写 `MAIN.JointDataArray[0]`，其余柔性关节不传数。用户确认 PLC 为 192.168.0.7、轴单位 mm，正方向暂按与模型一致配置。原有求解与 AUBO 参数不变；79 项离线测试通过，未连接真机。

2026-10-18 已冻结[版本2号](versions/version2/README.md)：固定配置 `config/version2.json`，保存源码快照及 SHA-256 清单。两份旧专项测试已归档后删除，清理后保留的74项离线回归通过；清理前4项失败记录保留，不算修复。启动须显式指定版本2配置，launch默认配置不变；本次未进行真机验证。

2026-10-18 当前领先阈值扩大：目标追踪配置减速/保持从0.005/0.015改为
**0.010/0.030 rad**；按用户最终要求，驱动默认及`pose_gated_shadow`入口
`max_target_lead_rad`从0.025改为 **0.050 rad**，不是中途提议的0.030。
上层保持与驱动停止相差0.020 rad。驱动仍在启用前和每次ServoJ前检查超限，
超时、节拍及停止逻辑不变；允许更大关节落后可能增加运动RCM误差。
调节器合法性要求现为 `0 < slowdown < hold < 0.05`，代码缺省仍0.005/0.015；
仅目标追踪JSON扩大阈值，其他配置不改。驱动默认变化也影响未覆盖它的启动方式。
可选上层报错项`hardware_virtual_reference_max_lead_rad`范围仍为(0,0.025]，
当前为null，与减速/保持阈值是不同设置。30 ms恢复平滑及其余控制参数保持。
偶发约50 ms控制周期是运行延迟，不能关闭；100 Hz节拍及超时保护保持，
本次没有声称解决调度长周期。代码/launch变化需构建安装并重启两层进程。
本次已完成构建安装，23项相关Python离线回归通过，colcon汇总12项通过，
含驱动0.05边界及超限停止检查。退出旧控制程序和驱动后按原命令重启生效；
日志 `/tmp/rcm_lead_005_build.log`。未启动真机。

2026-10-18 当前匀速顿挫调整：目标追踪配置新增
`hardware_virtual_reference_lag_recovery_tau_s=0.03`（秒，代码缺省0关闭）。
领先减速系数只在恢复速度时按30 ms时间常数平滑；领先加重时立即按原系数
减速，达到0.015 rad仍立即保持。不会放宽0.005/0.015 rad阈值或延迟保护。
30 mm/s上限、150 mm/s²加速度、追踪增益8、0.10比例、50 ms输入滤波、
80 mm初始几何及取消mu杆段边界设置均不变。恢复速度会略慢，但减少骤然回升。
trace新增 `virtual_reference_lag_recovery_tau_s` 标记实际加载值。
日志存在偶发约50 ms控制周期，本次未解决调度长周期；尚不能保证真机消除顿挫。
此项含源码变化，需构建安装并重启；下文为历史设置/结果。
本次构建安装已完成，退出旧进程后重启加载。27项相关离线回归通过，
colcon汇总12项通过；日志 `/tmp/rcm_lag_recovery_build.log`，未进行修改后真机验证。

2026-10-18 当前取消沿杆的人工杆段限制：目标追踪配置新增
`decoupled_limit_rcm_segment=false`，允许 RCM 点落在两标记之间或杆轴延长线上，
不再受 mu=0.05～0.95 的位置边界限制。所以下文80 mm设置中“下界余量
2.35405 mm”不再限制当前目标追踪配置。初始化80 mm距离保持。
代码缺省为 true，未设置此项的其他配置仍采用原杆段边界；RCM轴线约束、
mu单步限制、直线轴/六轴模型行程、速度/加速度、领先保护和25 mm目标球形范围
仍有效。因此解除的是人工杆段位置限制，不代表硬件无限行程。
代码已变更，需构建安装并重启；仍需新RCM位置的摆位/对齐。未进行真机验证。
本次已完成构建安装，退出旧进程后重启即可加载；日志 `/tmp/rcm_mu_bounds_build.log`。

2026-10-18 当前右臂 RCM 几何：`config/right_rcm_reference.json` 的
`shaft_interpolation_mu` 从 0.5 改为 **0.10885125**，使参考摆位、连续体伸直时
RCM 点到尖端/轴线参考点距离从 64.35405 mm 改为 **80 mm**。杆段两标记间
40 mm，杆上端到伸直尖端 44.35405 mm，因此距离为
`(1 - mu) × 40 + 44.35405` mm。RCM 点沿杆向远离尖端方向移动 15.64595 mm，
仍在标记杆段内，距下端标记 4.35405 mm。参考关节、进给 84 mm 和控制参数不变。
该文件由右臂硬件入口读取，影响使用它的右臂配置；其他仿真配置不改。
80 mm 是初始化模型距离，进给/弯曲后实际尖端距离会变化；不保证协作臂各关节
运动都减小。无需编译，退出旧进程后重新完成摆位/对齐；真机穿点需与新位置一致。
求解器 mu 边界仍为 0.05～0.95；当前距下界仅约 2.35405 mm 杆轴余量，
沿杆运动使 mu 减小时会更早受限，不代表两个方向都有 25 mm 可达进给范围。

2026-10-18 当前跟随优先配置：用户暂不以误差为优先，要求更快且平滑。
`rcm_precision_tracking.json` 平移/进给上限 **24 → 30 mm/s**、六轴
**0.48 → 0.6 rad/s**、加速度 **120 → 150 mm/s²**、目标追踪增益 **6 → 8**。
保留 0.10 比例、50 ms 滤波、25 mm 半径、虚拟回正 0.05、RCM 求解约束及
原领先/超时/驱动保护。名义加速时间仍为 0.2 秒，换向仍受加速度限制。
当前跟随配置不再要求人工模型虚拟 RCM 峰值低于旧 0.05 mm 筛选值；测试
仍记录误差并验证停手收敛、速度和领先限制，旧 24 mm/s 基线保留原判据。
人工模型连续目标 RMS 改善约 2.5%～3.6%，仍有明显滞后；未验证真机平滑性。
无需编译，退出旧进程按原配置重启。下文为历史配置及结果。

2026-10-18 当前比例与提速：`config/rcm_precision_tracking.json` 比例从 0.15
改为 **0.10**，主手移动 10 mm 对应目标 1 mm。平移/进给速度上限从 20 提至
**24 mm/s**，六轴从 0.4 提至 **0.48 rad/s**，加速度从 100 提至 **120 mm/s²**。
25 mm 球形半径、50 ms 滤波、追踪增益 6、回正 0.05 和领先保护均保持。
30 和 25 mm/s 候选在连续目标人工模型中超过原 0.05 mm 虚拟 RCM 判据，
最终采用 24 mm/s，未放宽该判据。固定映射后轨迹的移动跟踪 RMS 比 20 mm/s
降低约 3.8%～4.8%，仍有滞后；不代表主手硬件闭环或真机结果。无需编译，
退出旧进程按原配置重启。下文为历史设置及验证记录。

2026-10-18 当前主从比例进一步减小：`config/rcm_precision_tracking.json` 的
`position_scale` 从 0.20 改为 **0.15**（此前为 0.35），主手移动 10 mm 对应
目标移动 1.5 mm。范围仍是初始化轴线参考点周围半径 **25 mm**，直径 50 mm；
从中心单向到边界对应主手约 166.7 mm 位移。50 ms 滤波、20 mm/s 平移/进给
上限和其他控制/驱动参数不变。仅外部配置调整，无需编译，退出旧进程按原命令
重启生效；未进行真机验证。下文为此前调整及其验证记录，旧比例不代表当前值。
连续目标回归仍使用固定 20 mm/s 的映射后轨迹，不用于验证主手映射比例。

2026-10-18 当前快速移动跟随：`config/rcm_precision_tracking.json` 平移/进给上限
从 11 提至 **20 mm/s**，六轴从 0.22 提至 **0.4 rad/s**，平移加速度从 55 提至
**100 mm/s²**。保留用户要求的 **0.20 映射、50 ms 滤波、25 mm 球形范围**，
continuum_axis、target、追踪增益 6 和领先减速/保持 0.005/0.015 rad 均保留。
更快运动的虚拟几何漂移通过虚拟 RCM 回正增益 **0.02 → 0.05** 抑制；此增益
只作用于虚拟参考，不是实测 RCM 纠偏，不能保证实际穿点精度。位置纠偏仍为 0。
驱动节拍、领先/超时等保护及其他配置不变。主手 100 mm/s 对应目标 20 mm/s，
但滤波、加速、姿态和跟踪滞后仍可能造成落后，20 mm/s 只是上限。
连续移动/换向/停手的人工滞后模型中，移动跟踪 RMS 误差降低约 12%～14%，
同时实测关节模型 RCM 峰值由约 1.91 增至 2.32 mm；虚拟 RCM 峰值小于
0.05 mm。这不是新增真机结果或实际精度保证。14 项相关离线回归通过。
无需编译，退出旧进程后用下方相同配置路径/启动命令重启；历史参数记录保留。
复现：source 环境后运行 `test_rcm_precision.py`、`test_virtual_reference_governor.py`
和 `test_translation_filter.py` 的 unittest discover（目录 `dual_arm_rcm/tests`）。

2026-10-18 最新主从比例：当前 `rcm_precision_tracking.json` 的 `position_scale`
从 0.35 改为 **0.20**，主手移动 10 mm 对应从端目标移动 2 mm（未达到范围边界时）。
按用户要求保留 **50 ms** 平移滤波；11 mm/s 速度上限、增益 6、25 mm 范围与
领先保护均保留。快速主手移动时仍可能受从端速度/加速度限制，不以减弱滤波
解决追赶问题。增益 8 候选未通过原虚拟 RCM 误差判据，最终仍为 6。
本次仅外部 JSON 调整，无需编译，退出旧进程后按原命令重启；旧版本不改。

2026-10-18 最新范围与跟手设置：当前 `config/rcm_precision_tracking.json` 的目标
范围从初始化轴线参考点周围半径 30 mm 缩为 **25 mm 球形范围**（非每轴 ±25 mm），
旋转范围仍为 90°。平移/进给上限由 10 提至 **11 mm/s**，六轴由 0.2 提至
**0.22 rad/s**，平移加速度由 50 提至 **55 mm/s²**；目标追踪增益由 4 提至
**6 s⁻¹**，用于提高接近目标时的响应。保留 continuum_axis、target、50 ms
平移滤波及 0.005/0.015 rad 领先减速/保持，位置比例仍为 0.35，驱动保护不改。
参数为参考运动上限，跟踪滞后仍会降速。较快运动可能增大实测关节模型 RCM 偏差。
本次 9 项离线回归通过，正反向固定目标相较 10 mm/s、增益 4 的一秒误差更小；
未进行真机验证。12 mm/s 候选未通过原虚拟 RCM 误差判据，因此最终采用 11 mm/s，
没有放宽测试判据。名称及文档已同步，原路径/启动命令不变，退出旧进程后重启，
无需编译。下文 10 mm/s 等条目是历史阶段，其他配置和代码缺省不变。

2026-10-18 最新跟随速度：按用户指定，当前 `config/rcm_precision_tracking.json`
平移/进给上限为 **10 mm/s**（原 5），六轴上限 **0.2 rad/s**（原 0.1），
平移加速度 **50 mm/s²**（原 25），保持约 0.2 秒的名义加速时间。
目标追踪增益 4.0/s、领先减速/保持 0.005/0.015 rad、轴线参考点、RCM 回正
和驱动保护均保留。10 mm/s 是上限，接近目标或跟踪滞后时仍会降速。
版本名称同步；文件路径、命令不变，退出旧进程后重启加载，无需重编译。
旧版本与独立精度配置不改。下文速度恢复条目为本次提速前的历史记录。
本次精度/目标追踪 2 项与调节器 7 项离线测试通过，未进行真机验证。
人工滞后模型显示跟随更快但运动 RCM 误差增大，不能视为真机精度改善。

2026-10-18 当前速度恢复：按用户要求，`config/rcm_precision_tracking.json` 的
领先减速/保持阈值恢复为版本1号的 **0.005/0.015 rad**，配置名称同步，路径不变。
保留 `target` 目标追踪（4.0/s）和 `continuum_axis` 轴线参考；平移/进给上限
5 mm/s、六轴 0.1 rad/s、加速度 25 mm/s² 与版本1号一致。驱动节拍修复和保护
保留。相比此前收紧阈值，允许更大的跟踪滞后，运动时 RCM 偏差可能增大；
接近目标仍按追踪增益减速，不保证实际始终达到速度上限。
仅外部 JSON 改动，退出旧进程后使用下方同一命令重启，无需重编译。
以下 0.001/0.003 rad 目标追踪记录描述本次恢复前阶段；独立
`rcm_precision.json` 保持其原收紧阈值，不是本次启动配置。
本次 `test_rcm_precision.py` 2 项离线回归通过：核对与版本1号速度参数一致，
正反向固定目标收敛且保持速度/领先界限。未重跑全量测试，未启动真机。

2026-10-18 最新参考点定义：当前 `config/rcm_precision_tracking.json` 使用
`decoupled_reference_mode=continuum_axis`。受控点为连续体根部沿直杆轴线外延
一个伸直连续体长度的位置，弯曲不改变该点，也不触发六轴/进给去补偿弯曲尖端。
当前模型根部（sg1）到伸直 ee_site 长 31.35405 mm，cyl_top 到根部还有 13 mm，
因此控制器自动计算的 cyl_top 外延为 44.35405 mm。初始化用独立中立模型状态
计算，不依赖启动时弯曲姿态；模型中立尖端不共轴时拒绝启动。
此模式忽略 launch/JSON 的杆轴外延参数（包括 launch 缺省 20 mm）；
`shaft_extension` 模式才使用该外延参数，`continuum_tip` 仍随弯曲尖端。
黄色球仍是主手映射的**轴线参考点目标**，并非实时贴在当前轴线上的状态标记；
运动滞后时二者仍可分离。追踪、误差和初始化参考点均使用新的轴线点。
目标追踪与 RCM/限速/领先保护保留，松离合/暂停停止追赶。旧版本及研究配置不变。
此项含源码修改，需构建安装并重启；下文早期“无需编译”仅指此前 JSON 改动。
命令仍使用下方 `rcm_precision_tracking.json`。几何/雅可比 6 项、精度/追踪 2 项、
硬件循环 12 项离线回归通过，未启动真机。
本次构建安装已完成，安装控制脚本与源码一致；colcon 汇总另有 12 项通过。
构建日志：`/tmp/rcm_continuum_axis_build.log`。退出旧进程后按下方原命令重启即可。

2026-10-18 早期目标跟随试验记录（先于轴线参考与速度恢复）：`config/rcm_precision_tracking.json`。针对黄色目标
与尖端分离，基于精度配置启用已有 `hardware_virtual_reference_tracking_mode=target`，
显式设置虚拟目标追踪增益 `hardware_virtual_reference_tracking_gain_s_inv=4.0`。
每周期从目标与虚拟尖端位置差请求步长，经过 RCM 求解与原速度/领先限制；
限速后的剩余距离仍保留。保持离合接合且未暂停时，主手停住后尖端会继续追近
目标；松开离合或暂停停止追赶，重新接合时重新映射目标。该反馈来自虚拟尖端，
不是实测末端位置闭环；不可达目标、标定误差或持续硬件滞后时不保证实际重合。
平移/进给 5 mm/s、六轴 0.1 rad/s、领先减速/保持 0.001/0.003 rad、RCM 回正
0.02、实测位置纠偏 0 均保留。代码缺省和版本1号仍为增量模式，旧配置可回退。

退出旧进程后执行；目标追踪实现已在现有安装脚本中，外部配置无需重编译：

```bash
cd /home/internuc/test/surgical_rcm
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py \
  control_config:=$PWD/dual_arm_rcm/config/rcm_precision_tracking.json \
  rcm_debug:=true
```

本次精度/目标收敛 2 项、硬件循环假 I/O 回归 12 项通过，包含目标模式释放、
重新接合及实测故障保护。人工滞后模型正反向 10 mm 固定目标在 9 秒试验末
误差均小于 0.05 mm；这是离线模型判据，不是真机精度保证，未进行真机验证。
复现：source 环境后分别运行 unittest discover，测试模式为
`test_rcm_precision.py` 和 `test_hardware_runtime.py`，目录 `dual_arm_rcm/tests`。
回退：退出旧进程，将配置路径换回 `config/rcm_precision.json`（精度增量模式）
或 `config/version1.json`（版本1号）并重启。

2026-10-18 RCM 精度试验配置：`config/rcm_precision.json` 基于版本1号，仅将
虚拟参考领先减速/保持阈值从 `0.005/0.015 rad` 收紧到 `0.001/0.003 rad`。
目的是在运动跟踪滞后时更早减速、等待，以减小实测关节模型的穿点漂移；
不是实测 RCM 误差闭环，也不修正标定误差。虚拟 RCM 回正仍为 0.02，位置纠偏
仍为 0，速度上限仍为 5 mm/s、0.1 rad/s；实际跟随可能更慢，增量限幅丢失的
距离仍不补齐。版本1号与旧配置保留原值，其他研究配置和代码缺省不变。

退出旧控制进程后，在已安装上一节拍修复的工作区启动（外部 JSON 无需重编译）：

```bash
cd /home/internuc/test/surgical_rcm
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py \
  control_config:=$PWD/dual_arm_rcm/config/rcm_precision.json \
  rcm_debug:=true
```

回退时退出旧进程，将配置路径换回 `config/version1.json` 后重启。
离线对照和现有限幅/RCM 几何共 8 项测试通过。人工非均匀关节滞后模型中，
RCM 峰值由 1.038 降至 0.480 mm，同时间位移由 30.018 降至 14.486 mm；
这些是构造模型结果，不能作为 AUBO 真机精度承诺，尚无此配置的真机验证。
复现：source 上述环境后运行
`/usr/bin/python3 -m unittest discover -s dual_arm_rcm/tests -p 'test_rcm_precision.py'`。

2026-10-18 驱动发送节拍修复：主从控制和摆位回程均以实际 ServoJ 调用开始时刻
重设周期基准，延迟后不再追赶旧时间网格；100 Hz 配置下下一次发送至少间隔
一个 10 ms 周期，RPC 跨周期时仍跳过错过的时刻。实际频率可能略低于配置值。
需运行 `bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh` 构建安装，再退出旧进程、
重新 source 环境并启动。版本1号 JSON、接口、限速及故障保护未改；版本1号归档
保留修复前快照。修复覆盖已复现的短间隔路径，不代表现场队列满根因已确认或
真机故障已消除；主手超时、查看器退出及既有 4 项离线失败仍待处理。
本次已构建安装，colcon 汇总 12 项测试通过（包含驱动双模式延迟发送回归）；
未重跑全量研究测试，未启动真机。日志：`/tmp/rcm_servo_pacing_build.log`。

当前用户指定基线命名为 **版本1号**：5 mm/s 虚拟参考增量限速版本。
固定配置为 `config/version1.json`，旧 `stationary_filter_config.json` 与其一致。
启动命令、参数、测试清理范围及未解决问题见
[版本1号记录](versions/version1/README.md)。本次只命名/记录/清理测试，未修复
ServoJ `code=2` 队列满、主手超时或查看器退出崩溃。

本文档是当前可运行版本的唯一主说明。当前正式真机链路是：

```text
OMEGA7 → Python RCM/摆位门控 → ROS 目标话题 → aubo_rcm_driver → AUBO ServoJ
                         ↘ MuJoCo 右臂运动学与 RCM 检查
```

当前只允许控制 AUBO 右臂。左臂代码、倒置构型和双臂仿真保留为离线参考，
不属于右臂真机入口。

ROS2 框架迁移：2026-10-17；控制参数沿用 2026-10-11 的当前源码配置。以下数值指当前源码及默认启动配置；启动参数可覆盖
部分默认值，已运行进程需要重启才会加载文件修改。本文不代表现场运行结果。

2026-10-17 启动修复：ROS2 日志适配层已按业务调用位置区分日志，避免摆位等待时
普通日志与节流日志冲突导致退出。更新后需重新构建 `surgical_rcm_runtime` 并重新
source 环境；启动命令及控制参数不变。本机日志/DDS 5 项回归通过，尚未重新真机
验证。现场查看器联动退出时的 `-11` 仍待排查，详见
[迁移记录](../ROS2_MIGRATION.md#2026-10-17-现场启动日志兼容修复)。

## 当前版本和关键参数

当前按用户指定恢复最初的限速增量版本：使用
`analysis/velocity_feedforward_hardware_test/stationary_filter_config.json`，
显式 `hardware_virtual_reference_tracking_mode=incremental`，平移/进给 5 mm/s、
六轴 0.1 rad/s、平移加减速度 25 mm/s²，领先减缓/保持阈值 0.005/0.015 rad。
target 平移范围恢复该版本的 30 mm；位置纠偏 0、虚拟 RCM 回正 0.02、上位机
超前报错关闭。虚拟目标追踪代码保留但该配置不启用；独立追踪配置留作历史试验，
本次不要使用它启动。配置回退只需退出旧进程并用 `stationary_filter_config.json`
重启，无需编译。50 ms 主手超时保护仍保留，回退不能保证解决此前输入超时。

### 可回退试验：虚拟末端追踪目标（2026-10-17）

为解决限速后末端停在 target 之前，新增独立配置
`analysis/velocity_feedforward_hardware_test/virtual_target_tracking_config.json`。
`stationary_filter_config.json` 提供增量模式回退，当前已按上节恢复为 5 mm/s。
后续按用户要求，试验配置的 `max_target_translation_m` 从 0.03 缩小为 0.025：
平移目标相对初始化参考位置的三维距离上限为 25 mm（球形范围，非每轴 ±25 mm）。
旋转范围仍为 90°，速度不变；回退配置仍为 30 mm。本次仅改外部 JSON，
按试验命令重启即可，无需编译；未新增真机验证。
新参数 `hardware_virtual_reference_tracking_mode` 缺省为 `incremental`，试验设为
`target`，仅允许配合 `hardware_solver_state_mode=virtual_reference` 使用。

`target` 模式每周期计算限幅映射目标 `targets.position` 减去**虚拟末端**位置，
按 `1-exp(-K*dt)` 生成请求步长，再进入既有速度、加速度、RCM 和滞后限制。
`hardware_virtual_reference_tracking_gain_s_inv` 缺省和试验均为 `4.0 s⁻¹`，
要求有限正数。它是虚拟模型跟踪增益；原 `decoupled_position_tracking_gain=0.0`
保持不变，不把实测末端位置误差加入求解。没有额外积分误差累积。
被限幅的剩余距离保留为目标与虚拟位置之差，因此主手停住且保持离合接合时，
虚拟末端仍会缓慢追近可达目标；松开离合或暂停停止追赶，重新接合以当前姿态
重新映射目标。目标不可达、关节限位或下位机持续落后时，不保证最终重合。
弯曲引起的虚拟尖端偏移也会被此位置反馈看到，但没有新增弯曲前馈或真实柔性轴反馈。

试验沿用上版 6 mm/s 平移/进给、25 mm/s² 平移加速度、0.12 rad/s 六轴限速，
0.005/0.015 rad 滞后减缓/保持阈值；虚拟 RCM 回正 0.02，上位机超前报错仍关闭，
驱动原保护保留。下文“不补齐丢失位移”仅描述原 `incremental` 模式。
trace 新增 `virtual_reference_tracking_mode`、`virtual_reference_tracking_gain_s_inv`
和求解前的 `virtual_reference_tracking_error_mm`；实测侧 `tracking_error_mm`
含义不变。`translation_drive_mode=virtual_target_tracking` 标明试验路径。

源码更新需先构建安装；此后退出旧控制进程，再任选一个配置启动：

```bash
cd /home/internuc/test/surgical_rcm
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
# 试验：虚拟末端追到目标
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py \
  control_config:=$PWD/dual_arm_rcm/analysis/velocity_feedforward_hardware_test/virtual_target_tracking_config.json \
  rcm_debug:=true
```

```bash
# 回退：退出试验进程后，在已 source 的终端运行
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py \
  control_config:=$PWD/dual_arm_rcm/analysis/velocity_feedforward_hardware_test/stationary_filter_config.json \
  rcm_debug:=true
```

两种模式共用已安装脚本，回退无需改源码或重新编译。试验仅经离线验证，不能据此
保证实际末端重合、真实 RCM 精度或抖动改善。
本次已构建安装并核对安装脚本一致。21 项相关离线测试通过，包括停手后的目标
收敛、滞后模型、两种模式的反馈隔离/离合重对齐及保护；全量 91 项中 87 项通过，
仍只有此前 4 项目标领先测试失败。colcon 12 项通过，未启动真机。

### 2026-10-17 双局部闭环试验：虚拟参考状态

独立测试配置 `analysis/velocity_feedforward_hardware_test/stationary_filter_config.json`
现在启用 `hardware_solver_state_mode="virtual_reference"`。正式配置和代码缺省仍为
`measured`；下文实测状态求解及 40 ms 前馈说明适用于原模式。

新模式上位机维护虚拟关节参考，RCM 雅可比和 `0.02` 回正项均基于虚拟状态；
下位机继续用实际关节反馈执行 ServoJ。`decoupled_position_tracking_gain=0.0`
保持关闭，新模式拒绝非零位置增益及无限制命令。平移使用本周期映射目标位移增量，
不使用原 40 ms 速度领先量或位置误差追赶，避免领先量随虚拟状态累积。
50 ms 主手滤波、目标斜坡、关节步长限制和独立转腕继续生效。
这是虚拟 RCM 约束下的增量参考生成，不包含末端位置追赶闭环；受限丢失的位移
和弯曲造成的尖端偏移不会自动补齐，不保证真实尖端精度或主从位移比例。

连续接合时，实测六轴不再覆盖参考状态；启动及离合重新接合按最新实测六轴对齐。
每个控制周期可推进一次参考，重复反馈帧不再阻止求解，但反馈超时检查始终保留。
实测六轴加模型柔性轴仍用于实际侧 RCM、碰撞和发布前保护，虚拟参考也检查
RCM 与碰撞。`hardware_virtual_reference_max_lead_rad` 代码缺省为 0.02，
数值合法范围 `(0, 0.025]`，超限停止，不按轴裁剪或自动恢复；`null` 关闭这层
上位机差值大小限制。当前独立配置按用户要求设为 `null`，仍记录超前量并检查
非有限值。驱动原 `0.025 rad` 保护不变，仍可能因超前退出；若现场设得更小，
按驱动实际配置生效。本次修改需构建安装并重启。
此模式没有实测 RCM 慢速校正，真实穿点依赖关节跟踪与标定；柔性轴仍无实测反馈。

同日后续针对移动过快，虚拟模式增加参考推进调节器。下列参数在独立 JSON 中
显式设置；此前三项速度提高 20%，现按用户要求恢复最初限速值。
代码速度缺省仍为 0.005 m/s、0.1 rad/s、0.005 m/s；仅 `virtual_reference`
模式使用，正式实测模式不变：

| 参数（均带 `hardware_virtual_reference_` 前缀） | 当前值 | 含义 |
| --- | ---: | --- |
| `speed_m_s` | 0.005 | 映射平移速度上限 5 mm/s |
| `acceleration_m_s2` | 0.025 | 映射平移加减速度上限 25 mm/s² |
| `joint_speed_rad_s` | 0.1 | 六轴参考速度上限，约 5.7°/s |
| `insertion_speed_m_s` | 0.005 | 虚拟进给参考速度上限 5 mm/s |
| `slowdown_lead_rad` | 0.005 | 六轴最大领先量达到此值后平滑减缓 |
| `hold_lead_rad` | 0.015 | 达到此值时保持刚性参考，等待下位机追上 |

速度和加速度参数要求有限正数；当前领先阈值要求 `0 < slowdown < hold < 0.05`。
调节器先对映射平移速度做矢量加减速，再统一缩放 RCM 六轴与进给的整步增量，
同时约束下一目标的领先量，避免逐轴裁剪破坏增量方向。实测反馈只调节推进幅度，
不生成位置纠偏。`max_lead_rad=null` 仍表示取消上位机超前报错；减缓/保持本身
不报错，跟踪恢复后继续当前输入，不补发丢失的位移。周期延误不累计补步。
下位机原保护仍生效；本模式不保证驱动不会因异常反馈或其他故障退出。

这里的加速度限制是**映射平移输入**的加速度，不是逐关节或真实末端加速度保证。
RCM 回正也受整步速度/领先限制；独立转腕沿用原有腕部限速。离合松开、重新对齐、
静止保持或领先保护可直接停止/重置参考，优先于平滑减速。一般停手有短暂减速
余程，按当前 5 mm/s、25 mm/s² 的纯平移上限估算约 0.2 s、0.5 mm，不代表真实尖端
停止距离。位置纠偏保持 0.0。调节器源码版本需构建安装；本次回退仅改独立 JSON，
已安装调节器时用原命令重启即可，不需重新编译。本次未进行真机验证。
此次限速版本已构建安装，安装脚本与源码一致；17 项相关离线测试通过，
全量 87 项中 83 项通过，仍只有下述 4 项既有目标领先测试失败。
colcon 12 项通过。未启动真机，实际速度感受、抖动和精度尚未验证。

trace 新增 `solver_state_mode`、`translation_drive_mode`、`virtual_reference_lead_rad`。
`solver_input_q` 是虚拟求解状态；`actual_joints`、场景及 `rcm_error_mm` 仍是实测
六轴对应的模型状态。`target_velocity_feedforward_s` 保留配置值，虚拟模式不使用它。
调节器另外记录 `virtual_reference_dt_s`、`virtual_reference_lag_factor`、
`virtual_reference_step_factor`、`virtual_reference_velocity_m_s`；后者是限速后的
映射平移输入速度，不是实际关节/末端速度。`solver_output_q` 保留缩放前求解结果，
`rcm_joint_target` 是缩放后发给驱动的六轴参考。

本次涉及源码，先构建安装，再使用下文独立配置启动命令重启：

```bash
bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
```

回退时把独立 JSON 的 `hardware_solver_state_mode` 改为 `measured` 并重启；
原 40 ms 速度前馈重新生效，位置增益仍为零。测试只使用离线模型和假 I/O，
未启动真机，不能据此认定实际抖动或 RCM 精度改善。

离线验证：硬件循环 11 项通过（包含虚拟状态隔离、重新接合对齐、实测超时/RCM
异常阻止发布、前馈不重复累积）；全量 81 项中 77 项通过。其余 4 项均来自
`test_hardware_target_lead.py`，移除本次求解器改动的内存基线对照仍为相同 4 项失败
（旧减速、0.7 mm 上限、领先收益和关闭斜坡预期）。构建安装完成，colcon 12 项
通过，安装脚本与源码一致；这些均不代表真机验证。

真机入口：

```bash
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py
```

这个 launch 名称沿用了历史名称；当前并不是“无保护无限速”模式。实际保护包括：

- 右臂实测关节反馈驱动 MuJoCo 运动学；
- 新反馈帧才触发一次 RCM 求解，重复帧只维持 watchdog；
- 反馈、命令和 ServoJ RPC 均有超时检查；
- 每轴目标领先上限为 `0.050 rad`；
- RCM 求解虚拟参考点外延为 `0.02 m`（20 mm）；
- RCM 轴线误差超过 `10 mm`、反馈陈旧、驱动报错或命令链路异常时退出；
- 驱动故障会锁存，不能在同一次进程中自动重新使能。

### 推进上限在哪里改

当前硬件配置文件是：

```text
dual_arm_rcm/config/omega7_hardware_migration.json
```

其中：

```json
"decoupled_max_reference_step_m": 0.0014
```

该值单位是米，当前 `0.0014` 就是 **1.4 mm/次 RCM 修正上限**。它由
`scripts/decoupled_rcm_controller.py` 的 `DecoupledRCMController.solve()` 使用。

相关参数不要混淆：

| 参数 | 当前值 | 作用 |
| --- | ---: | --- |
| `position_scale` | `0.25` | 主手平移映射比例：主手移动 10 mm，目标移动 2.5 mm |
| `sample_rate_hz` | `500 Hz` | OMEGA7 主手采样 |
| `aubo_publish_rate` | `100 Hz` | RTDE 反馈及每帧 JointState 发布 |
| 场景发布 / 独立查看器 | 目标 `30 Hz` | 观察线程和查看器刷新，实际受处理耗时影响 |
| timing 汇总 | 约 `1 Hz` | 保持不变 |
| `decoupled_max_reference_step_m` | `0.0014 m` | RCM 笛卡尔修正上限，当前要调的推进量 |
| `translation_step_m` | `0.0005 m` | 主手目标斜坡每周期最大推进量；真机启动默认开启 |
| `translation_acceleration_step_m` | `0.0001 m` | 相邻周期目标步长变化上限，用于平滑停下和反向 |
| `translation_stop_enabled` | `false` | 连续跟随时关闭自动平移目标锁定 |
| `translation_stop_step_m` / `translation_resume_step_m` | `0.00025` / `0.0005 m` | 仅开启自动平移锁定时使用的停止/恢复阈值 |
| `translation_stop_stable_s` | `0.08 s` | 仅开启自动平移锁定时使用的稳定时间 |
| `servo_rate` / `servo_command_time` | `100 Hz` / `0.01 s` | 驱动 ServoJ 发送频率和命令周期 |
| `hardware_control_rate_hz` | `100 Hz` | 硬件 RCM 主循环频率，与 ServoJ 对齐 |
| `hardware_target_ramp_enabled` | 真机默认 `true` | 是否保留主手目标步长上限；关闭只取消该上限，步长变化限制仍生效 |
| `hardware_target_lead_scale` | `1.0` | 同时乘到笛卡尔修正上限和上层六轴领先边界；当前驱动入口拒绝大于 1 的设置 |
| `max_target_lead_rad` | `0.050 rad` | 驱动端每轴目标相对实测位置的保护上限 |

真机 launch 默认开启主手目标斜坡：

```python
DeclareLaunchArgument('hardware_target_ramp_enabled', default_value='true')
```

因此当前真机会按 `translation_step_m` 限制主手目标推进速度；
如需显式指定当前默认行为，可传入：

```bash
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py \
  hardware_target_ramp_enabled:=true
```

修改配置或 launch 后必须重启节点才会生效。

### 连续主从跟随（当前默认）

当前硬件配置设置 `translation_stop_enabled=false`、
`hardware_stationary_hold_enabled=false`。离合接合期间，每个主循环持续更新
主手请求目标；每次新反馈到达时重新求解 RCM。慢速移动、停下后缓慢重启和
换向不再触发自动平移锁定或自动关节保持。松开离合、暂停及故障停止仍保留。

平移目标的加速、减速和换向统一使用 `translation_acceleration_step_m`，
不再按方向反转强制插入一个零步长周期。这项映射器修正也适用于本目录的
独立仿真入口；未设置 `translation_stop_enabled` 的旧配置仍保留自动平移锁定。

连续跟随不等于无延迟：0.5 mm/周期的目标步长上限在标称 100 Hz 下对应
50 mm/s 的虚拟参考目标推进上限；快速主手输入仍可能产生 `target_backlog_mm`。
RCM 和关节领先约束还会限制实际跟踪。关闭自动保持后，主手噪声和反馈变化
会继续进入跟踪环路，因此本次改动不代表真机抖动已消除。

### 可选的停手保持（当前关闭）

以下仅说明将 `hardware_stationary_hold_enabled` 显式改为 `true` 后的行为。
2026-10-17 已改为固定主手锚点判定，累计慢速位移可解除保持；默认连续配置仍关闭。
离合仍接合时，
主手原始位置相对固定检测锚点的位移不超过 0.25 mm，且请求目标与当前
刚性杆虚拟参考点的跟踪误差不超过 0.3 mm、RCM 轴线误差不超过 0.3 mm，
这些条件持续满足至少 0.18 秒，并在新反馈帧到达时确认后，锁定上一条六轴命令
及虚拟进给轴目标。代码在未配置稳定时间时的缺省值为 0.25 秒，当前硬件 JSON
将其覆盖为 0.18 秒。这样可忽略主手
传感器的缓慢漂移，避免机械臂在主手停止后继续追逐微小目标变化。
进入保持不改变当时的六轴命令；之后继续发送固定目标心跳，反馈不再引起反复
微小纠偏。腕部目标仍按原有限幅更新。

进入保持时重置主手锚点，主手相对该锚点累计位移超过 0.25 mm 时恢复原 RCM 求解；保持期间
虚拟参考点相对进入保持时的位置漂移超过 1 mm，或 RCM 误差超过 0.5 mm 时
请求故障停止。虚拟参考点由实测 AUBO 关节与模型中的虚拟轴状态计算，位于
刚性杆顶端沿轴线前方 0.02 m（默认杆轴模式）；若显式选择 `continuum_tip`，
保持及跟踪误差改用模型柔性尖端。两者都不是外部传感器实测的尖端位置。
该机制允许小范围静态残差，会牺牲
这段范围内的跟踪精度。

参数位于 `config/omega7_hardware_migration.json`：

| `hardware_stationary_hold_` 后缀 | 当前值 | 含义 |
| --- | ---: | --- |
| `enabled` | `false` | 当前关闭；其余参数仅开启后参与保持判定 |
| `stable_s` | `0.18` | 连续稳定时间（秒） |
| `master_step_m` | `0.00025` | 主手相对固定锚点的累计位移阈值（米） |
| `quiet_m` / `resume_m` | `0.00003` / `0.00006` | 无原始主手数据时的兼容阈值（米） |
| `tracking_m` / `rcm_m` | `0.0003` / `0.0003` | 进入保持的跟踪/RCM误差阈值（米） |
| `abort_tracking_m` / `abort_rcm_m` | `0.001` / `0.0005` | 保持期间位置漂移/RCM误差退出阈值（米） |

保持期间仍每周期检查新鲜反馈、驱动状态、碰撞和误差；超过保持偏差阈值时请求
故障停止，避免自动反复切换到纠偏。松开离合、暂停后清除保持状态。
逐周期日志和 `/surgical_rcm/timing` 中的 `stationary_hold=true` 表示已进入保持。
该逻辑只用于硬件循环，独立 MuJoCo 仿真入口不启用。

### 2026-10-17 平移滤波与停手保持测试

**当前独立测试配置使用模型柔性尖端**：
`stationary_filter_config.json` 设置 `decoupled_reference_mode="continuum_tip"`，
平移目标初始化、当前位置、跟踪误差和解算平移雅可比统一使用
`right_ee_ee_site`，会随模型柔性段弯曲变化。此模式忽略 20 mm 杆轴外延参数；
没有在尖端上再加外延。RCM 约束仍作用于刚性杆轴线，求解自由度仍为六轴＋
虚拟进给；转腕独立映射，不新增弯曲引起的尖端位移前馈补偿，也不求解尖端姿态。
六轴来自实测反馈，柔性关节/进给仍是模型状态，当前未接入柔性臂实测反馈。
位置增益仍为 0，因此不保证弯曲或停手后尖端与 target 重合。
日志 `reference_mode` 标明当前模式。代码缺省为 `shaft_extension`，正式默认配置、
原临时配置及其他仿真/研究入口继续使用杆轴外延；只有当前独立配置切换尖端。
尖端/弯曲雅可比有限差分/RCM 约束及已有纠偏与硬件循环共 17 项离线测试通过，
未启动真机，不能将模型尖端位置视作真实器械尖端的测量结果。

杆轴模式下，右臂真机入口参考点外延已从 100 mm 改为 20 mm：
`right_unlimited_hardware.launch.py` 的 `rcm_reference_extension_m=0.02`
传入摆位节点并通过命令行覆盖 JSON 值；正式硬件 JSON 及两份临时测试 JSON
中的 `decoupled_reference_extension_m` 同步为 0.02。这是参考点相对刚性杆顶端
的轴向距离，不是移动 target 到实际末端的恒定距离。独立影子入口与控制器代码
缺省仍为 0.10 m，其他仿真/研究配置不套用本次真机参数。需构建安装 launch
并重启；本次未启动真机验证。

同日较早的弱 RCM 回正对照（实测状态模式，后续虚拟模式见上节）：测试配置文件
`analysis/velocity_feedforward_hardware_test/stationary_filter_config.json` 当前另设
`decoupled_rcm_correction_gain=0.02` 和 `decoupled_position_tracking_gain=0.0`，
恢复弱 RCM 回正，位置跟踪误差项保持关闭。两参数代码缺省分别为 `0.2` 和 `1.0`，
合法范围均为有限数 `[0, 1]`；分别设回缺省值可恢复对应纠偏。
局部 RCM 零空间运动约束、实测运动学与原有反馈/偏差保护保留，
并非上层完全开环。RCM 偏差以较低增益主动回正，不保证实际穿点精度或抑振效果。
50 ms 平移滤波、关闭静止保持、40 ms 速度前馈等其他测试参数沿用原设置。
停手且速度前馈衰减为零后不主动补齐位置差；剩余前馈不保证实际位移严格满足
主从映射比例，实测关节仍参与每次求解。位置软化参数保留，但零位置增益时其
纠偏输出也为零。逐周期 trace 的 `rcm_correction_gain`、`position_tracking_gain`
记录实际增益。首次使用需构建安装更新后的
控制包；之后修改 JSON 只需重启。本次从 0 调至 0.02 仅核对 JSON 与相关说明，
没有新增真机验证，也未重跑此前双纠偏关闭版本的离线回归。

独立配置 `analysis/velocity_feedforward_hardware_test/stationary_filter_config.json`
基于原临时配置，当前设置 `master_translation_filter_tau_s=0.05`（50 ms），并关闭
`hardware_stationary_hold_enabled=false`，用于连续平移输入的颤动衰减。
文件名沿用最初的保持试验名称。滤波参数代码缺省为 0，表示关闭；原正式配置
和原临时配置没有开启滤波或保持。其他研究目录不自动启用此参数。

一阶低通作用于映射后的绝对平移请求，在目标步长/步长变化限制之前执行；
按主手样本时间计算 `alpha=1-exp(-dt/tau)`，重复时间戳不推进滤波。
离合释放、暂停和无效输入清除滤波状态，再接合以当前参考点初始化。
旋转输入不经过该滤波。50 ms 是待验证的候选时间常数，约 150 ms 达到阶跃的
95%，实际输出还受斜坡与机械臂响应影响。

当前关闭保持，不使用 0.25 mm 解锁门槛。若再次开启保持，则沿用上节
0.18 s 收敛判定与保护；0.25 mm 解锁距离为主手原始空间，
在当前 0.35 比例下约对应 0.0875 mm 映射位移。较小移动可能暂时被保持，
累计越过阈值后恢复跟随。固定关节目标不能保证物理振动消失，若保持后仍抖，
应检查实际伺服响应、负载及机械因素。

```bash
cd /home/internuc/test/surgical_rcm
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py \
  control_config:=/home/internuc/test/surgical_rcm/dual_arm_rcm/analysis/velocity_feedforward_hardware_test/stationary_filter_config.json \
  rcm_debug:=true
```

退出旧进程后重启才生效，无需重新编译。最初 30 ms＋保持版本的滤波、静止保持
和连续跟随共 20 项离线回归通过，涵盖抑噪、慢速累计解锁、离合重置及保持期间
故障退出；后续按用户要求改为 50 ms 连续滤波并关闭保持。本次仅调整配置并核对
JSON 参数，未重跑上述回归，也未进行 50 ms 真机验证。

离线噪声注入测试显式开启旧保持模式，验证固定命令、进入保持无指令跳变、
恢复跟踪、转腕、离合释放和保护退出。连续跟随测试另外验证默认关闭保持后
持续求解，以及慢速输入和换向；离线验证不模拟新命令下的真实机械臂响应。

## 安全边界

本项目不是安全认证系统，也不能替代控制柜急停、机械限位、示教器保护和现场
操作规程。首次运行必须有操作者在旁，器械退出患者/模型后再进行自动回位或
RCM 使能。

真机运行前确认：

1. 没有旧驱动或其他节点发布 `/aubo_i5/*command` 话题。
2. 右臂反馈方向、零位、关节名称和模型映射已经逐轴核对。
3. RCM 点位于刚性杆段，且 `right_rcm_reference.json` 与实际安装一致。
4. 先使用反馈只读/摆位门控，最后才进入 ServoJ。

## 启动方式

环境为 Ubuntu 24.04 / ROS2 Jazzy / 系统 Python 3.12；不再激活原 Python 3.11 Conda 环境。
首次准备 MuJoCo 依赖（仅写入项目目录；系统需已有 numpy/scipy/yaml/tk）：

```bash
/usr/bin/python3 -m pip install --no-deps --target .ros2_build/python -r requirements-ros2.txt
```

在 `surgical_rcm/` 仓库根目录执行：

```bash
bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
```

只读摆位和影子检查：

```bash
ros2 launch dual_arm_rcm pose_gated_shadow.launch.py \
  preflight_only:=true hardware_motion_enabled:=false
```

右臂真机入口：

```bash
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py
```

该入口依次执行关节反馈检查、基座/RCM 对齐、人工确认、可选慢速自动回位，
最后才发送 `enable_rcm_control`。自动回位使用独立目标话题和独立驱动工作线程，
每轴最多约 `2 deg/s`；到位后必须确认 ServoJ 已退出，才能进入 RCM 控制。

## 反馈、话题和诊断

驱动包位于 `aubo_rcm_driver_v1/`，ROS 包名为 `aubo_rcm_driver`。它复用工作区
已有的 AUBO SDK，不覆盖旧驱动。

主要话题：

| 话题 | 方向 | 内容 |
| --- | --- | --- |
| `/aubo_i5/joint_states` | 驱动 → 上层 | RTDE 实测关节反馈 |
| `/aubo_i5/joint_target_command` | 上层 → 驱动 | RCM 六轴目标 |
| `/aubo_i5/pose_return_target` | 上层 → 驱动 | 自动回位目标 |
| `/aubo_i5/control_command` | 上层 → 驱动 | 使能/停止/故障命令 |
| `/aubo_i5/timing` | 驱动 → 观察者 | RTDE、ServoJ、命令年龄和故障快照 |
| `/surgical_rcm/timing` | 上层 → 观察者 | 控制周期和 OMEGA 汇总 |

运行时可观察：

```bash
ros2 topic hz /aubo_i5/joint_states
ros2 topic echo /aubo_i5/timing
ros2 topic echo /aubo_i5/control_status
```

使用 `rcm_debug:=true` 时，上层会记录反馈序列、实际/目标关节、目标年龄、
驱动 timing、映射/求解/发布耗时和故障阶段。故障日志会区分：

- 驱动反馈实际陈旧；
- ROS 回调到达但源时间戳已经陈旧；
- Python 映射或求解停顿；
- ServoJ RPC 变慢或返回失败。

逐周期 trace 现在区分 `solver_input_q` / `solver_output_q`（模型坐标、包含虚拟轴）、
`commanded_joints` / `actual_joints_physical`（真机六轴坐标），并记录是否真正求解、
求解前参考点/RCM误差、求解起止和 ROS 发布起止时刻。详细求解快照仅在
`rcm_debug=true` 时记录；JSON 编码和文件写入仍在观察线程。
`input_age_ms` 改为在取得主手快照后计算，避免用较早的周期起点产生负年龄。
`command_stamp_ros_s` 是目标消息源时间戳；`feedback_stamp_monotonic_s` 是应用
反馈帧折算后的主机单调时间，不能与 ROS 时钟直接相减。RTDE 源时间戳取自主机
接收回调，不是控制柜采样时间。ServoJ 回执仍是异步最近快照，不能按同一行直接
与新求解目标相减判断跟踪误差。

反馈年龄上限现为 100 ms（上层检查、反馈回调、驱动默认值及最大允许值）。
命令超时仍为 80 ms，ServoJ RPC 耗时和成功发送间隔保护仍为 60 ms；
它们是独立检查。诊断不能证明机械臂已经物理停止。

## 离线测试

驱动 C++ 测试不连接机器人：

```bash
bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh
```

当前保留的 Python 测试位于 `dual_arm_rcm/tests/`，覆盖反馈时序、硬件健康、
目标领先、摆位门控、自动回位、观察线程及连续目标映射。运行：

```bash
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
PYTHONPATH="$PWD/aubo-dual-arm-sim:$PYTHONPATH" /usr/bin/python3 -m unittest discover -s dual_arm_rcm/tests -p 'test_*.py' -v
```

2026-10-11 连续主从修改后的回归为 49 项中 45 项通过；4 项失败在修改前
已存在，详见 [状态报告中的测试记录](REPORT_HARDWARE_RCM_STATUS.md)。
新增的 7 项检查全部通过，尚未完成真机复测。
同日后续时序诊断修改后为 50 项中 46 项通过，仍是相同的 4 项既存失败；
驱动 runtime（真实 ROS2、假 SDK）和 servo guard 两项 C++ 离线测试通过。

离线测试不代表真实机械臂已完成动态、碰撞、线缆、负载或临床验证。

### 历史日志抖动对照回放（2026-10-11）

新增 `scripts/replay_rcm_jitter.py`，离线调用现有刚性 RCM 求解器，比较固定目标/
固定反馈、固定目标/记录反馈、记录目标/记录反馈；同时检查虚拟进给轴递推和
仅目标变化的影响。不创建 ROS 节点或 SDK 设备实例。旧日志的求解前虚拟轴状态
由上一条连续记录恢复，先验证历史输出一致性再解释对照结果。

1743 个活动周期逐帧复现一致；所测近静止窗口固定输入不振荡，反馈变化经
位置纠正求解放大的证据明显。本次没有修改线上算法或添加滤波。
使用方法、适用范围、两段数据结果及图表见
[离线对照报告](analysis/jitter_replay_20261011/REPORT.md)。
新增 6 项测试通过；完整套件 56 项中 52 通过，仍有上述 4 项既存失败。

### 可选连续位置纠偏软化（2026-10-11）

`omega7_hardware_migration.json` 可配置 `decoupled_position_softening_epsilon_m`
（单位 m，有限非负数；缺省 `0.0` 禁用，当前现场配置未添加该参数）。
启用时仅将位置纠偏乘以 `||e||² / (||e||² + epsilon²)`；零误差连续趋零，
无硬死区、锁定或新增滤波。现有速度前馈保持禁用；RCM、主从映射、ServoJ
及安全阈值保持原值。默认禁用已通过全部 1743 个历史活动周期精确复现。

多 epsilon 回放与机械响应延迟仿真结果、复现命令及候选取舍见
[位置软化验证](analysis/position_softening_20261011/REPORT.md)。
仿真模型未由真机辨识，候选不等于已验证的真机设置；未自动启动真机。

### 可选目标速度前馈（2026-10-11）

在 `omega7_hardware_migration.json` 中可设置：

- `decoupled_target_velocity_feedforward_s`：速度到位置领先量的时间尺度，单位 s；默认 `0.0` 禁用，必须有限非负。
- `decoupled_target_velocity_window_s`：目标速度估计窗，单位 s；默认 `0.06`，必须有限正数。
- `decoupled_position_softening_epsilon_m`：仍可独立启用/禁用，默认 `0.0`。

使用映射并经过现有限幅后的 `targets.position` 与实际映射更新时的
`time.perf_counter()` 时间，做因果滑动时间窗线性回归，得到 m/s 速度。
启动时按观测时长连续建立估计，抑制极短采样间隔的噪声放大；释放、暂停、
无效输入或时间异常时清空历史，超过估计窗的断采重新建立。没有位置硬死区
或目标锁定，不改变主从比例或目标限幅。新日志记录映射时间、速度及参数。

现有 IK 输入为位置领先量：`desired = position_gain * e_soft + h * v_target`，
等价于 `h * (v_target + Kp * e_soft)`，其中 `Kp = position_gain / h`。
前馈和位置反馈共同经过原有 RCM 零空间求解与所有原有限幅；没有改 ServoJ
接口或安全阈值。旧的固定周期 `reference_increment` 前馈路径保持原来的禁用状态。

四组回放、延迟闭环仿真、连续性对比及复现命令见
[速度前馈验证报告](analysis/velocity_feedforward_20261011/REPORT.md)。
当前配置未添加新参数，默认行为保持不变；未自动启动真机。

## 目录索引

```text
dual_arm_rcm/
├── config/
│   ├── omega7_hardware_migration.json  # 真机 RCM 参数，1.4 mm 上限在这里改
│   ├── pose_gate.yaml                  # 右臂摆位门控和容差
│   └── right_rcm_reference.json        # 右臂参考关节、直线轴和 RCM 点
├── launch/
│   ├── right_unlimited_hardware.launch.py # 右臂真机入口
│   └── pose_gated_shadow.launch.py        # 只读/影子/公共入口
├── scripts/
│   ├── run_pose_gated_rcm.py           # 摆位门控和真机主循环
│   ├── hardware_rcm_runtime.py         # 硬件控制周期、反馈和故障诊断
│   ├── decoupled_rcm_controller.py    # 解耦 RCM 求解
│   ├── omega7_teleop.py                # OMEGA7 读取、离合和目标映射
│   └── pose_alignment_panel.py         # 摆位/自动回位面板
└── tests/                              # 当前硬件链路离线回归

aubo_rcm_driver_v1/
├── src/aubo_rcm_driver_node.cpp        # RTDE + ServoJ 驱动
├── tests/                              # 驱动 worker/保护测试
└── launch/minimal_driver.launch        # 反馈/独立驱动入口
```

`dual_arm_rcm_inverted/`、`aubo-dual-arm-sim/`、`urdf1/`、`end/` 和
`sdk-3.17.7/` 是历史模型、仿真、末端模型或第三方依赖。它们不应被当作当前
右臂真机入口的另一套配置；修改真机行为时以本目录和 `aubo_rcm_driver_v1/`
为准。

## 当前未完成事项

- 倍福/连续体拉丝驱动尚未接入当前控制链；
- 真机实际运动仍需低速、短行程、空载现场验证；
- 需要用现场日志确认 139 ms 事件究竟来自驱动通信还是 Python 停顿；
- MuJoCo 模型和实际 AUBO/工具的零位、外参、碰撞和负载仍需独立标定。

### 前馈＋软化临时真机测试入口

`right_unlimited_hardware.launch.py` 新增可选 `control_config` 参数，默认仍为
`config/omega7_hardware_migration.json`，两项功能保持默认禁用。临时测试配置
`analysis/velocity_feedforward_hardware_test/control_config.json` 当前启用前馈
（时间尺度 0.04 s、估计窗 0.06 s）及位置软化 epsilon 0.0001 m。
临时测试的 XYZ 平移比例现为 0.35（默认仍为 0.25），目标范围为离合
接合参考点周围半径 30 mm（默认 20 mm），是三维球形范围而非每轴独立
±30 mm。主手移动 10 mm，对应映射目标 3.5 mm；实际从手位移仍受 RCM
及关节边界约束。配置仅在启动时读取，切换测试
需退出旧控制进程后使用下述命令重新启动。

```bash
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py \
  control_config:=/home/internuc/test/surgical_rcm/dual_arm_rcm/analysis/velocity_feedforward_hardware_test/control_config.json \
  rcm_debug:=true
```

沿用原有反馈检查、摆位门控及现场人工确认，不跳过门控或自动执行主手动作。
测试过程与是否实际进入控制，以该目录的启动日志和 ROS trace 为准；准备配置
或启动窗口不代表已完成真机动态验证。

### 2026-10-11 频率调整

主手采样改为 500 Hz；硬件映射/RCM 主循环、Python 目标发布和驱动 ServoJ
改为 100 Hz，ServoJ 命令时间同步为 0.01 s。RTDE/JointState 保持 100 Hz，
场景发布及独立 MuJoCo 查看器刷新目标改为 30 Hz，timing 汇总保持约 1 Hz。
RCM 只在新反馈帧到达时求解，所以实际求解频率可能低于主循环频率。
默认硬件配置和临时配置均已同步频率；临时配置当前启用前馈 0.04 s、
估计窗 0.06 s 和软化 epsilon 0.0001 m。默认配置仍禁用两项功能。
需要退出旧进程并重启，源码/配置频率不代表已完成真机实测。

每周期目标步长和步长变化限制保持原值，因此名义目标推进上限从 35 mm/s
变为 50 mm/s；没有修改 RCM、映射比例或安全阈值。前述历史 70 Hz 的回放和
延迟仿真结果保留原记录，不能作为本次 100 Hz 真机效果的验证结果。

## ROS2 迁移说明（2026-10-17）

当前主链路使用 `ament_cmake` / `colcon`、`rclcpp` 和 `rclpy`；不需要 ROS1 master 或 bridge。
`ros2_runtime/` 提供 `surgical_rcm_runtime` 包，用后台单线程 executor 为原有 Tk/MuJoCo 阻塞循环
接收消息。参数是节点本地参数；驱动能力查询使用 ROS2 参数服务，不再访问全局参数服务器。
`config/pose_gate.yaml` 已采用 `pose_gated_rcm.ros__parameters` 格式；launch 参数覆盖 YAML。

关节反馈/命令使用 reliable + keep-last(1)，控制命令订阅深度 10；连接和控制状态使用
transient-local 保留最新状态。ROS2 `Header` 没有 `seq`，上层按严格递增源时间戳去重，
诊断中的接收计数不再反映传输丢帧数；驱动内部 RTDE sequence 仍保留在 timing 中。
重复进程即使使用相同节点名，也会因 DDS 发布端点数量不唯一而被拒绝。

构建产物位于 `.ros2_build/{build,install}`。模型网格、主手 reader 和 SDK 支持文件随包安装。
AUBO SDK 默认复用父目录 `src/aubo_robot/aubo_robot/aubo_driver/vendor/aubo_sdk`，
可在构建命令后附加 `-DAUBO_SDK_ROOT=/实际路径/aubo_sdk`。
旧 ROS1 launch 已移至 `.archive/ros1_launch/`，仅供历史参考。父目录 `src/` 的自有代码和活动 AUBO 包已在后续迁移，见
[工作区说明](../../README_ROS2.md)；本目录脚本仍只构建当前三个 ROS2 包。

验证详情见 [ROS2 迁移与验证记录](../ROS2_MIGRATION.md)。迁移没有启动真机；
软件构建和离线测试结果不能代替控制柜、主手、图形窗口及真机的现场联调。
# 2026-10-20 RCM 面板 line 指令清零

版本2的 RCM 摆位窗口已加入“启动前：line发送值置0”，无需另开旧 PLC 面板。
仅在真机入口启用 line ADS、尚未进入主从且未进行自动回位时可操作；
点击确认后检查 PLC 跟随状态，只清除 line 发送指令并读回确认，结果显示在按钮旁。
它不重定义当前位置，随后开启跟随可能使轴向坐标零运动。
构建并重启原版本2命令即可显示。详见 [LINE_ADS.md](LINE_ADS.md)。
