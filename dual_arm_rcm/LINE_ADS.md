# 版本 2：仅发送 line

当前启动顺序：摆位后确认进入RCM，先连接 `192.168.0.7`，读取 `K_line`
和line实际位置并建立基准；这一步不写运动目标。随后启动主手并等待AUBO
使能确认，进入控制循环后仍须握合现有RCM离合才写 `MAIN.JointDataArray[0]`。
启动未握合、松手或暂停时不下发line，松手清除尚未发送的目标。
每次握合以该轮模型line目标为新增量零点，以上一条成功下发的PLC目标
为接续基准；首次握合使用启动时读取的PLC位置。第一帧保持原目标，
后续只叠加本轮模型line增量，沿用毫米与 `K_line` 换算。
这与 `src/surgical_robot_tele/src/surgicalRobotTele.cpp` 的动态零点接续
思路一致；此处按用户要求松手停止写入，不持续重复写保持值。
重设增量零点不等于写PLC位置0，也不修改PLC实际坐标。
已进入SDK调用的一条写入无法撤回，仍保留在途超时检查；再次握合时
发送线程先处理该次结果，再建立新基准。没有自动重连或补发松手期间位移。
面板清零是独立的一次写入，不受此连续发送时序影响。

本次135项离线回归、12项构建测试通过，已安装并核对实际入口文件。
包含3000周期反复握合/松手、重新取零点、丢弃待发目标与在途超时保护。
日志 `/tmp/rcm_line_clutch_regression.log`、`/tmp/rcm_process_build.log`；
未连接真机验证，退出旧程序后用原版本2命令重启生效。

当前版本2设置 `forward_direction=-1`，仅反转主手X前后推拉；
比例仍为2.0，左右/上下及姿态映射不变。已按用户要求取消20倍放大，
`line_ads.output_multiplier=1`，例如原始值0.02仍发0.02。
PLC目标显示按实际发送值计算，清零按钮仍发0。尚未真机复测。

版本2当前 RCM 摆位控制面板现已直接提供 **“启动前：line发送值置0”**，
位于摆位操作按钮下方的独立一行，无需启动旧 PLC 面板。使用
`right_unlimited_hardware.launch.py control_config:=.../version2.json`，
构建并重新启动后显示。仅真机入口且当前配置启用 line ADS 时可用，
影子/仅检查入口禁用。目标地址来自当前配置。
面板与后续主从循环共用 `control_config` 指定的 JSON 路径；
已修正首版误读摆位几何字典、导致版本2按钮始终显示未启用的问题。

点击确认后，读取 PLC 的 `MAIN.MasterRequest`、`MAIN.bMasterFeedActive`、
`MAIN.bExtModeActive`；任一有效或读取失败均不写入。仅写
`MAIN.JointDataArray[0]=0` 并读回确认，结果持续显示在按钮旁。
自动回位进行中、回位请求待处理或已经确认进入 RCM 时拒绝清零。
连接仅用于本次操作，随后关闭；不重试、不改使能或机械零点。
应先停止其他 ADS 发送程序；PLC 状态检查不能代替跨进程写入互斥。
写入后开启跟随可能使轴向坐标零运动。启动 RCM 时仍读取 PLC 实际位置
建立原始基准；当前倍率1恢复首帧目标与启动实际位置的对齐。
清零不代表之后的首帧指令必定为0。未进行真机清零验证。

配套旧 `src/surgical_robot_tele` 的 PLC 控制面板新增
“启动前：line发送值置0（192.168.0.7）”：只写 `MAIN.JointDataArray[0]=0`
并读回确认，用于主从启动前清除上次残留指令；主从已运行时拒绝。
不会触发 PLC 当前位置置零，也不修改本 RCM 的启动实际位置对齐逻辑。
应在启动 RCM 发送循环之前使用，避免两个程序同时写 line。

版本 2 当前使用 `decoupled_line_motion_weight=5.0`（首轮为 1.5），提高 line 分配偏好。
此参数改变运动分配；ADS数据倍率单独由 output_multiplier 指定。
前后比例为 2.0、目标范围 ±60 mm；其余方向比例仍为 0.1，
横向目标范围半径仍为 25 mm。只改前后映射与 line 分配，原速度、
模型行程及 RCM 约束保留；当前发送倍率为1，真实效果仍需实测。

硬件循环在握合且原有健康检查通过时，将同一周期求解目标 `q_target[6]`
交给独立ADS线程写入 `MAIN.JointDataArray[0]`（LREAL）。
控制循环不等待ADS回包后才发布AUBO关节。邮箱只保留一个最新目标，
慢通信时覆盖尚未发送的旧目标，不排队补发。不写整个数组，不写其余
五个柔性轴元素，不写 PLC 使能、主从模式、复位或置零请求。六轴 AUBO
发布链路保持原样。仿真入口不连接 ADS。

`config/version2.json` 的 `line_ads` 已启用：用户确认目标 192.168.0.7，
轴单位为 mm；AMS Net ID 沿用旧 src 的 5.105.83.149.1.1。
`position_units_per_m=1000.0`，正方向暂按模型与 PLC 一致配置，尚未实机验证。
旧 src 的目标为从臂 1：192.168.0.7 / 5.105.83.149.1.1；
从臂 2：192.168.0.9 / 5.166.152.239.1.1。端口 851。
`position_units_per_m` 表示模型正向移动 1 米对应的 PLC 轴工程单位，
若 NC 单位为毫米且方向一致则为 1000；方向相反则为 -1000。
不能把旧主手输入映射中的 0.4 当作此处的单位换算。

进入硬件控制时只读 PLC 的 `MAIN.K_line` 和 `MAIN.line.NcToPlc.ActPos`。
每轮握合记录第一帧求解的模型line作为增量零点；握合期间发送：

```
JointDataArray[0] = 本轮接续发送值
                   + (模型line目标米 - 本轮握合零点米)
                     * position_units_per_m / K_line * output_multiplier
```

首次的“本轮接续发送值”为启动PLC实际位置 / K_line * output_multiplier；
以后使用上一条成功写入的发送值。松手不执行此发送，第一帧增量为0。

本地 PLC 工程定义 K_line=50，运行时读取在线值。原始基准避免直接把模型
84 mm参考伸出量当成PLC绝对坐标；倍率为1时保持首帧实际位置对齐，
当前倍率已恢复为1。它不替代物理安装与RCM标定。
PLC 应已处于所需的使能/跟随状态；不要同时运行旧 ADS 节点写同一个数组。
本次没有新增 line 实测反馈进入求解，控制期间仍沿用模型 line 状态。

仿真查看器左上角的 LINE ADS 显示最近一次成功写入：

- `Write sequence`：成功写入计数。
- `ADS raw value`：实际传给 `MAIN.JointDataArray[0]` 的 LREAL。
- `PLC target (mm)`：原始值乘 K_line 后换算的 PLC 位置目标。
- `Model line (mm)`：本次求解的 line 模型位置。
- `K_line`、`Age (ms)`：换算系数、距离成功写入的时间。

使用 `/surgical_rcm/control_signals` 的 `line_ads` 字段，不额外访问 PLC。
UI和control_signals以约30 Hz发布最新值；每周期数据保留在debug trace，
不是让屏幕逐帧回放 100 Hz 的旧数据。未成功写入显示 Waiting，
数据年龄超过 500 ms 显示 STALE，失败不会增加成功计数或覆盖上一成功值。
离合松开时停止发送，因此 `STALE` 仅表示最后写入较旧，不代表ADS故障。
这里显示命令而非电机实际反馈。英文标签避免 MuJoCo 字体缺少中文字形。

2026-10-20 现场出现 1861 超时，堆栈位于每周期 `adsGetHandle`。
现沿用旧 src `AdsVariable` 的生命周期：启动时取得一次句柄，
循环通过该句柄直接写单个 LREAL，退出时释放；每周期从三次 ADS 请求
减为一次。仍使用 pyads 封装，未迁移整个旧 ROS 节点或其余轴逻辑。
启动阶段超时为1000 ms，运行写入超时20 ms。此前同步写的等待包含在
publish_ms中，会直接延迟AUBO目标发布；当前已移至独立发送线程。
publish_ms现为入队、健康检查和AUBO发布总耗时，另记line_enqueue_ms、
aubo_publish_ms。line_ads_status含提交/在途序号、覆盖计数、
最近成功写入的ads_write_ms、queue_wait_ms及command_age_ms。

版本2 `max_command_age_s=0.05`，代码缺省同为50 ms，合法范围(0,80 ms]。
仅对尚未完成的发送计时：排队或在途超过50 ms、迟到成功均判为过期，
不断替换待发目标不会延长未确认发送的期限。
已成功写入且无待发任务时不报ADS超时；上层断更仍由原AUBO看门狗保护。
acknowledged_command_age_ms仅供观测，outstanding_age_ms表示未完成发送的年龄。
现场曾出现写入仅1.50 ms、无待发/在途却因旧指令59.8 ms误报，现已修正。
过期、SDK错误均沿原异常路径
请求AUBO停止；不自动重连或补发旧目标。主手50 ms保护及驱动保护未放宽。
退出先丢弃待发送目标，再等待在途RPC结束；无法撤回已进入SDK的写入。
主手诊断增加读取/重力补偿/状态调用耗时、当前阶段、样本与发布年龄。
这解决同步ADS阻塞路径，不保证消除系统调度、求解或SDK采样延迟。
关闭连接不清零目标、不修改 PLC 模式；PLC 保留最后目标，PLC 侧停止策略
仍由现有程序负责。ADS 与 AUBO 两次写入并非原子同步。
异步输出也不是双轴物理同步：line仍无实测反馈进入求解，
50 ms指令年龄检查不能代替PLC停止策略或真实RCM验证。

本次111项Python离线测试通过；20 ms假ADS延迟对比中，同步路径约33 Hz，
异步路径约100 Hz。结果是软件等待的隔离验证，不是真机性能保证。
详见 [卡顿排查报告](analysis/line_ads_scheduling_20261020/REPORT.md)。

依赖安装（项目根目录 surgical_rcm 下）：

```bash
/usr/bin/python3 -m pip install --target .ros2_build/python -r dual_arm_rcm/requirements-ads.txt
bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh
```

沿用现有版本 2 启动方式，显式传入 `config/version2.json`。历史
`versions/version2` 冻结快照保留原样。2026-10-20 离线回归 79 项通过，
其中 5 项为模拟 PLC 的 ADS 合约测试；未连接 PLC 或进行真机验证。
