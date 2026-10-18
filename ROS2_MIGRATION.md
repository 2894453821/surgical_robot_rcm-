# ROS2 Jazzy 迁移与验证

日期：2026-10-17。目标环境：Ubuntu 24.04、ROS2 Jazzy、系统 Python 3.12。

## 范围

本次迁移 `surgical_rcm/` 当前右臂链路：`dual_arm_rcm`、`aubo_rcm_driver`，
以及新公共包 `surgical_rcm_runtime`。父工作区 `src/` 已在后续任务中一并迁移，见
[工作区说明](../README_ROS2.md)；其他研究目录不属于当前迁移范围。保留用户已有未提交改动，没有提交 Git。

| 内容 | 当前实现 |
| --- | --- |
| 构建 | ament_cmake / colcon，构建输出 `.ros2_build/` |
| C++ 驱动 | 原生 rclcpp Node，单线程 executor 串行处理命令回调 |
| Python 通信 | 公共 rclpy context，后台 executor 服务原有 Tk/MuJoCo 阻塞控制循环 |
| 启动 | `.launch.py`，关键节点退出会停止 launch，独立查看器退出不影响控制 |
| 参数 | 节点本地参数与 `ros__parameters` YAML；远程能力通过参数服务查询 |
| 发布者检查 | DDS 端点检查，包含同名重复进程检查 |
| 消息 | sensor_msgs/msg/JointState、std_msgs/msg/String、Float64MultiArray |
| 反馈去重 | 严格递增源时间戳；ROS2 Header 不含 seq |
| QoS | reliable；反馈/目标 keep-last(1)，驱动控制订阅深度 10；状态 transient-local |
| SDK | AUBO_SDK_ROOT CMake 配置，不再通过 ROS1 rospack 查找 |
| 关闭 | SIGINT/SIGTERM 先执行禁用钩子，再销毁 Python DDS context |

RCM 求解器、模型和硬件 JSON 参数与迁移前快照逐字节一致。
反馈源时钟仍须同步；重复或倒退时间戳不刷新 watchdog。上层反馈接收计数
表示接受的消息数量，不能再用它估算 ROS1 transport seq 的丢帧数。
只读驱动能力参数不接受 launch 或运行时修改。

旧 ROS1 launch 位于 `.archive/ros1_launch/`，作为历史参考，不安装到 ROS2 包。

## 构建与使用

在 `surgical_rcm/` 下执行。系统需要已安装 ROS2 Jazzy、colcon、ament_cmake_pytest、
python3-numpy、python3-scipy、python3-yaml、python3-tk；本机已有这些组件。
MuJoCo 保持原环境的 3.13.0 版本，改用匹配 Python 3.12 的 wheel：

```bash
/usr/bin/python3 -m pip install --no-deps --target .ros2_build/python -r requirements-ros2.txt
bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
```

不要激活原 Python 3.11 Conda 环境。构建脚本显式使用系统 Python；
环境脚本加载 ROS2 overlay 和项目内依赖路径。

默认 AUBO SDK 路径为父工作区的
`src/aubo_robot/aubo_robot/aubo_driver/vendor/aubo_sdk`。
其他部署可在构建命令末尾追加 `-DAUBO_SDK_ROOT=/实际路径/aubo_sdk`。
SDK 动态库通过 RPATH 解析，搬迁 SDK 后应重新构建。
`OMEGA7_DHD_LIBRARY` 或 launch 的 `omega7_dhd_library` 参数可指定主手动态库。
模型、网格、主手 reader 和 SDK 支持文件随安装输出部署。

只读摆位入口（仍会连接机器人读取反馈，需操作者主动执行）：

```bash
ros2 launch dual_arm_rcm pose_gated_shadow.launch.py \
  preflight_only:=true hardware_motion_enabled:=false
```

显式真机入口：

```bash
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py
```

## 验证与已知问题

本次没有运行任何真机入口，没有连接 AUBO 或 OMEGA7，也没有验证图形窗口。

- 三个 ament 包编译成功，生产驱动链接现有 AUBO SDK。
- 两项 C++ 测试通过：生产 ROS2 驱动 + 假 SDK 的故障/超时/回位回归，以及 servo guard。
- rclpy 本机 DDS 测试通过：后台回调、transient-local 晚加入订阅者、远程参数、重复端点拒绝。
- 摆位门控三项测试通过；ROS2 launch 参数解析通过。
- 完整原有 Python 回归：64 项中 60 项通过，4 项失败，均位于 `test_hardware_target_lead.py`。

这四项失败是现有测试对旧调参或速度收益的预期与当前代码不一致：

| 测试 | 现象 |
| --- | --- |
| `test_reference_progress_preserves_joint_bounds` | 预期推进上限 0.0007 m，当前 JSON 为 0.0014 m |
| `test_rcm_slowdown_and_recovery_are_unchanged` | 旧误差阈值下预期 slowdown=0.5，当前结果为 1.0 |
| `test_lagged_plant_tracking_improves_without_changing_slew` | 放大 lead 未得到测试要求的 20% 收益 |
| `test_unramped_master_retains_workspace_and_release_behavior` | 关闭步长限幅后仍保留步长变化限制，与旧断言不一致 |

四项均已在迁移前快照的测试、求解器、模型及配置下复现相同失败；仅借用迁移后
通信模块完成 Jazzy 环境中的导入，测试场景本身不调用 ROS 通信。
没有为使旧测试通过而改动当前硬件控制参数，也未跳过或标记这些测试为通过。

完整回归命令：

```bash
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
PYTHONPATH="$PWD/aubo-dual-arm-sim:$PYTHONPATH" \
  /usr/bin/python3 -m unittest discover -s dual_arm_rcm/tests -v
```

本次构建、完整回归和快照对照日志保存在 `.ros2_build/verification/`。
硬件、主手设备和图形界面仍需现场验证；现有硬件参数说明见
[`dual_arm_rcm/README.md`](dual_arm_rcm/README.md)。

## 2026-10-17 现场启动日志兼容修复

现场日志显示已连接 AUBO RPC/RTDE，随后摆位等待循环的
`loginfo_throttle()` 抛出 `Requested logging filters cannot be changed between calls`，
控制节点退出并触发 launch 停止驱动。该日志不代表已进入主从控制。
根因是适配层 `_log()` 被 rclpy 识别为所有日志的同一调用位置，混用严重级别
也会报错。现将适配层文件注册到 Jazzy 的 `rcutils_logger._internal_callers`，
由真实业务调用位置区分严重级别及节流状态；此处依赖 Jazzy 的内部接口，
升级 rclpy 时应重跑日志回归。

新增回归使用真实 rclpy 日志过滤器，验证普通 INFO/WARN/ERROR 混用、两个不同
周期的独立节流位置、重复调用抑制及源文件归属。修复前复现异常，修复后本机
DDS/日志共 5 项测试通过；没有连接硬件或执行图形测试。
现场查看器在联动退出时还报告 `-11`，原因尚未确认；Wayland 窗口位置警告与
该崩溃的因果关系未验证，本次日志修复不能视作查看器退出修复。
