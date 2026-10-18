# 版本1号 — 2026-10-17

用户指定基线：虚拟参考增量跟随，保留限速与滞后减速，关闭实测位置纠偏。
这是一份已知有现场故障的版本记录，不是通过真机验收的版本。

固定命名配置：`dual_arm_rcm/config/version1.json`。
旧路径 `analysis/velocity_feedforward_hardware_test/stationary_filter_config.json`
保持相同内容，原命令仍可用。正式 launch 不传配置时仍使用原正式配置，不自动
切换为版本1号。目标追踪可选实现和独立试验配置保留，但不属于版本1号运行模式。

| 参数 | 版本1号 |
| --- | --- |
| 求解/跟踪模式 | `virtual_reference` / `incremental` |
| 平移、虚拟进给速度 | 5 mm/s |
| 平移输入加减速度 | 25 mm/s²（不是逐关节加速度保证） |
| 六轴参考速度 | 0.1 rad/s，约 5.7°/s |
| 领先减缓/保持阈值 | 0.005 / 0.015 rad |
| 上位机超前报错 | 关闭；驱动 0.025 rad 默认保护保留 |
| 位置纠偏/虚拟 RCM 回正 | 0.0 / 0.02 |
| target 范围 | 初始参考点周围半径 30 mm；旋转 90° |
| 主手滤波/输入超时 | 50 ms / 50 ms |
| 静止保持 | 关闭 |

退出旧进程后启动：

```bash
cd /home/internuc/test/surgical_rcm
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py \
  control_config:=$PWD/dual_arm_rcm/config/version1.json \
  rcm_debug:=true
```

## 已知问题（均未在本次修复）

1. **ServoJ 队列满**：现场驱动 pid 38448，时间戳 `1792251243.894130621`，
   `servo_command_rejected|code=2`。SDK `motion_control.h` 定义 code=2 为
   `AUBO_QUEUE_FULL`。配置周期/指令时长 10 ms，故障调用间隔 3.653303 ms，
   RPC 耗时 0.76765 ms，反馈年龄 5.970896 ms，命令年龄 14.02199 ms。
   `target_lead_rad=0.0028236588` 是最近成功发送记录，不一定是拒绝指令的领先量。
   驱动锁存故障，上位机随后报告 ServoJ 已退出。短调用间隔提示调度追赶/发送
   节拍可能导致积压，**根因尚未证实**。后续检查连续发送间隔、调度逻辑和控制器
   队列行为，不把返回码忽略为成功，也不据此直接放宽保护。
   原始证据保存在 [servo_queue_full_20261017.log](servo_queue_full_20261017.log)。
2. **主手样本超时**：此前现场 pid 37997 报样本超时，阈值 50 ms；需要补充故障
   瞬间样本年龄和采样/调度耗时，暂不能定位为 USB、SDK 或线程调度问题。
3. **查看器退出异常**：现场出现退出时 `-11`，此前亦有无法退出而被 SIGKILL。
   属于另一路清理问题，尚未定位。
4. **末端可能到不了 target**：增量模式在限速后丢失的位移不补齐；位置纠偏为零，
   不保证停止后目标重合。真实 RCM 精度仍取决于跟踪和标定。
5. **4 项既有离线回归失败**：`test_hardware_target_lead.py` 中旧减速、0.7 mm
   上限、领先收益和关闭斜坡预期与现状不一致；保持原测试与历史结论，不因清理
   测试宣称这些问题已修复。

## 测试清理范围

删除 `test_position_softening.py`（2 项）、`test_target_velocity.py`（6 项），
版本1号关闭位置纠偏且不使用速度领先前馈。另删虚拟目标追踪/两试验配置对照
3 项及硬件循环目标追踪模式 1 项，共移除 12 项非版本1号专项测试；不删除功能代码。
原文件保存在 `tests_before_cleanup.tar.gz`，不参与 unittest 自动发现。
保留限速、RCM、映射、反馈、摆位、异常退出、驱动等回归；增加版本1号配置
一致性检查。可选功能的测试覆盖相应减少，历史测试结果不重写为当前结果。

源码快照 `source_snapshot.tar.gz` 与 `source_sha256.json` 用于核对后续改动；
仅包含本次控制相关源码/配置/测试和说明，不含外部 SDK、网格资源、运行环境或
构建产物，不是可单独部署的完整工作区。
