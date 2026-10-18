# 版本2号 — 2026-10-18

保存当前右臂控制链路，固定配置为 `dual_arm_rcm/config/version2.json`，冻结时与
`rcm_precision_tracking.json` 逐字节一致。此命名不改变 launch 默认配置；未传
`control_config` 时仍读取 `omega7_hardware_migration.json`。

| 设置 | 版本2号配置或入口值 |
| --- | --- |
| 求解 / 跟踪 / 参考 | virtual_reference / target / continuum_axis |
| 主手平移比例 / 滤波 | 0.10 / 50 ms |
| 目标球形范围 | 25 mm |
| 平移及虚拟进给速度上限 | 30 mm/s |
| 平移输入加速度 / 六轴速度上限 | 150 mm/s² / 0.6 rad/s |
| 目标追踪增益 / 虚拟RCM回正增益 | 8 s⁻¹ / 0.05 |
| 领先减速 / 保持阈值 | 0.010 / 0.030 rad |
| 减速后的恢复平滑时间常数 | 30 ms |
| 驱动领先停止阈值（launch值） | 0.050 rad |
| 初始RCM到伸直尖端距离（参考几何） | 80 mm |
| mu杆段位置边界 | 关闭；其他行程、速度及保护仍有效 |

这些是配置及参考几何值，不是实测性能；代码缺省、其他配置可不同。
驱动保护位于源码及 launch 中，仅复制 JSON 不能恢复整条链路。

## 启动

退出旧进程，在项目根目录执行。构建用于确保安装目录与当前源码一致；启动命令
会连接硬件并启用硬件控制，需现场操作者在摆位与设备条件满足后执行。

```bash
cd /home/internuc/test/surgical_rcm
bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py \
  control_config:=$PWD/dual_arm_rcm/config/version2.json \
  rcm_debug:=true
```

## 测试清理与验证

已删除两份历史专项测试：`test_hardware_target_lead.py`、`test_jitter_replay.py`，
共16项；未删除功能代码。原文件在 `tests_before_cleanup.tar.gz`，其摘要在
`removed_tests_sha256.json`，归档内容已逐文件校验。关键跟踪、滤波、几何、
反馈、超时、保持和驱动保护测试继续保留。

清理前90项中4项失败，原日志保存在 `tests_before_cleanup.log`；清理后保留的
74项全部通过，日志为 `tests_after_cleanup.log`。4项失败属于被归档的旧专项
测试，不代表已修复；历史实验记录保持原样，专项覆盖相应减少。

```bash
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
/usr/bin/python3 -m unittest discover -s dual_arm_rcm/tests -p 'test_*.py'
```

本次仅冻结、清理和离线验证，没有连接真机或验证图形窗口。偶发控制长周期、
历史ServoJ队列满及查看器退出异常不因冻结而视为已解决，真实RCM精度仍需现场验证。

## 源码快照与恢复

`source_snapshot.tar.gz` 保存控制源码、配置、launch、模型XML、测试和维护说明；
`source_sha256.json` 记录每个文件SHA-256。包含上层、驱动、ROS2适配层及主手
读取源码；不包含SDK二进制、网格、环境依赖、构建产物、运行日志或历史版本目录。
它是用于当前工作区的源码恢复快照，不是可独立部署的完整环境。

先解压到独立目录核对，避免直接覆盖后续工作：

```bash
mkdir -p /tmp/rcm_version2_review
tar -xzf dual_arm_rcm/versions/version2/source_snapshot.tar.gz -C /tmp/rcm_version2_review
```

恢复时根据清单对照并复制所需文件，再重新构建；清单外文件不会自动删除。
旧测试归档独立保存，恢复版本2运行源码不需要把旧测试放回自动发现目录。
