# 双 AUBO i5H 影子仿真（第一阶段）

用于第一阶段“双主手—双 AUBO”方案的 MuJoCo 影子仿真。普通入口保持完全离线；双主手入口可以读取真实 OMEGA7/OMEGA6，但仍然只控制 MuJoCo，不连接 AUBO 控制柜、倍福或 ADS。

> 这不是安全认证模型，也不能作为碰撞放行、实机控制或临床用途的依据。真实系统必须独立使用控制柜安全 I/O、急停和经过验证的安全系统。

## Windows 环境安装

迁移到另一台 Windows 电脑时，请先阅读 [WINDOWS_ENVIRONMENT.md](WINDOWS_ENVIRONMENT.md)，再使用 [requirements-windows.txt](requirements-windows.txt) 创建 Python 3.11 环境。不要复制旧电脑的 `.conda-env` 文件夹。

## 今天完成的内容

- 完成双 AUBO 外向水平侧装场景：中心距 600 mm、支架高度约 1400 mm、中央长方体立柱和双侧安装支架。
- 导入 `Manipulator-Mujoco` 仓库的 AUBO i5 原生连杆层级、视觉网格、碰撞网格、质量和惯量；保留其灰/橙外观。
- 增加左右各 6 个关节位置滑块（J1–J6），并启用左键旋转三维视角。
- 增加 TCP 位置和姿态控制：X/Y/Z（m）及世界坐标系 Roll/Pitch/Yaw（°）。
- 增加仿真速度/加速度限幅、接触锁存、中柱 TCP 禁区、重力补偿和安全回零。
- 修复姿态控制坐标系错误：姿态误差从 TCP 局部系转换至世界系后再与旋转雅可比求解；5° Roll 跟踪在离线测试中收敛。
- 添加回归测试，验证模型加载、关节执行器、重力保持、安全层、任务空间位置和姿态跟踪。
- 接入 OMEGA7 + OMEGA6 双主手，以按键离合的增量位姿映射控制左右 MuJoCo TCP；读取异常或仿真安全锁存时冻结 TCP 目标。
- 为左右实际 TCP 和 mocap 目标分别加入 X 红、Y 绿、Z 蓝三色局部坐标轴，便于直接观察姿态误差和跟踪过程。
- 使用同一 OpenGL 窗口画中画显示：主画面为自由视角，右下角持续显示机械臂安装正面的固定相机；仍可通过控制窗口按钮切换主画面视角。
- 将双主手DHD采集和重力补偿移入独立1 kHz目标线程；MuJoCo按2 ms步长调度，Tk与画中画限制为60 Hz，避免渲染阻塞主手力刷新。
- 增加50 ms主手数据超时冻结、后台线程异常关闭以及H/S/V三种实测频率显示。

## 运行

PowerShell：

```powershell
cd F:\GJC\surgicalrobot\aubo-dual-arm-sim
conda activate F:\GJC\surgicalrobot\.conda-env
python tools\generate_mjcf.py
python test_realtime_pipeline.py
python test_pose_mapper.py
python test_mujoco.py
python run_mujoco.py
```

`test_mujoco.py` 输出 `PASS` 后再运行交互界面。主画面保持自由视角，右下角是固定正面视角；控制窗口点击“正面视角”也可让主画面暂时切到正面，点击“自由视角”后恢复。三维窗口中左键旋转、右键平移、滚轮缩放，`Esc` 关闭；关闭控制窗口也会结束仿真。

## 使用方式

### 关节控制

直接调节左右 J1–J6 滑块，单位为度。建议一次只改一个关节，并从小角度开始。

### TCP 位姿控制

1. 点击“末端控制准备位”。
2. 等待双臂到位后，点击“用当前 TCP 重置目标”。
3. 勾选“末端目标控制”。
4. 调节 X/Y/Z 或 Roll/Pitch/Yaw。建议位置每次 10–30 mm、姿态每次 2–5°。

红色目标球对应左臂，紫色目标球对应右臂。R/P/Y 是世界坐标系姿态；在 MuJoCo 窗口拖动目标球只改变位置。

## 当前控制结构

```text
关节滑块 / TCP 目标位姿
            ↓
任务空间阻尼最小二乘伺服（位置 + 四元数姿态误差）
            ↓
关节位置目标 → 速度/加速度限制 → MuJoCo 位置执行器
            ↓
接触与 TCP 禁区监测（触发后锁存停止）
```

任务空间部分使用 MuJoCo `mj_jacSite` 计算位置与旋转雅可比。旋转误差由四元数计算，并转换到世界坐标系后再进入旋转雅可比，因此不会把局部姿态误差错误地用于世界系控制。

## 场景与模型假设

- 左右底座中心距：600 mm。
- 左、右 base 位姿分别为 `[-0.3, 0, 1.4] / [0, -90°, 0]` 与 `[0.3, 0, 1.4] / [0, 90°, 0]`。
- 中柱为长方体；支架中心高度为 1.4 m；双侧悬臂长度为 0.2 m。
- i5H 关节限位来自已提供的产品资料；其他连杆动力学为公开 i5 模型数据。
- 红色半透明区域是仿真 TCP 禁区，不参与物理接触计算。

参数集中在 [`config/scene.json`](config/scene.json)。

## 仿真安全层

- J1–J3：30°/s、120°/s²；J4–J6：45°/s、180°/s²。
- 左右臂接触、单臂自碰撞、与支架接触或 TCP 进入中柱禁区时，仿真会锁存停止。
- “安全复位”只解除离线锁存；“仿真安全回零”将仿真重置至安全零位。
- 模型施加重力补偿，避免静止目标下垂。

详细说明见 [SIM_SAFETY.md](SIM_SAFETY.md)。这些措施只对 MuJoCo 有效，不能替代真实硬件安全链路。

## 双主手采集和 MuJoCo 遥操作

当前已通过 Force Dimension SDK 3.17.7 的 DHD 接口同时只读识别两台主手：

- 枚举索引 0：omega.7 右手版，序列号 11255，具有夹持器；
- 枚举索引 1：omega.6 右手版，不支持读取序列号，无夹持器。

运行双主手一分钟只读测试：

```powershell
python -m input_devices.dual_master_reader --duration 60
```

程序使用 `dhdOpenID()` 返回的真实 SDK 设备 ID 继续读取和关闭设备，不假定枚举索引等于设备 ID。

完成只读测试后，将双主手接入 MuJoCo：

```powershell
python run_omega_mujoco.py
```

默认映射为 OMEGA7 控制左臂、OMEGA6 控制右臂。OMEGA7 使用夹爪离合：启动时先完全张开夹爪，合拢约 4 mm 后建立零位并控制，重新张开后保持；OMEGA6 使用按键离合。每次重新接合都会从当时主手和 TCP 位姿重新建立零位，因此不会因主手绝对位置不同而跳变。第一次运行应先只做约 10 mm 的单轴移动，确认 X/Y/Z 方向后再测试姿态。

双主手 MuJoCo 入口现在默认开启 OMEGA7 和 OMEGA6 的重力补偿：

```powershell
python run_omega_mujoco.py
```

重力补偿只作用于 OMEGA 主手，不会向 AUBO 发送指令。需要排查设备且不希望主手电机输出力时，使用 `python run_omega_mujoco.py --no-gravity-compensation`。若某台设备的离合无法使用，可临时添加 `--always-engaged`，但此模式失去松手冻结能力，不建议作为常用方式。

控制一段距离后停止时先看控制窗口状态：出现“位移限幅”或“姿态限幅”表示达到一次离合的映射范围，应松开按钮/张开夹爪，将主手移回舒适位置，再重新接合；出现“仿真安全锁存”表示触发碰撞或禁区，需要处理目标后执行安全复位。离合回中是有限行程主手控制较大机械臂工作空间的正常操作。

控制窗口末尾显示 `H/S/V`：H是双主手及重力补偿线程频率，目标1000 Hz；S是MuJoCo物理步频，目标500 Hz；V是界面与画中画频率，目标60 Hz。`数据龄期`超过50 ms时，TCP目标自动冻结并要求重新接合离合。实时参数位于 `omega_teleoperation.realtime`。1 kHz是调度目标，不代表普通Python/Windows具备硬实时保证，应以运行时实测值为准。

映射参数集中在 `config/scene.json` 的 `omega_teleoperation`：

- `left_master` / `right_master`：两台主手与左右仿真臂的分配；
- `position_scale`：主手平移到 TCP 平移的比例，当前为 3.0（主手 10 mm 对应 TCP 30 mm）；
- `orientation_scale`：主手转角到 TCP 转角的比例，当前为 0.5；
- `max_translation_per_clutch_m`：一次按住离合最多移动 0.35 m；
- `max_rotation_per_clutch_deg`：一次按住离合最多旋转 30°；
- `axis_alignment`：每侧主手坐标系到 MuJoCo 世界坐标系的旋转矩阵。

`clutch_source` 当前指定 OMEGA7 使用 `gripper`、OMEGA6 使用 `button`。`gripper_clutch` 中的 `engage_travel_m=0.004` 表示从完全张开位置合拢 4 mm 后接合，`release_travel_m=0.002` 提供释放回差。左右两侧 `axis_alignment` 当前都按俯视方向，将 OMEGA7 和 OMEGA6 绕 MuJoCo 世界 Z 轴逆时针旋转 90°。

当前 `axis_alignment` 暂设为单位矩阵，必须根据实际摆放方向做小范围验证和调整。矩阵必须是行列式为 +1 的旋转矩阵，不能直接使用镜像矩阵。

## 已知限制与下一步

- 当前是 i5 模型，不是厂家确认的 i5H CAD/MJCF；拿到 i5H 的 CAD、惯量、TCP 和零位数据后应替换并重新验证。
- 仿真收敛精度不等于真实绝对定位精度。实机前需要标定双臂基座外参、关节零偏、工具 TCP、主手坐标系及手眼关系。
- 双主手当前只在 Windows 下通过 `dhd64.dll` 工作；Linux 动态库加载和设备规则尚未实现。
- 当前只有主手重力补偿，没有碰撞力、虚拟墙或 AUBO 反馈力。
- 尚未加入 ADS、TwinCAT、AUBO SDK 或网络通信。下一阶段应完成坐标方向验证和双臂主从操作记录，再建立与仿真完全隔离的 `AuboSdkAdapter`；实机接口默认禁用，单独审查后才可启用。

## 文件索引

- `run_mujoco.py`：交互仿真和控制窗口。
- `task_space_controller.py`：双臂 6D TCP 任务空间伺服。
- `simulation_safety.py`：离线限幅、碰撞和禁区锁存。
- `input_devices/omega7_reader.py`：单台 OMEGA6/OMEGA7 的 DHD 只读封装。
- `input_devices/dual_master_reader.py`：同一进程中的 OMEGA7 + OMEGA6 双主手只读管理器。
- `teleoperation/pose_mapper.py`：带离合、坐标对齐和范围限幅的 6D 增量映射。
- `run_omega_mujoco.py`：双真实主手控制双 MuJoCo AUBO 的独立入口。
- `picture_in_picture_viewer.py`：自由主视口和右下角固定正面视口的 GLFW 画中画渲染器。
- `teleoperation/realtime_pipeline.py`：独立双主手采集、重力补偿、最新值缓冲与线程异常管理。
- `test_realtime_pipeline.py`：不连接真实设备的实时线程与退出关闭测试。
- `test_pose_mapper.py`：不打开硬件的位姿映射数学回归测试。
- `tools/generate_mjcf.py`：生成双臂侧装 MJCF。
- `test_mujoco.py`：回归测试。
- [JOINT_CONTROL.md](JOINT_CONTROL.md)、[TASK_SPACE_CONTROL.md](TASK_SPACE_CONTROL.md)：操作说明。
- [MODEL_PROVENANCE.md](MODEL_PROVENANCE.md)：模型来源和覆盖项。

## 模型来源与许可证

当前模型基础来自 `ian-chuang/Manipulator-Mujoco` 仓库的 `aubo_i5.xml`（提交 `f2d7d776a74034387e825dec6a13a91b1e1f493e`），包含其视觉/碰撞网格和动力学参数。该仓库采用 MIT 许可证，全文见 [THIRD_PARTY_LICENSE_MANIPULATOR_MUJOCO.txt](THIRD_PARTY_LICENSE_MANIPULATOR_MUJOCO.txt)。
