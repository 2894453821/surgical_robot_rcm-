# Windows 环境与依赖安装清单

本文用于把当前双 AUBO MuJoCo 仿真项目迁移到另一台 Windows 电脑。当前阶段只连接 OMEGA 主手并驱动仿真，不向真实 AUBO 下发运动命令。

## 1. 系统软件

- Windows 10/11 64 位。
- Git for Windows，用于克隆和更新仓库。
- Miniconda 或 Miniforge 64 位，使用 Python 3.11。
- Force Dimension Haptic SDK 3.17.7 Windows x64，以及官方 USB 驱动。
- 显卡厂商提供的最新稳定驱动，需支持 OpenGL。
- 如果加载 `dhd64.dll` 报缺少运行库，再安装 Microsoft Visual C++ 2015–2022 Redistributable x64。

Force Dimension SDK 建议放在项目同级目录，并确认下面的文件存在：

```text
D:\surgicalrobot\sdk-3.17.7\bin\dhd64.dll
```

建议目录结构：

```text
D:\surgicalrobot\
├── aubo-dual-arm-sim\
├── sdk-3.17.7\
└── .conda-env\
```

盘符可以修改，但不要把旧电脑的 `.conda-env` 直接复制到新电脑。

## 2. 创建 Python 环境

在 Anaconda Prompt 中执行：

```powershell
conda create --prefix D:\surgicalrobot\.conda-env python=3.11 -y
conda activate D:\surgicalrobot\.conda-env
cd D:\surgicalrobot\aubo-dual-arm-sim
python -m pip install --upgrade pip
python -m pip install -r requirements-windows.txt
```

检查 Python 与核心包：

```powershell
python --version
python -c "import mujoco, numpy, glfw; print(mujoco.__version__, numpy.__version__)"
```

## 3. 离线仿真验收

先不要连接真实机械臂，也不要启动主手电机输出。依次执行：

```powershell
python test_realtime_pipeline.py
python test_pose_mapper.py
python test_mujoco.py
python run_mujoco.py
```

前三项应通过，最后一项应打开双臂 MuJoCo 界面，并可使用鼠标和控制窗口。

## 4. OMEGA6/OMEGA7 验收

安装 Force Dimension 驱动和 SDK 后，先检查设备枚举和只读采集：

```powershell
python -m input_devices.omega7_reader --list
python -m input_devices.omega7_reader --device-id 0 --duration 10
python -m input_devices.omega7_reader --device-id 1 --duration 10
python -m input_devices.dual_master_reader --duration 10
```

第一次接入 MuJoCo 时关闭重力补偿：

```powershell
python run_omega_mujoco.py --no-gravity-compensation
```

确认设备编号、坐标方向、离合和急停操作均正确后，才使用默认命令：

```powershell
python run_omega_mujoco.py
```

默认命令会启用 OMEGA6/OMEGA7 的重力补偿，即主手电机会输出力。运行前应握稳主手，保证人员和机构周围无障碍，并随时准备停止程序。

## 5. AUBO SDK（后续阶段）

当前代码尚未调用 AUBO SDK，因此依赖文件中不自动安装 `pyaubo_sdk`。以后接真实机械臂时，应使用 AUBO 提供、与控制柜软件和 SDK 0.24.0 对应的 Windows x64、Python 3.11 wheel；不要随意从第三方源安装同名包。

真实机械臂接入应按以下顺序推进：

1. 电脑与两台控制柜使用独立网卡或交换机连接，设置互不冲突的静态 IP。
2. 先建立只读反馈程序，通过 RTDE 端口（当前资料为 TCP 30010）读取两臂关节位置和状态。
3. 只把真实关节反馈显示在 MuJoCo 中，进行关节顺序、单位、零位和侧装基座方向核对。
4. 完成超时、断线、急停、限位和状态机验证后，再单独审核真实运动命令通道。

在只读影子模式验收完成前，不允许程序向 AUBO 下发运动指令。

## 6. 不需要复制或提交的内容

- `.conda-env/`
- `__pycache__/`
- `*.pyc`
- 本机 SDK 动态库、驱动安装目录和设备日志

这些内容应在新电脑重新安装或生成。仓库只保存源码、模型、配置、依赖清单和说明文档。

## 7. 完成检查表

- [ ] Python 为 3.11 64 位。
- [ ] `pip install -r requirements-windows.txt` 成功。
- [ ] 三个离线测试全部通过。
- [ ] MuJoCo 双臂模型、鼠标视角和右下角正面视图正常。
- [ ] Force Dimension 驱动能识别两台主手。
- [ ] 两台主手只读采集稳定，设备编号与左右分配已记录。
- [ ] 无重力补偿遥操作验证通过后，才测试重力补偿。
- [ ] AUBO 接入保持只读影子模式，尚未启用真实运动。
