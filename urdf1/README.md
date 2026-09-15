# 经鼻手术机器人仿真

该项目包含 UR 主臂、直线/旋转机构和六节蛇骨的 MuJoCo 模型，以及 RCM
约束控制原型。

## 环境

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

## 模型校验

无需图形界面：

```bash
PYTHONPATH=src python -m surgical_rcm.main --validate-only
```

## RCM 演示

需要可用的桌面/OpenGL 环境：

```bash
PYTHONPATH=src python -m surgical_rcm.main --seconds 30
```

默认模型为 `urdf/mjmodel.xml`，也可通过 `--model` 指定其他 MJCF 文件。

## 当前模型自由度

模型包含 14 个单自由度关节：

- UR 主臂：`uR1`～`uR6`
- 远端直线与轴向旋转：`line`、`xz`
- 蛇骨：`sg1`～`sg6`

研究方案中的“12 自由度”需要在实验前进一步明确口径；程序校验以模型实际
的 14 个关节为准。
