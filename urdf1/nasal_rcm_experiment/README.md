# 经鼻机器人圆台通道

本目录是研究方案的独立实现。当前阶段包含严格RCM场景、C4圆台和蝶窦等效
椭球工作区、12自由度约束逆运动学、自由度向后消除、路径实验及方向灵巧度
分析，不修改原始 `urdf/mjmodel.xml`。

## 坐标约定

- 通道入口中心为局部坐标原点；
- 局部 `+z` 轴从入口指向通道深部；
- `origin_world_m` 和 `rotation_world_from_channel` 将通道局部坐标转换到
  MuJoCo 世界坐标；
- 所有长度使用米。

通道内部满足：

```text
0 <= z <= length
sqrt(x^2 + y^2) + tool_radius + safety_distance <= radius(z)
```

当前实验几何为：

- C1：严格RCM；
- C4：入口半径8 mm、出口半径13 mm、高40 mm的前窄后宽圆台；
- C4末端工作区：半轴13×11×11 mm的椭球，与圆台末端轴向重合3 mm；
- 器械半径2 mm，安全距离0.1 mm。

这些是参数化实验默认值，不代表真实儿童解剖尺寸。获得测量数据后，只需修改
`configs/channels.json`。

> 2026-07-04：C4半径已由旧实验的5/8 mm先调整为10/15 mm，随后调整为
> 8/13 mm。此前生成的实验CSV不一定对应当前几何，需要重新运行后才能用于
> 当前几何结论。

## 12自由度实验模型

`models/mjmodel_12dof.xml`由原始MJCF生成，并增加：

```text
sg3 = sg1
sg4 = sg2
```

因此模型保留14个运动关节坐标，但只有12个独立自由度。验证命令：

```bash
conda run -n python310 python scripts/validate_12dof_model.py
```

蛇骨前四节由两个固定tendon驱动，`sg1`～`sg4`不再保留独立执行器，因此
MuJoCo模型的控制输入数 `nu=12`。重新生成实验模型：

```bash
conda run -n python310 python scripts/build_12dof_model.py
```

## 验证

```bash
cd nasal_rcm_experiment
python scripts/validate_channels.py
python -m unittest discover -s tests
```

生成通道剖面图（需要 Matplotlib）：

```bash
python scripts/plot_channels.py
python scripts/plot_channels_3d.py
```

输出文件为：

- `figures/channel_profiles.png`：轴向剖面；
- `figures/channel_profiles_3d.png`：三维圆台对比。

项目已有的 `python310` Conda 环境可直接运行：

```bash
MPLCONFIGDIR=/tmp/matplotlib-cache conda run -n python310 \
  python scripts/plot_channels_3d.py
```

## MuJoCo机器人场景

使用 `python310` 环境加载12自由度实验模型。生成模型时依据 `fix_Link` 网格
的最远端，在 `sg6_Link` 局部坐标 `[10, 0, 0] mm` 添加 `ee_site`。初始化时
令真实尖端 `ee_site`
位于椭球中心；椭球中心距入口48 mm，因此其近端极点位于37 mm处，与40 mm
圆台末端形成3 mm轴向重合：

```bash
conda run -n python310 python scripts/visualize_mujoco.py
```

- 按 `1`：显示C1严格RCM点；
- 按 `4`：显示C4圆台、椭球和14个检测点；
- 绿色检测点满足圆台约束，红色检测点越界。

无图形界面检查：

```bash
conda run -n python310 python scripts/visualize_mujoco.py --validate-only
```

## 逐个查看12个自由度

```bash
conda run -n python310 python scripts/animate_dofs.py
```

程序每4秒切换一个独立自由度：

- 空格：暂停/继续；
- `N`：下一个自由度；
- `P`：上一个自由度；
- `sg1_sg3`和`sg2_sg4`分别显示两个关节同步运动。

只检查动作和耦合关系：

```bash
conda run -n python310 python scripts/animate_dofs.py --validate-only
```

## 全12自由度约束逆运动学

基线求解器同时处理末端位置、姿态、12维关节限位，以及14个检测点对
“圆台∪椭球”的硬约束。验证一个1 mm横向目标：

```bash
conda run -n python310 python scripts/validate_constrained_ik.py
```

可视化椭球中心附近的3×2 mm闭合轨迹：

```bash
conda run -n python310 python scripts/visualize_constrained_ik.py
```

程序先计算全部轨迹点，全部满足约束后才打开MuJoCo窗口。黄色小球为当前目标，
紫色小点为目标轨迹，绿色/红色球为合法/越界检测点，空格可暂停。

## 自由度激活与向后消除

每次真正锁定一个自由度到参考值并重新求解，而不是根据运动量事后判断：

```bash
conda run -n python310 python scripts/validate_dof_selection.py
```

程序从全部12个自由度开始，逐轮选择一个可删除自由度，直到继续删除会导致
位置、姿态或通道约束不合格。验证目标为横向移动5 mm，避免目标位移与1 mm
位置误差阈值相同而产生“不运动也合格”的退化结果。

在MuJoCo中显示删减后的运动：

```bash
conda run -n python310 python scripts/visualize_dof_selection.py
```

程序只插值激活自由度，所有未激活自由度每帧都会被显式恢复到参考位置。黄色
小球为5 mm横向目标，空格暂停或继续。

## 路径自由度实验与热图

沿椭球横向的 `-5～+5 mm` 路径逐点选择自由度，并保存CSV：

```bash
conda run -n python310 python scripts/run_path_dof_experiment.py
MPLCONFIGDIR=/tmp/matplotlib-cache conda run -n python310 \
  python scripts/plot_activation_heatmap.py
```

输出：

- `data/raw/dof_selection_path.csv`
- `figures/activation_heatmap.png`

## 局部方向覆盖率

读取路径中心点，在目标方向附近采样 `±5°`俯仰/偏航网格，比较全12自由度
与该点自适应子集：

```bash
conda run -n python310 python scripts/run_orientation_coverage.py
```

输出为 `data/raw/orientation_coverage.csv`，覆盖率定义为满足位置、姿态和通道
约束的方向数除以总采样方向数。

绘图：

```bash
MPLCONFIGDIR=/tmp/matplotlib-cache conda run -n python310 \
  python scripts/plot_orientation_coverage.py
```

## 保持灵巧度的最小自由度

在5 mm代表性目标上，对向后消除产生的每一级子集测试中心及 `±5°`俯仰/
偏航共5个方向，并计算达到全12自由度95%覆盖率的最小自由度数：

```bash
conda run -n python310 python scripts/select_dexterous_subset.py
MPLCONFIGDIR=/tmp/matplotlib-cache conda run -n python310 \
  python scripts/plot_dexterity_efficiency.py
```

## 路径方向灵巧度

在5个路径点分别测试 `±5°` 俯仰/偏航的 `3×3` 方向网格，对比全12自由度、
逐点最小子集和固定的高灵巧度子集：

```bash
conda run -n python310 python scripts/run_path_dexterity.py
MPLCONFIGDIR=/tmp/matplotlib-cache conda run -n python310 \
  python scripts/plot_path_dexterity.py
```

输出：

- `data/raw/path_dexterity.csv`
- `figures/path_dexterity.png`

测试更大的姿态扰动范围：

```bash
for angle in 5 10 15; do
  conda run -n python310 python scripts/run_path_dexterity.py \
    --angle-deg "$angle" \
    --output "data/raw/path_dexterity_${angle}deg.csv"
done
MPLCONFIGDIR=/tmp/matplotlib-cache conda run -n python310 \
  python scripts/plot_angle_robustness.py
```

## MuJoCo回放固定6自由度实验

回放固定6自由度沿5个路径点运动，并在每个路径点依次展示 `±5°` 俯仰/偏航
的 `3×3` 姿态网格：

```bash
conda run -n python310 python scripts/visualize_path_dexterity.py
```

- 黄色球：当前末端目标；
- 紫色小球：5个路径目标；
- 红、绿、蓝小球：目标姿态的三个坐标轴；
- 绿色/红色检测点：器械检测点满足约束/越界；
- 空格：暂停或继续。

只预计算并验证全部45个位姿，不打开窗口：

```bash
conda run -n python310 python scripts/visualize_path_dexterity.py \
  --validate-only
```

## 当前已完成

- 建立严格RCM、C4圆台和蝶窦等效椭球参数化场景；
- 将14个运动关节坐标约化为12个独立自由度；
- 实现末端位置、姿态、关节限位和通道硬约束IK；
- 实现真正锁定自由度的向后消除算法；
- 完成5点路径自由度选择和激活热图；
- 完成局部方向覆盖率及自由度数量—灵巧度分析；
- 得到固定6自由度子集：`uR6`、`line`、`sg1_sg3`、
  `sg2_sg4`、`sg5`、`sg6`；
- 固定6自由度在5个路径点、`±5°` 的 `3×3` 姿态网格中达到
  `45/45`，全12自由度同为 `45/45`，逐点最小子集为 `10/45`；
- 姿态范围扩大到 `±10°` 时，三者总体覆盖率分别为
  `86.7%`、`75.6%`、`15.6%`；
- 姿态范围扩大到 `±15°` 时，三者总体覆盖率分别为
  `82.2%`、`57.8%`、`15.6%`；
- 所有13项单元测试通过。

这里的固定6自由度结论仅适用于当前参数化几何、路径和误差阈值。当前SLSQP
仍可能发生局部收敛失败；实验通过子集可行解热启动及可行解回退，避免将数值
失败误判为更大自由度集合不可达。

## 后续计划

1. 连续路径：增加路径插值，检查关节突跳、速度、加速度和全程约束；
2. 求解稳定性：采用多初值、重复实验和成功率统计，区分不可达与优化失败；
3. 自适应策略：默认使用固定6自由度，覆盖不足时逐步解锁，并加入切换代价；
4. 工作空间扩展：增加路径点、姿态采样和椭球内多条路径；
5. 灵巧度指标：加入雅可比条件数、最小奇异值、可操作度和限位裕量；
6. 几何安全：加入连续杆体碰撞、自碰撞及器械直径敏感性分析；
7. 真实数据：使用影像测量的鼻腔通道和工作区参数进行患者间验证。

## 随机工作空间验证

在扣除器械半径与安全距离后的有效椭球中随机采样200个位置，其中内部和边界
各100个；每个位置同时随机采样 `±5°` 俯仰及偏航角。固定随机种子保证结果
可复现：

```bash
conda run -n python310 python scripts/run_random_workspace_experiment.py
MPLCONFIGDIR=/tmp/matplotlib-cache conda run -n python310 \
  python scripts/plot_random_workspace.py
```

输出：

- `data/raw/random_workspace_200.csv`
- `figures/random_workspace_200.png`

固定种子 `20260704` 的初步结果：

| 策略 | 内部100点 | 边界100点 | 总计 |
|---|---:|---:|---:|
| 全12自由度 | 35/100 | 19/100 | 54/200 |
| 固定6自由度 | 20/100 | 13/100 | 33/200 |

这说明几何定义的有效椭球并不等同于机器人的可达工作空间。此前固定6自由度的
`45/45` 结论只适用于椭球中部的5点横向路径及 `±5°` 局部姿态，不能外推到
整个椭球。随机实验同时包含位置与姿态变化，失败可能来自真实运动学/通道限制，
也可能来自单初值SLSQP局部收敛；后续需要用多初值求解进一步区分。

### 2000点可达随机轨迹

在12维关节空间执行随机游走，只接受整条器械满足10/15 mm圆台＋11 mm球体
约束的构型，再以其正运动学位姿作为已知可达轨迹目标。该定义用于评价控制器，
不等同于在整个几何体内均匀采样；后者经100点SLSQP上限测试仅有10%可达。

```bash
conda run -n python310 python scripts/run_random_trajectory_legacy.py \
  --samples 2000 --max-steps 400
MPLCONFIGDIR=/tmp/matplotlib-cache conda run -n python310 \
  python scripts/plot_random_trajectory_2000.py
```

固定种子 `20260704` 结果：

- 成功率：`1861/2000 = 93.05%`；
- 成功标准：位置误差≤1 mm、姿态误差≤2°、约束余量≥-0.05 mm；
- 成功点最大位置误差：0.99999 mm；
- 成功点最大姿态误差：1.99998°；
- 全部点最小约束余量：0.00182 mm，无穿透；
- 输出：`data/raw/random_trajectory_2000.csv`；
- 图：`figures/random_trajectory_2000.png`。

从该轨迹中综合末端6维雅可比最小奇异值、跟踪误差、通道余量和空间覆盖，
筛选并在MuJoCo中回放20个代表性困难/近奇异构型：

```bash
conda run -n python310 python \
  scripts/visualize_random_trajectory_singular_points.py
```

紫色小球表示全部入选目标，黄色球表示当前目标；空格暂停/继续，`N/P`或左右
方向键切换。筛选结果保存到
`data/raw/random_trajectory_singular_20.csv`。只执行筛选和模型验证：

```bash
conda run -n python310 python \
  scripts/visualize_random_trajectory_singular_points.py --validate-only
```

## 鼠标拖动mocap实时控制

模型中已有的 `move` mocap坐标架作为未来主手目标，后台运行带圆台和工作区
硬约束的IK：

```bash
conda run -n python310 python scripts/interactive_mocap_constrained_ik.py
```

默认工作区为半径30 mm的球体。使用此前实验的13×11×11 mm椭球：

```bash
conda run -n python310 python scripts/interactive_mocap_constrained_ik.py \
  --workspace-shape ellipsoid
```

交互方式：

- 双击mocap坐标架将其选中；
- `Ctrl + 鼠标右键拖动`：移动目标位置；
- `Ctrl + 鼠标左键拖动`：旋转目标姿态；
- `X/Y/Z`：分别绕mocap自身局部x/y/z轴正向旋转2°；
- `A/S/D`：分别绕mocap自身局部x/y/z轴反向旋转2°；
- `K`：在UR参与（全12自由度）与UR锁定（仅器械6自由度）之间切换；
- `R`：将mocap重置到当前末端；
- 空格：暂停或继续IK。

求解在后台线程进行，鼠标移动不会等待IK。不可达或违反约束的目标不会更新
机械臂，机械臂保持最后一个可行姿态。只跟踪位置并保持初始末端姿态可增加
`--position-only`。

Viewer默认以鼠标点选位置作为旋转操纵支点。程序将perturb局部支点直接设为
mocap body原点，因此目标绕中心小球旋转，同时避免拖拽期间回写位置造成跳动。

由于允许工作区只有毫米量级，默认将mocap平移按 `0.15` 倍、姿态按 `1:1`
映射到机器人目标，并分别对目标位姿和关节解进行低通平滑。mocap坐标架在运行时缩小
为约12 mm轴长，黄色球表示缩放和平滑后的实际IK目标。一比一主从映射可使用：

```bash
conda run -n python310 python scripts/interactive_mocap_constrained_ik.py \
  --position-scale 1 --rotation-scale 1
```

交互程序默认使用旧版 `surgical_robot_rcm.py` 的控制结构：mocap位置和姿态
均1:1直接作为目标，每帧执行2次内部迭代，`K_pos=4`、`K_rot=2`、
`dt=0.005`，UR权重20、器械权重0.5，壁面修正为第一任务，末端位姿和入口
杠杆运动为第二任务。唯一的约束变化是将固定圆柱距离替换为14点对“变半径
圆台＋球体”联合区域的余量。

新版微分IK和SLSQP仍可用于对照：

```bash
conda run -n python310 python scripts/interactive_mocap_constrained_ik.py \
  --controller differential
conda run -n python310 python scripts/interactive_mocap_constrained_ik.py \
  --controller slsqp
```

实时微分IK沿用旧版 `surgical_robot_rcm.py` 的控制结构：Viewer当前显示的
关节状态是唯一状态，每帧从该状态求一个小步并立即显示。位置误差每帧最多使用
2 mm，姿态误差每帧最多使用3°，但最终目标姿态仍保持1:1映射。加权阻尼伪逆
将UR关节权重设为20、直线/摆动关节设为1、蛇骨关节设为0.5，使器械段优先
响应，避免两套关节状态和大角度局部线性化造成的漂移。

UR参与模式还包含自适应UR辅助：正常跟踪时UR权重为20，优先使用器械段；
若综合位置/姿态误差连续15帧没有下降，UR权重暂时降至1.5并保持100帧，使
机械臂整体重定位入口和杆体。控制台显示 `UR_ASSIST` 时表示该模式正在工作。
UR锁定模式只使用 `line`、`xz`、`sg1_sg3`、`sg2_sg4`、`sg5`、`sg6`。

交互控制的IK控制点位于蛇骨机械臂本体末端基准，即 `sg6_Link` 局部原点
`[0,0,0]`；mocap初始位姿、目标坐标轴和实际末端坐标轴均使用该基准，不再
使用前方的 `fix_Link` 几何中心或后来添加的尖端 `ee_site`。约束检测仍单独
计算杆体和蛇骨段；按当前交互实验设置，前方 `[10,0,0] mm` 的真实尖端不参与
约束。

连续性处理包括：

- 圆台入口端面开放，出口孔口开放并与球形工作区连通；
- Legacy控制器对候选步采用零穿透硬验收和多级回溯；
- 对最危险约束计算数值梯度，将关节步投影到局部可行半空间；
- 回溯比例扩展为 `1.0/0.8/0.6/0.4/0.25/0.125/0.0625`，仅作兜底；
- UR权重以8%的比例在20和1.5之间平滑过渡；
- mocap映射后的目标每帧最多平移0.5 mm、旋转2°，最终仍到达1:1目标。

微分IK默认使用接触约束：安全距离为0，但仍扣除2 mm器械半径，因此允许器械
表面接触圆台或球体边界，不允许穿透。三种模式为：

```bash
# 默认：可接触，不可穿透
conda run -n python310 python scripts/interactive_mocap_constrained_ik.py
# 关闭通道约束，仅显示越界
conda run -n python310 python scripts/interactive_mocap_constrained_ik.py \
  --constraint-mode off
# 保留0.1 mm安全距离，并在1 mm处提前回拉
conda run -n python310 python scripts/interactive_mocap_constrained_ik.py \
  --constraint-mode safe
```

只测试mocap本身，不加载机器人、IK和通道约束：

```bash
conda run -n python310 python scripts/test_mocap_interaction.py
```

黄色球是旋转原点，红/绿/蓝圆环分别控制绕局部x/y/z轴旋转，直轴用于显示
当前坐标方向。该窗口使用自定义GLFW操作器：

- 点击红/绿/蓝圆环选中局部轴，圆环会高亮；沿圆环切向拖动执行严格单轴旋转；
- `Shift + 左键` 平移mocap；
- 右键旋转相机，中键平移相机，滚轮缩放；
- `X/Y/Z` 绕对应局部轴正转5°，`A/S/D` 反转，`R` 复位。

微分IK包含最高优先级安全恢复：当全部检测点的最小约束余量小于1 mm时，数值
计算约束余量对当前激活自由度的梯度，先产生朝安全区恢复的关节步，再只在该
安全任务的零空间内最大限度完成末端位置和姿态跟踪。控制台出现 `LEVER` 表示
安全恢复正在生效。已经轻微越界时只接受使余量持续变好的恢复步；正常状态下
每个候选关节步仍必须通过全部检测点硬约束。

当前交互约束共检查45点：

- 从动态入口点到 `sg1_Link` 的直杆上均匀取30点；
- `sg1_Link` 至 `sg6_Link` 六个蛇骨节点；
- 在相邻结构点之间的1/3和2/3位置增加插值点；
- 真实尖端检测点按当前实验要求移除。

每个检测点都必须位于“开口圆台或球体/椭球”的联合区域。圆台径向限制使用
该点轴向位置对应的局部变半径，并扣除2 mm器械半径。球面与圆台出口孔口重叠
的部分不构成边界，其余球面构成硬边界。`xz_Link`
本体不直接要求位于圆台内，因为它位于入口外侧；它在杠杆补偿中作为入口侧
运动控制点。

提前避壁使用联合区域余量，不使用圆台入口端面或出口孔口的轴向余量。界面中
半透明RGB点列表示目标末端姿态，
实心RGB点列表示实际 `ee_site` 姿态。按 `R` 时mocap坐标轴直接与当前
`ee_site` 坐标轴对齐，之后姿态按 `1:1` 相对映射。

## 论文式可编程RCM独立版本

当前交互版本已完整保留。参考 Huang 等人的可编程RCM建模，新增独立入口：

```bash
conda run --no-capture-output -n python310 \
  python scripts/interactive_paper_rcm_qp.py
```

该版本以 `cyl_bottom`、`cyl_top` 为直杆端点，使用
`p_rcm=P6+mu(P7-P6)` 和增广变量 `[delta_q, delta_mu]`。固定RCM点作为
QP硬等式，完整6D末端主从跟踪作为高权重目标，同时处理关节速度、关节位置、
`mu`范围以及15°直杆圆锥约束。初始 `mu=0.71`；轴向插入时允许`line`运动，
并由`mu`变化保持切口点固定。

项目修改前的完整快照位于：

```text
snapshots/urdf1_pre_paper_rcm_20260705.tar.gz
```

## 经鼻圆台速度屏障QP版本

不使用固定RCM，以实体圆台和20 mm球形工作区作为主要约束：

```bash
conda run --no-capture-output -n python310 \
  python scripts/interactive_nasal_cone_qp.py
```

该版本将6D末端跟踪、直杆中心轴趋近、关节能量和漂移统一为QP目标；仅将余量
小于2 mm的检测点加入活动约束集，并使用线性化速度屏障逐渐限制朝壁面的速度。
允许0.1 mm数值接触缓冲，不使用越界后的LEVER回拉。
进入2 mm活动区后，QP增加低权重余量改善目标，仅由UR1～UR6和`line`直接
承担，蛇骨继续补偿末端位姿，从而形成连续的隐式杠杆运动。

运行时按 `O` 可在“经鼻圆台/球体速度屏障QP”和“论文式可编程RCM QP”
之间切换。切换继承当前关节状态和mocap目标；进入RCM时根据当前直杆重新计算
`mu`，不会重置或跳变机器人。
