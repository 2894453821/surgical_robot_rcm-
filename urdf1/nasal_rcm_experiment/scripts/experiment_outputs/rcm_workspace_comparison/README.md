# RCM 约束工作空间与灵巧度对比实验

## 1. 实验目的

本实验比较经鼻手术机器人在严格 RCM 约束下的两种关节配置：

1. 刚性末端基准配置；
2. 当前机器人全关节配置。

实验用于评估柔性关节和直线插入单元对末端工作空间覆盖范围及灵巧度的提升。
所有状态同时受机器人关节限位以及“圆台 + 球体”联合区域约束。

## 2. 对比配置

机器人模型包含 12 个独立自由度：

```text
uR1, uR2, uR3, uR4, uR5, uR6,
line, xz, sg1_sg3, sg2_sg4, sg5, sg6
```

### 刚性末端基准配置

锁定以下自由度：

```text
line
sg1_sg3
sg2_sg4
```

其余自由度正常运动。该配置近似表示带末端滚转、偏航和俯仰能力的传统刚性
手术机械臂。

### 全关节配置

开放全部 12 个独立自由度。

由于刚性配置是全关节配置的一个特例，理论上必须满足：

```math
W_{\mathrm{rigid}} \subseteq W_{\mathrm{all}}
```

程序将刚性组的全部合法状态直接并入全关节集合，再加入释放三个关节后的扩展
样本，从数据结构上保证该包含关系。

## 3. 约束定义

### RCM 约束

器械直杆由 `cyl_bottom` 和 `cyl_top` 两个站点定义。RCM 点满足：

```math
p_{\mathrm{rcm}} = p_6 + \mu(p_7-p_6), \qquad 0 \leq \mu \leq 1
```

采样沿该等式约束的零空间进行，并在每一步执行数值投影修正。

### 圆台与球体联合区域

允许区域是圆台和半径 20 mm 球体的并集：

```math
\mathcal{C}_{\mathrm{allowed}}
= \mathcal{C}_{\mathrm{cone}} \cup \mathcal{C}_{\mathrm{sphere}}
```

圆台与球体的交叉部分位于联合区域内部，因此不作为碰撞或运动限制边界。绘图
时仅显示联合区域的外表面：

- 半透明蓝色：圆台外表面；
- 半透明绿色：球体外表面；
- 两者交叉处不绘制内部封闭面。

## 4. 采样方法

每种配置最终保存 10,000 个状态。为降低单条随机游走的自相关，程序在完成
2,000 步预热后，每隔 5 个合法状态保存一个样本。

每个候选状态必须同时满足：

1. 独立关节限位；
2. `0 <= mu <= 1`；
3. RCM 等式误差不超过数值容差；
4. 机器人检测点位于圆台和球体联合区域内。

全关节最终集合包含：

- 10,000 个刚性组共有状态；
- 10,000 个全关节扩展状态。

因此全关节集合共保存 20,000 个状态及其重新计算后的全关节灵巧度指标。

## 5. 灵巧度指标

灵巧度不是由原始末端雅可比直接计算，而是由保持 RCM 后的约束零空间雅可比
计算。

设 RCM 约束雅可比的零空间基为 `N`，则有效末端雅可比为：

```math
J_{\mathrm{effective}} = J_{\mathrm{tip}}N
```

位置分量采用 20 mm 特征长度归一化，主要指标为：

- `sigma_min`：有效雅可比的最小奇异值；
- `condition_index`：`sigma_min / sigma_max`；
- `manipulability`：有效奇异值乘积。

热力图使用每个二维网格内 `sigma_min` 的平滑统计值：

- 黄色或白色：灵巧度较高，距离奇异状态较远；
- 紫色或黑色：灵巧度较低，更接近奇异状态；
- 无彩色区域：限制空间允许，但本次采样未得到可达状态。

## 6. 工作空间比较方法

叠加图采用统一的 1 mm 三维体素：

- 红色 `Shared workspace`：刚性配置与全关节配置共有区域；
- 蓝色 `Additional all-joint workspace`：全关节配置新增区域。

当前结果：

| 指标 | 数值 |
|---|---:|
| 共有体素 | 2,896 |
| 全关节新增体素 | 2,088 |
| 全关节联合体素 | 4,984 |
| 新增区域占全关节总区域 | 41.9% |
| 相对刚性基准的覆盖增幅 | 72.1% |

红色点可能多于蓝色点，因为红色表示完整基准工作空间，而蓝色只表示新增部分。
全关节总工作空间应理解为红色和蓝色的并集。

## 7. 数值结果

| 配置 | 样本数 | x 跨度 (mm) | y 跨度 (mm) | z 跨度 (mm) | 中位 `sigma_min` |
|---|---:|---:|---:|---:|---:|
| 刚性末端基准 | 10,000 | 26.865 | 16.593 | 35.601 | 0.366 |
| 全关节扩展样本 | 10,000 | 19.617 | 25.345 | 40.351 | 0.484 |
| 全关节完整集合 | 20,000 | 26.910 | 25.345 | 40.351 | 0.484 |

最大 RCM 数值误差约为 0.019 mm。区域最小余量约为 -0.1 mm，对应程序允许
的接触数值缓冲，并非明显穿透。

## 8. 复现实验

在项目根目录运行：

```bash
cd /home/lmy/urdf1/nasal_rcm_experiment

conda run --no-capture-output -n python310 \
  python scripts/run_rcm_workspace_comparison.py

MPLCONFIGDIR=/tmp/matplotlib-rcm \
conda run --no-capture-output -n python310 \
  python scripts/plot_rcm_workspace_comparison.py
```

可选参数：

```bash
python scripts/run_rcm_workspace_comparison.py \
  --rigid-samples 10000 \
  --full-samples 10000 \
  --sphere-radius-mm 20 \
  --burn-in 2000 \
  --thinning 5 \
  --seed 20260705
```

## 9. 文件说明

### 实验程序

```text
scripts/run_rcm_workspace_comparison.py
scripts/plot_rcm_workspace_comparison.py
```

### 数据

```text
rcm_workspace_comparison.npz
rcm_workspace_comparison.summary.csv
```

`NPZ` 文件保存两组关节状态、RCM 插值参数、末端局部坐标、区域余量、RCM
误差和全部灵巧度指标。

### 图件

```text
workspace_rigid_rcm.png/.pdf
workspace_all_joints_rcm.png/.pdf
workspace_overlay_rcm.png/.pdf
dexterity_heatmap_rcm.png/.pdf
```

PNG 文件用于预览，PDF 文件适合论文排版和矢量输出。

## 10. 绘图说明

绘图采用 SCI 论文风格、内向刻度、数学公式字体和 600 DPI 输出。当前系统未
安装 Microsoft Times New Roman，程序会优先查找 Times New Roman，并在缺失
时使用度量兼容的 Liberation Serif。

三维透明点云适合观察空间分布，但不能仅根据颜色深浅比较工作空间体积；定量
结论应以统一体素统计和汇总 CSV 为准。
