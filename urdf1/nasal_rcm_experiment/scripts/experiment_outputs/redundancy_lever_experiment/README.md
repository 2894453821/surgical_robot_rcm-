# 严格 RCM 下杠杆效应与冗余协调对比实验

## 1. 实验目的

在完全相同的末端位置目标、初始构型、RCM点、联合区域约束和控制步数下，比较
四种自由度配置：

| 配置 | 活动自由度 |
|---|---|
| UR only | `uR1`–`uR6` |
| UR + line | `uR1`–`uR6`, `line` |
| UR + flexible | `uR1`–`uR6`, `xz`, `sg1_sg3`, `sg2_sg4`, `sg5`, `sg6` |
| All joints | 全部12个独立自由度 |

该实验用于判断直线插入单元和柔性器械段是否真正分担UR机械臂运动，以及不同
模块之间是有效协同还是相互抵消。

## 2. 目标与样本量

使用Fibonacci球面方法生成64个近似均匀分布的三维方向。每个方向的目标位移
均为6 mm：

\[
p_d=p_0+0.006\,R_c d_i,\qquad \|d_i\|=1.
\]

其中 \(R_c\) 为通道坐标系到世界坐标系的旋转矩阵。每个方向执行120个控制
步：

- 前90步使用三次平滑函数逐渐移动目标；
- 后30步保持最终目标，用于观测收敛误差。

总数据量为：

\[
64\times4\times120=30720
\]

个控制步。

## 3. 严格 RCM 控制

直杆由 `cyl_bottom` 和 `cyl_top` 定义：

\[
p_{\mathrm{rcm}}=p_6+\mu(p_7-p_6).
\]

速度级约束为：

\[
\begin{bmatrix}
J_6+\mu(J_7-J_6) & p_7-p_6
\end{bmatrix}
\begin{bmatrix}
\Delta q\\\Delta\mu
\end{bmatrix}=0.
\]

设增广RCM约束矩阵的零空间为 \(N\)，控制步仅在该零空间中求解：

\[
\begin{bmatrix}
\Delta q\\\Delta\mu
\end{bmatrix}
=N(J_pN_q)^\mathsf{T}
\left[
(J_pN_q)(J_pN_q)^\mathsf{T}+\lambda I
\right]^{-1}\Delta p_d.
\]

每一步之后执行非线性RCM投影，并进行关节限位和“圆台 + 20 mm球体”联合
区域验收。RCM误差超过0.2 µm或区域余量低于−0.1 mm的候选步不会被接受。

本实验只跟踪末端位置，不施加末端姿态目标。这样可以直接观察各模块在保持RCM
时对三维平移任务的分担。

## 4. 指标

终点误差：

\[
e_{\mathrm{terminal}}=\|p_d(T)-p(T)\|.
\]

轨迹RMSE：

\[
\operatorname{RMSE}_p=
\sqrt{\frac{1}{T}\sum_{t=1}^T\|p_d(t)-p(t)\|^2}.
\]

RCM误差：

\[
e_{\mathrm{RCM}}=
\|p_6+\mu(p_7-p_6)-p_{\mathrm{rcm}}\|.
\]

模块 \(g\) 在单步中的一阶末端运动贡献定义为：

\[
c_g(t)=\|J_{p,g}(q_t)\Delta q_g(t)\|.
\]

累计模块贡献为：

\[
C_g=\sum_t c_g(t).
\]

注意，\(\sum_g C_g\)可以大于实际末端路径长度，因为不同模块可能产生方向
相反的运动并相互抵消。较大的累计贡献不一定代表更高效率，必须结合跟踪误差、
实际末端路径和归一化关节路径长度共同解释。

归一化关节路径长度为：

\[
L_q=\sum_t
\left\|
\operatorname{diag}(q_{\max}-q_{\min})^{-1}\Delta q_t
\right\|_2.
\]

## 5. 数值结果

| 配置 | 终点平均误差 (mm) | 轨迹RMSE (mm) | 0.1 mm成功率 | RCM RMSE (µm) | 最大RCM误差 (µm) |
|---|---:|---:|---:|---:|---:|
| UR only | 0.0381 | 0.1341 | 93.75% | 0.00511 | 0.01994 |
| UR + line | 0.2064 | 0.2378 | 79.69% | 0.00458 | 0.02000 |
| UR + flexible | <0.000001 | 0.1178 | 100% | 0.00469 | 0.01998 |
| All joints | <0.000001 | 0.1176 | 100% | 0.00500 | 0.02000 |

模块平均累计贡献：

| 配置 | UR (mm) | line (mm) | 柔性段 (mm) | 实际末端路径 (mm) |
|---|---:|---:|---:|---:|
| UR only | 5.917 | 0 | 0 | 5.969 |
| UR + line | 25.474 | 24.926 | 0 | 5.794 |
| UR + flexible | 4.289 | 0 | 2.306 | 6.000 |
| All joints | 15.788 | 15.635 | 1.844 | 6.000 |

## 6. 结果分析

### 柔性段形成有效冗余分担

`UR + flexible`在64个方向上全部达到0.1 mm阈值，轨迹RMSE由
`UR only`的0.1341 mm降低到0.1178 mm。UR模块累计贡献从5.917 mm降到
4.289 mm，同时柔性段承担2.306 mm。这说明柔性段不是单纯增加关节运动，而是
在保持RCM的同时分担了末端位移任务，符合自然杠杆协调的定义。

### line单独参与产生明显抵消

`UR + line`中UR和line累计贡献分别达到25.474 mm和24.926 mm，但实际末端
路径只有5.794 mm，表明两者存在大量对向补偿。该配置的终点平均误差和轨迹
RMSE反而最大，部分控制步因RCM投影验收而被拒绝。

这不意味着直线单元没有价值，而是说明当前无权重阻尼最小二乘解没有限制
UR—line内部抵消。后续可以通过增大line运动代价、加入关节速度正则项或最小化
模块抵消的二次规划改善。

### 全关节配置精度最好但运动代价较大

`All joints`达到100%成功率和最低轨迹RMSE，但UR和line仍存在较大的内部
补偿，归一化关节路径长度高于`UR only`。因此“全部自由度开放”提高了可达性和
跟踪稳定性，但不自动保证能量或运动效率最优。

## 7. 图件与数据

```text
tracking_comparison.png/.pdf
module_coordination.png/.pdf
rcm_accuracy_by_configuration.png/.pdf
redundancy_lever_steps.csv
redundancy_lever_trials.csv
redundancy_lever_summary.csv
```

- `redundancy_lever_steps.csv`：30,720个逐控制步原始数据；
- `redundancy_lever_trials.csv`：256组“配置—目标方向”统计；
- `redundancy_lever_summary.csv`：四种配置的汇总指标；
- PDF为矢量图，PNG为600 DPI论文预览图。

## 8. 复现命令

```bash
cd /home/lmy/urdf1/nasal_rcm_experiment

conda run --no-capture-output -n python310 \
  python scripts/run_redundancy_lever_experiment.py \
  --trials 64 \
  --steps 120 \
  --hold-steps 30 \
  --displacement-mm 6 \
  --sphere-radius-mm 20 \
  --seed 20260706

MPLCONFIGDIR=/tmp/matplotlib-rcm \
conda run --no-capture-output -n python310 \
  python scripts/plot_redundancy_lever_experiment.py
```

## 9. 论文表述边界

该实验是速度级运动学仿真，证明的是严格RCM约束下的冗余运动分配和局部跟踪
性能，不包含电机动力学、摩擦、柔性材料变形和组织接触力。论文中应称为
“kinematic redundancy coordination experiment”，不能直接表述为实际硬件
能耗或接触安全性实验。
