# 共有状态约束灵巧度配对比较与 RCM 精度实验

## 1. 实验目的

本实验回答两个问题：

1. 在末端位置、机器人关节状态和 RCM 点完全相同的条件下，开放柔性关节及
   直线插入单元是否提高约束后的瞬时灵巧度；
2. 随机采样和数值投影过程中，器械轴线保持 RCM 点的精度是多少。

输入数据来自：

```text
../rcm_workspace_comparison_boundary/rcm_workspace_comparison_boundary.npz
```

刚性配置和全关节扩展配置各包含 10,000 个合法状态。所有状态同时满足独立
关节限位、RCM 约束以及“圆台 + 半径 20 mm 球体”联合区域约束。

## 2. 共有状态配对原则

灵巧度比较使用刚性组的全部 10,000 个合法状态。对每个状态
\((q_i,\mu_i)\)，保持以下量不变：

- 12 维关节状态 \(q_i\)；
- RCM 插值参数 \(\mu_i\)；
- 末端位置和姿态；
- RCM 点；
- 圆台和球体几何参数。

在同一个物理状态上分别采用两种活动自由度集合重新计算约束灵巧度：

```text
刚性配置：锁定 line、sg1_sg3、sg2_sg4
全关节配置：开放全部 12 个独立自由度
```

因此这不是两组独立点云的非配对比较，而是严格的一一对应比较：

\[
\left(
\sigma_{\min,i}^{\mathrm{rigid}},
\sigma_{\min,i}^{\mathrm{all}}
\right),\qquad i=1,\ldots,10000.
\]

## 3. 约束灵巧度计算

RCM 点满足：

\[
p_{\mathrm{rcm}}
=p_6(q)+\mu\left[p_7(q)-p_6(q)\right].
\]

其微分约束为：

\[
J_{\mathrm{RCM}}
\begin{bmatrix}\dot q\\\dot\mu\end{bmatrix}=0.
\]

设 \(N_{\mathrm{RCM}}\) 为该增广约束雅可比的零空间基，去除对应
\(\dot\mu\) 的行后得到关节零空间映射 \(N_q\)。有效末端雅可比为：

\[
J_{\mathrm{eff}}=J_{\mathrm{tip}}N_q.
\]

其中位置雅可比采用 20 mm 特征长度归一化：

\[
\widetilde J_{\mathrm{eff}}
=
\begin{bmatrix}
J_v/0.020\\
J_\omega
\end{bmatrix}N_q.
\]

本文使用：

\[
\sigma_{\min}
=\sigma_{\min}\left(\widetilde J_{\mathrm{eff}}\right)
\]

作为主要约束灵巧度指标。数值越大，表示保持 RCM 后末端在最不利方向上仍具有
更强的瞬时运动能力。

配对增益定义为：

\[
\Delta\sigma_{\min,i}
=\sigma_{\min,i}^{\mathrm{all}}
-\sigma_{\min,i}^{\mathrm{rigid}}.
\]

同时报告配对比值：

\[
r_i=
\frac{\sigma_{\min,i}^{\mathrm{all}}}
{\sigma_{\min,i}^{\mathrm{rigid}}}.
\]

由于原工作空间数据采用边界富集保存，汇总文件同时给出了逆选择概率加权的
均值和中位数。配对差值、配对比例和 Wilcoxon 检验使用原始 10,000 对状态，
以保持一一配对结构。

## 4. 灵巧度结果

| 指标 | 刚性配置 | 全关节配置 |
|---|---:|---:|
| 样本数 | 10,000 | 10,000 |
| \(\sigma_{\min}\) 均值 | 0.2774 | 0.4366 |
| \(\sigma_{\min}\) 中位数 | 0.2480 | 0.3922 |
| 加权均值 | 0.3062 | 0.4711 |
| 加权中位数 | 0.2708 | 0.4154 |

配对结果：

| 指标 | 数值 |
|---|---:|
| 配对增益中位数 | 0.1459 |
| 增益中位数 95% bootstrap CI | [0.1436, 0.1482] |
| 配对比值中位数 | 1.5740 |
| 全关节优于刚性的状态比例 | 100% |
| 比例的 95% Wilson CI | [99.9616%, 100%] |
| 单侧配对 Wilcoxon \(p\) 值 | 数值下溢至 0 |

“\(p=0\)”是双精度浮点数下的数值下溢，论文中应写为：

\[
p<10^{-300},
\]

不应写成概率严格等于零。

图 `paired_constrained_dexterity` 中：

- 左图为 10,000 对状态的六边形密度图，虚线为
  \(\sigma_{\min}^{\mathrm{all}}=\sigma_{\min}^{\mathrm{rigid}}\)；
- 点密度全部位于等值线上方或与其接触，表示增加自由度没有降低最小奇异值；
- 右图为配对增益的小提琴图和箱线图，完整分布位于零线以上。

## 5. RCM 精度定义

对每个采样状态计算器械轴线上插值点与固定 RCM 点的欧氏距离：

\[
e_{\mathrm{RCM},i}
=
\left\|
p_6(q_i)+\mu_i[p_7(q_i)-p_6(q_i)]
-p_{\mathrm{rcm}}
\right\|_2.
\]

平均误差为：

\[
\overline e_{\mathrm{RCM}}
=\frac{1}{N}\sum_{i=1}^{N}e_{\mathrm{RCM},i}.
\]

均方根误差为：

\[
\operatorname{RMSE}_{\mathrm{RCM}}
=
\sqrt{
\frac{1}{N}\sum_{i=1}^{N}e_{\mathrm{RCM},i}^2
}.
\]

95%置信区间使用固定随机种子 `20260706` 进行 5,000 次非参数
bootstrap。由于误差跨越多个数量级，分布图和经验累积分布使用对数尺度。

## 6. RCM 精度结果

| 指标 | 刚性配置 | 全关节扩展配置 |
|---|---:|---:|
| 样本数 | 10,000 | 10,000 |
| 平均误差 (µm) | 0.03950 | 0.04366 |
| 平均误差 95% CI (µm) | [0.03847, 0.04055] | [0.03893, 0.04971] |
| RMSE (µm) | 0.06672 | 0.27860 |
| RMSE 95% CI (µm) | [0.06549, 0.06797] | [0.13769, 0.39483] |
| 中位误差 (µm) | 0.01001 | 0.01166 |
| P95 (µm) | 0.16103 | 0.15744 |
| P99 (µm) | 0.19182 | 0.19054 |
| 最大误差 (µm) | 0.19999 | 15.39976 |
| 不超过 1 µm | 100% | 99.94% |
| 不超过 10 µm | 100% | 99.97% |

全关节组的中位数、P95和P99与刚性组处于相同数量级，但存在极少数投影残差
较大的状态，使RMSE明显高于刚性组。最大值15.40 µm仍低于采样程序设置的
20 µm RCM合法性阈值。论文中应同时报告RMSE、P99和最大值，不能只报告平均
误差。

## 7. 图件与数据

```text
paired_constrained_dexterity.png/.pdf
rcm_accuracy.png/.pdf
paired_dexterity_samples.csv
paired_dexterity_summary.csv
rcm_accuracy_samples.csv
rcm_accuracy_summary.csv
```

PDF为矢量输出，适合SCI论文排版；PNG为600 DPI预览。原始CSV保留每一个
状态，便于审稿阶段复算统计量。

## 8. 复现实验

```bash
cd /home/lmy/urdf1/nasal_rcm_experiment

MPLCONFIGDIR=/tmp/matplotlib-rcm \
conda run --no-capture-output -n python310 \
  python scripts/analyze_paired_dexterity_rcm_accuracy.py \
  --bootstrap 5000 \
  --seed 20260706
```

## 9. 结果解释边界

该配对实验说明：在已经由刚性配置到达的相同状态上，开放额外自由度扩大了
RCM约束零空间，并显著提高有效雅可比的最小奇异值。它证明的是局部瞬时运动
能力提升，不等价于动态轨迹跟踪性能提升。后者仍需通过标准轨迹的末端RMSE、
RCM误差、关节速度和求解时间实验验证。
