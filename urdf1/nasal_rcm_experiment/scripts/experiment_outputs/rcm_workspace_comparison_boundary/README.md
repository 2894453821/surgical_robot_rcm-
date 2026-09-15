# RCM 工作空间边界富集对比实验

本版本在原实验的合法状态随机游走基础上，仅改变“保存哪些合法状态”，不改变
RCM、关节限位或“圆台 + 20 mm 球体”联合区域。刚性组和全关节组使用完全相同
的选择规则。

设末端到联合区域外边界的有符号内侧余量为 \(d\)，保存概率为

\[
p_{\mathrm{save}}(d)
=p_{\min}+(1-p_{\min})
\exp\left(-\frac{\max(d,0)}{\ell_b}\right).
\]

默认参数为边界衰减长度 \(\ell_b=3\) mm、内部最低保存概率
\(p_{\min}=0.15\)。靠近边界的状态几乎全部保存，深处状态仍以至少 15% 的概率
保存，避免丢失内部连通结构。

每个样本同时保存选择概率 \(p_{\mathrm{save}}\) 和逆概率权重
\(w=1/p_{\mathrm{save}}\)。灵巧度热图采用该权重修正边界富集造成的采样偏差。
工作空间叠加图按统一 1 mm 体素去重后绘制，因此颜色表示覆盖体素，而不是重复
采样密度。

正式运行：

```bash
cd /home/lmy/urdf1/nasal_rcm_experiment

conda run --no-capture-output -n python310 \
  python scripts/run_rcm_workspace_comparison.py \
  --rigid-samples 10000 \
  --full-samples 10000 \
  --sphere-radius-mm 20 \
  --burn-in 2000 \
  --thinning 5 \
  --sampling-mode boundary \
  --boundary-scale-mm 3 \
  --boundary-save-floor 0.15 \
  --seed 20260705

MPLCONFIGDIR=/tmp/matplotlib-rcm \
conda run --no-capture-output -n python310 \
  python scripts/plot_rcm_workspace_comparison.py
```

均匀采样对照只需增加 `--sampling-mode uniform`，并用 `--output` 指向另一
文件，避免覆盖边界富集结果。

汇总 CSV 新增：

- `median_tip_boundary_margin_mm`：末端到允许区域边界的中位余量；
- `boundary_fraction_1mm`：距边界不超过 1 mm 的样本比例；
- `mean_selection_probability`：平均保存概率；
- `importance_effective_sample_size`：逆概率加权后的有效样本数。

边界富集图用于更清晰地展示可达空间外轮廓。工作空间体积结论仍应采用统一体素
计数，并同时报告均匀采样对照，不能用点云视觉密度代替定量覆盖率。

## 本次正式结果

种子 `20260705`、每组 10,000 个新样本时，1 mm 体素统计为：

| 指标 | 数值 |
|---|---:|
| 刚性基准共有体素 | 2,997 |
| 全关节新增体素 | 2,854 |
| 全关节联合体素 | 5,851 |
| 新增区域占全关节总区域 | 48.8% |
| 相对刚性基准的覆盖增幅 | 95.2% |

刚性体素集合已验证为全关节联合集合的子集。与原均匀采样结果相比，边界富集
提高了有限样本对外轮廓体素的发现率；这不代表约束区域被放宽。
