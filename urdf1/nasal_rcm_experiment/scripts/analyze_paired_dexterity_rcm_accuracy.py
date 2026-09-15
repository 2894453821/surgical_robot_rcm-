#!/usr/bin/env python3
"""共有状态约束灵巧度配对比较与RCM数值精度统计。"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy import stats


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_INPUT = (
    ROOT / "scripts" / "experiment_outputs"
    / "rcm_workspace_comparison_boundary"
    / "rcm_workspace_comparison_boundary.npz"
)
DEFAULT_OUTPUT = (
    ROOT / "scripts" / "experiment_outputs"
    / "paired_dexterity_rcm_accuracy"
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="绘制共有状态配对灵巧度和RCM精度统计图"
    )
    parser.add_argument("--input", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--bootstrap", type=int, default=5000)
    parser.add_argument("--seed", type=int, default=20260706)
    return parser.parse_args()


def set_style():
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "Times", "Liberation Serif"],
        "mathtext.fontset": "stix",
        "font.size": 9,
        "axes.labelsize": 10,
        "axes.titlesize": 10,
        "axes.linewidth": 0.8,
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.top": True,
        "ytick.right": True,
        "legend.frameon": False,
        "figure.dpi": 160,
        "savefig.dpi": 600,
    })


def save_figure(figure, output):
    figure.savefig(output.with_suffix(".png"), bbox_inches="tight")
    figure.savefig(output.with_suffix(".pdf"), bbox_inches="tight")
    plt.close(figure)


def bootstrap_ci(values, statistic, repetitions, rng):
    values = np.asarray(values, dtype=float)
    estimates = np.empty(repetitions)
    for index in range(repetitions):
        sample = values[rng.integers(0, len(values), len(values))]
        estimates[index] = statistic(sample)
    return np.quantile(estimates, (0.025, 0.975))


def weighted_mean(values, weights):
    return float(np.average(values, weights=weights))


def weighted_median(values, weights):
    order = np.argsort(values)
    sorted_values = values[order]
    cumulative = np.cumsum(weights[order])
    return float(sorted_values[np.searchsorted(
        cumulative, 0.5 * cumulative[-1]
    )])


def paired_arrays(data):
    count = len(data["rigid_sigma_min"])
    if len(data["all_workspace_sigma_min"]) < count:
        raise ValueError("全关节集合没有包含完整的刚性继承状态")
    rigid_position = data["rigid_position_local_m"]
    inherited_position = data["all_workspace_position_local_m"][:count]
    if not np.allclose(rigid_position, inherited_position, atol=1e-12):
        raise ValueError("前N个全关节状态与刚性状态不是严格配对")
    return {
        "position_m": rigid_position,
        "weight": data["rigid_importance_weight"],
        "rigid_sigma": data["rigid_sigma_min"],
        "all_sigma": data["all_workspace_sigma_min"][:count],
        "rigid_condition": data["rigid_condition_index"],
        "all_condition": data["all_workspace_condition_index"][:count],
        "rigid_manipulability": data["rigid_manipulability"],
        "all_manipulability": data[
            "all_workspace_manipulability"
        ][:count],
    }


def write_paired_samples(path, paired):
    delta = paired["all_sigma"] - paired["rigid_sigma"]
    ratio = np.divide(
        paired["all_sigma"], paired["rigid_sigma"],
        out=np.full_like(delta, np.nan),
        where=paired["rigid_sigma"] > 1e-12,
    )
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "index", "x_local_mm", "y_local_mm", "z_local_mm",
            "importance_weight", "rigid_sigma_min", "all_sigma_min",
            "delta_sigma_min", "ratio_sigma_min",
            "rigid_condition_index", "all_condition_index",
            "rigid_manipulability", "all_manipulability",
        ])
        for index in range(len(delta)):
            writer.writerow([
                index, *(paired["position_m"][index] * 1000.0),
                paired["weight"][index],
                paired["rigid_sigma"][index],
                paired["all_sigma"][index], delta[index], ratio[index],
                paired["rigid_condition"][index],
                paired["all_condition"][index],
                paired["rigid_manipulability"][index],
                paired["all_manipulability"][index],
            ])


def paired_summary(paired, repetitions, rng):
    rigid = paired["rigid_sigma"]
    full = paired["all_sigma"]
    delta = full - rigid
    ratio = np.divide(
        full, rigid, out=np.full_like(full, np.nan), where=rigid > 1e-12
    )
    finite_ratio = ratio[np.isfinite(ratio)]
    wilcoxon = stats.wilcoxon(
        full, rigid, alternative="greater", zero_method="zsplit"
    )
    delta_ci = bootstrap_ci(
        delta, np.median, repetitions, rng
    )
    improvement = float(np.mean(delta > 0.0))
    improvement_ci = stats.binomtest(
        int(np.sum(delta > 0.0)), len(delta)
    ).proportion_ci(confidence_level=0.95, method="wilson")
    return {
        "paired_samples": len(delta),
        "rigid_sigma_mean": float(np.mean(rigid)),
        "all_sigma_mean": float(np.mean(full)),
        "rigid_sigma_median": float(np.median(rigid)),
        "all_sigma_median": float(np.median(full)),
        "weighted_rigid_sigma_mean": weighted_mean(
            rigid, paired["weight"]
        ),
        "weighted_all_sigma_mean": weighted_mean(
            full, paired["weight"]
        ),
        "weighted_rigid_sigma_median": weighted_median(
            rigid, paired["weight"]
        ),
        "weighted_all_sigma_median": weighted_median(
            full, paired["weight"]
        ),
        "median_paired_delta": float(np.median(delta)),
        "median_delta_ci95_low": float(delta_ci[0]),
        "median_delta_ci95_high": float(delta_ci[1]),
        "median_paired_ratio": float(np.median(finite_ratio)),
        "fraction_all_better": improvement,
        "fraction_all_better_ci95_low": float(improvement_ci.low),
        "fraction_all_better_ci95_high": float(improvement_ci.high),
        "wilcoxon_greater_statistic": float(wilcoxon.statistic),
        "wilcoxon_greater_p": float(wilcoxon.pvalue),
    }


def plot_paired_dexterity(paired, output):
    rigid = paired["rigid_sigma"]
    full = paired["all_sigma"]
    delta = full - rigid
    figure, axes = plt.subplots(
        1, 2, figsize=(7.2, 3.05), constrained_layout=True
    )
    hexbin = axes[0].hexbin(
        rigid, full, gridsize=55, bins="log", mincnt=1,
        cmap="viridis", linewidths=0, rasterized=True,
    )
    upper = 1.02 * max(np.max(rigid), np.max(full))
    axes[0].plot(
        (0, upper), (0, upper), "--", color="#444444",
        linewidth=1.0, label="Identity",
    )
    axes[0].set_xlim(0, upper)
    axes[0].set_ylim(0, upper)
    axes[0].set_aspect("equal", adjustable="box")
    axes[0].set_xlabel(r"Rigid baseline $\sigma_{\min}$")
    axes[0].set_ylabel(r"All-joint $\sigma_{\min}$")
    axes[0].set_title("(a) Paired constrained dexterity")
    axes[0].legend(loc="lower right")
    colorbar = figure.colorbar(hexbin, ax=axes[0], pad=0.02)
    colorbar.set_label("Paired-state count (log scale)")

    violin = axes[1].violinplot(
        delta, positions=(1,), widths=0.72,
        showmeans=False, showmedians=False, showextrema=False,
        points=300, bw_method=0.18,
    )
    for body in violin["bodies"]:
        body.set_facecolor("#2166AC")
        body.set_edgecolor("#163D63")
        body.set_alpha(0.75)
    box = axes[1].boxplot(
        delta, positions=(1,), widths=0.18, patch_artist=True,
        showfliers=False,
        medianprops={"color": "white", "linewidth": 1.2},
        boxprops={"facecolor": "#163D63", "edgecolor": "#163D63"},
        whiskerprops={"color": "#163D63"},
        capprops={"color": "#163D63"},
    )
    del box
    axes[1].axhline(0, linestyle="--", color="#555555", linewidth=1)
    axes[1].set_xticks((1,), ("All-joint minus rigid",))
    axes[1].set_ylabel(
        r"Paired gain $\Delta\sigma_{\min}$"
    )
    axes[1].set_title("(b) Distribution of paired gain")
    save_figure(figure, output)


def accuracy_groups(data):
    return {
        "Rigid baseline": data["rigid_rcm_error_m"] * 1e6,
        "All-joint expansion": data["full_rcm_error_m"] * 1e6,
    }


def write_accuracy_samples(path, data):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "configuration", "index", "rcm_error_m",
            "rcm_error_mm", "rcm_error_um", "mu",
            "minimum_region_margin_mm",
        ])
        for key, label in (
            ("rigid", "rigid"), ("full", "all_joint_expansion")
        ):
            error_m = data[f"{key}_rcm_error_m"]
            for index in range(len(error_m)):
                writer.writerow([
                    label, index, error_m[index],
                    error_m[index] * 1e3, error_m[index] * 1e6,
                    data[f"{key}_mu"][index],
                    data[f"{key}_minimum_margin_m"][index] * 1e3,
                ])


def accuracy_summary(groups, repetitions, rng):
    rows = []
    for label, error_um in groups.items():
        mean_ci = bootstrap_ci(
            error_um, np.mean, repetitions, rng
        )
        rmse = lambda values: np.sqrt(np.mean(values * values))
        rmse_ci = bootstrap_ci(
            error_um, rmse, repetitions, rng
        )
        rows.append({
            "configuration": label,
            "samples": len(error_um),
            "mean_error_um": float(np.mean(error_um)),
            "mean_ci95_low_um": float(mean_ci[0]),
            "mean_ci95_high_um": float(mean_ci[1]),
            "rmse_um": float(rmse(error_um)),
            "rmse_ci95_low_um": float(rmse_ci[0]),
            "rmse_ci95_high_um": float(rmse_ci[1]),
            "median_error_um": float(np.median(error_um)),
            "p95_error_um": float(np.quantile(error_um, 0.95)),
            "p99_error_um": float(np.quantile(error_um, 0.99)),
            "maximum_error_um": float(np.max(error_um)),
            "within_1um_fraction": float(np.mean(error_um <= 1.0)),
            "within_10um_fraction": float(np.mean(error_um <= 10.0)),
        })
    return rows


def plot_accuracy(groups, output):
    labels = list(groups)
    values = [groups[label] for label in labels]
    log_values = [np.log10(value + 1e-4) for value in values]
    figure, axes = plt.subplots(
        1, 2, figsize=(7.2, 3.05), constrained_layout=True
    )
    violin = axes[0].violinplot(
        log_values, positions=np.arange(1, len(labels) + 1),
        widths=0.74, showextrema=False, points=300, bw_method=0.15,
    )
    colors = ("#B2182B", "#2166AC")
    for body, color in zip(violin["bodies"], colors):
        body.set_facecolor(color)
        body.set_edgecolor(color)
        body.set_alpha(0.65)
    axes[0].boxplot(
        log_values, positions=np.arange(1, len(labels) + 1),
        widths=0.17, patch_artist=True, showfliers=False,
        medianprops={"color": "white", "linewidth": 1.2},
        boxprops={"facecolor": "#333333", "edgecolor": "#333333"},
        whiskerprops={"color": "#333333"},
        capprops={"color": "#333333"},
    )
    axes[0].set_xticks(np.arange(1, len(labels) + 1), labels)
    axes[0].set_ylabel(
        r"$\log_{10}(e_{\mathrm{RCM}}/\mathrm{\mu m}+10^{-4})$"
    )
    axes[0].set_title("(a) RCM error distribution")

    for label, color in zip(labels, colors):
        sorted_error = np.sort(groups[label])
        probability = np.arange(1, len(sorted_error) + 1) / len(
            sorted_error
        )
        axes[1].step(
            sorted_error, probability, where="post",
            color=color, linewidth=1.4, label=label,
        )
    axes[1].set_xscale("log")
    axes[1].set_xlabel(r"RCM error $e_{\mathrm{RCM}}$ ($\mathrm{\mu m}$)")
    axes[1].set_ylabel("Empirical cumulative probability")
    axes[1].set_ylim(0, 1.005)
    axes[1].set_title("(b) Empirical cumulative distribution")
    axes[1].legend(loc="lower right")
    save_figure(figure, output)


def write_single_row(path, row):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(row))
        writer.writeheader()
        writer.writerow(row)


def write_rows(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    args = parse_args()
    if args.bootstrap < 100:
        raise ValueError("Bootstrap重复次数至少为100")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    set_style()
    data = np.load(args.input)
    rng = np.random.default_rng(args.seed)

    paired = paired_arrays(data)
    write_paired_samples(
        args.output_dir / "paired_dexterity_samples.csv", paired
    )
    write_single_row(
        args.output_dir / "paired_dexterity_summary.csv",
        paired_summary(paired, args.bootstrap, rng),
    )
    plot_paired_dexterity(
        paired, args.output_dir / "paired_constrained_dexterity"
    )

    groups = accuracy_groups(data)
    write_accuracy_samples(
        args.output_dir / "rcm_accuracy_samples.csv", data
    )
    write_rows(
        args.output_dir / "rcm_accuracy_summary.csv",
        accuracy_summary(groups, args.bootstrap, rng),
    )
    plot_accuracy(groups, args.output_dir / "rcm_accuracy")
    print(f"配对灵巧度样本: {len(paired['rigid_sigma']):,}")
    print(f"RCM精度样本: {sum(map(len, groups.values())):,}")
    print(f"结果目录: {args.output_dir}")


if __name__ == "__main__":
    main()
