#!/usr/bin/env python3
"""汇总并绘制RCM冗余协调实验。"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DIR = (
    ROOT / "scripts" / "experiment_outputs"
    / "redundancy_lever_experiment"
)
ORDER = ("UR only", "UR + line", "UR + flexible", "All joints")
COLORS = ("#7F7F7F", "#D95F02", "#1B9E77", "#2166AC")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--input", type=Path,
        default=DEFAULT_DIR / "redundancy_lever_steps.csv",
    )
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_DIR)
    return parser.parse_args()


def style():
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "Times", "Liberation Serif"],
        "mathtext.fontset": "stix", "font.size": 9,
        "axes.labelsize": 10, "axes.titlesize": 10,
        "xtick.direction": "in", "ytick.direction": "in",
        "xtick.top": True, "ytick.right": True,
        "savefig.dpi": 600,
    })


def save(fig, path):
    fig.savefig(path.with_suffix(".png"), bbox_inches="tight")
    fig.savefig(path.with_suffix(".pdf"), bbox_inches="tight")
    plt.close(fig)


def load(path):
    with path.open(encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    numeric = {}
    for key in rows[0]:
        if key == "configuration":
            continue
        numeric[key] = np.asarray([float(row[key]) for row in rows])
    numeric["configuration"] = np.asarray([
        row["configuration"] for row in rows
    ])
    return numeric


def summarize(data):
    trials = np.unique(data["trial"].astype(int))
    rows = []
    for label in ORDER:
        for trial in trials:
            mask = (
                (data["configuration"] == label)
                & (data["trial"].astype(int) == trial)
            )
            last = np.flatnonzero(mask)[-1]
            rows.append({
                "configuration": label,
                "trial": trial,
                "terminal_error_mm": data["position_error_mm"][last],
                "tracking_rmse_mm": np.sqrt(np.mean(
                    data["position_error_mm"][mask] ** 2
                )),
                "rcm_rmse_um": np.sqrt(np.mean(
                    data["rcm_error_um"][mask] ** 2
                )),
                "rcm_max_um": np.max(data["rcm_error_um"][mask]),
                "minimum_margin_mm": np.min(
                    data["minimum_margin_mm"][mask]
                ),
                "tip_path_mm": np.sum(data["tip_step_mm"][mask]),
                "ur_contribution_mm": np.sum(
                    data["ur_contribution_mm"][mask]
                ),
                "line_contribution_mm": np.sum(
                    data["line_contribution_mm"][mask]
                ),
                "flex_contribution_mm": np.sum(
                    data["flex_contribution_mm"][mask]
                ),
                "ur_motion_rad": np.sum(data["ur_motion_rad"][mask]),
                "line_motion_mm": np.sum(data["line_motion_mm"][mask]),
                "flex_motion_rad": np.sum(
                    data["flex_motion_rad"][mask]
                ),
                "normalized_joint_motion": np.sum(
                    data["normalized_joint_motion"][mask]
                ),
                "accepted_fraction": np.mean(data["accepted"][mask]),
            })
    return rows


def write_trials(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def write_summary(path, rows):
    fields = [
                "configuration", "trials", "terminal_error_mean_mm",
        "terminal_error_median_mm", "tracking_rmse_mean_mm",
        "success_fraction_0p1mm", "tip_path_mean_mm",
        "rcm_rmse_mean_um", "rcm_max_um", "ur_contribution_mean_mm",
        "line_contribution_mean_mm", "flex_contribution_mean_mm",
        "normalized_joint_motion_mean", "accepted_fraction",
    ]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for label in ORDER:
            selected = [row for row in rows if row["configuration"] == label]
            values = lambda key: np.asarray([row[key] for row in selected])
            writer.writerow({
                "configuration": label,
                "trials": len(selected),
                "terminal_error_mean_mm": np.mean(
                    values("terminal_error_mm")
                ),
                "terminal_error_median_mm": np.median(
                    values("terminal_error_mm")
                ),
                "tracking_rmse_mean_mm": np.mean(
                    values("tracking_rmse_mm")
                ),
                "success_fraction_0p1mm": np.mean(
                    values("terminal_error_mm") <= 0.1
                ),
                "tip_path_mean_mm": np.mean(values("tip_path_mm")),
                "rcm_rmse_mean_um": np.mean(values("rcm_rmse_um")),
                "rcm_max_um": np.max(values("rcm_max_um")),
                "ur_contribution_mean_mm": np.mean(
                    values("ur_contribution_mm")
                ),
                "line_contribution_mean_mm": np.mean(
                    values("line_contribution_mm")
                ),
                "flex_contribution_mean_mm": np.mean(
                    values("flex_contribution_mm")
                ),
                "normalized_joint_motion_mean": np.mean(
                    values("normalized_joint_motion")
                ),
                "accepted_fraction": np.mean(
                    values("accepted_fraction")
                ),
            })


def arrays(rows, key):
    return [
        np.asarray([
            row[key] for row in rows if row["configuration"] == label
        ])
        for label in ORDER
    ]


def violin_box(
    axis, values, ylabel, title, annotate_means=True, mean_decimals=3,
):
    positions = np.arange(1, 5)
    violin = axis.violinplot(
        values, positions=positions, widths=.76,
        showextrema=False, points=250, bw_method=.22,
    )
    for body, color in zip(violin["bodies"], COLORS):
        body.set_facecolor(color)
        body.set_edgecolor(color)
        body.set_alpha(.62)
    axis.set_xticks(positions, ORDER, rotation=15, ha="right")
    axis.set_ylabel(ylabel)
    axis.set_title(title)
    means = np.asarray([np.mean(value) for value in values])
    for position, mean in zip(positions, means):
        axis.plot(
            (position - 0.11, position + 0.11), (mean, mean),
            color="black", linewidth=1.1, solid_capstyle="butt",
            zorder=5,
        )
    if annotate_means:
        span = max(
            max(np.max(value) for value in values)
            - min(np.min(value) for value in values), 1e-12
        )
        for position, mean in zip(positions, means):
            threshold = 10 ** (-mean_decimals)
            text = (
                f"{mean:.{mean_decimals}f}"
                if mean >= threshold else f"<{threshold:g}"
            )
            axis.annotate(
                text, (position, mean), xytext=(0, 8),
                textcoords="offset points", ha="center", va="bottom",
                fontsize=7, fontweight="bold",
            )
    return means


def plot_tracking(rows, output):
    fig, axes = plt.subplots(
        1, 2, figsize=(7.2, 3.15), constrained_layout=True
    )
    terminal = arrays(rows, "terminal_error_mm")
    violin_box(
        axes[0], terminal,
        "Terminal position error (mm)", "(a) Endpoint accuracy",
    )
    success = [
        100.0 * np.mean(value <= 0.1) for value in terminal
    ]
    top = max(np.max(value) for value in terminal)
    axes[0].set_ylim(top=-0.02 + 1.16 * top)
    for position, value in enumerate(success, 1):
        axes[0].text(
            position, 1.08 * top, f"{value:.1f}% success",
            ha="center", va="bottom", fontsize=7,
        )
    tracking = arrays(rows, "tracking_rmse_mm")
    violin_box(
        axes[1], tracking,
        "Trajectory RMSE (mm)", "(b) Tracking accuracy",
    )
    save(fig, output)


def plot_coordination(rows, output):
    x = np.arange(4)
    keys = (
        "ur_contribution_mm", "line_contribution_mm",
        "flex_contribution_mm",
    )
    labels = ("UR", "Linear unit", "Flexible section")
    colors = ("#7F7F7F", "#D95F02", "#1B9E77")
    means = np.asarray([
        [np.mean(values) for values in arrays(rows, key)]
        for key in keys
    ])
    fig, axes = plt.subplots(
        1, 2, figsize=(7.2, 3.15), constrained_layout=True
    )
    bottom = np.zeros(4)
    for value, label, color in zip(means, labels, colors):
        axes[0].bar(x, value, bottom=bottom, label=label, color=color)
        for position, height, base in zip(x, value, bottom):
            if height > 0.35:
                axes[0].text(
                    position, base + height / 2, f"{height:.2f}",
                    ha="center", va="center", fontsize=7,
                    color="white", fontweight="bold",
                )
        bottom += value
    axes[0].set_xticks(x, ORDER, rotation=15, ha="right")
    axes[0].set_ylabel("Accumulated tip-motion contribution (mm)")
    axes[0].set_title("(a) Module coordination")
    axes[0].set_ylim(0, 1.08 * np.max(np.sum(means, axis=0)))
    axes[0].legend()
    violin_box(
        axes[1], arrays(rows, "normalized_joint_motion"),
        "Normalized joint path length", "(b) Configuration-space effort",
    )
    save(fig, output)


def plot_rcm(rows, output):
    fig, axis = plt.subplots(figsize=(4.0, 3.15), constrained_layout=True)
    values = arrays(rows, "rcm_rmse_um")
    violin_box(
        axis, values, r"RCM RMSE ($\mathrm{\mu m}$)",
        "RCM constraint accuracy", mean_decimals=4,
    )
    maxima = [
        np.max([
            row["rcm_max_um"] for row in rows
            if row["configuration"] == label
        ])
        for label in ORDER
    ]
    top = max(np.max(value) for value in values)
    axis.set_ylim(top=1.22 * top)
    for position, maximum in enumerate(maxima, 1):
        axis.text(
            position, 1.12 * top, f"Max={maximum:.3f}",
            ha="center", va="bottom", fontsize=7,
        )
    save(fig, output)


def main():
    args = parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    style()
    data = load(args.input)
    rows = summarize(data)
    write_trials(args.output_dir / "redundancy_lever_trials.csv", rows)
    write_summary(args.output_dir / "redundancy_lever_summary.csv", rows)
    plot_tracking(rows, args.output_dir / "tracking_comparison")
    plot_coordination(rows, args.output_dir / "module_coordination")
    plot_rcm(rows, args.output_dir / "rcm_accuracy_by_configuration")
    print(f"图表与汇总数据: {args.output_dir}")


if __name__ == "__main__":
    main()
