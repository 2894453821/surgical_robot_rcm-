#!/usr/bin/env python3
"""Offline measured-input RCM experiments. No ROS node, SDK instance or plant.

Old traces store virtual joints AFTER solve: use the preceding contiguous row.
Never integrate the six arm commands as measured feedback. Report reproduction
error before interpreting counterfactual experiments as historical evidence.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from decoupled_rcm_controller import DecoupledRCMController
from left_rcm_controller import STEP_LIMITS
from run_left_rcm_control import load_scene

ROOT = Path(__file__).resolve().parents[1]
MODES = ("fixed_all", "fixed_arm", "fixed_target", "both", "target_only")


def load_rows(paths):
    rows = []
    for path in paths:
        for line_number, line in enumerate(path.read_text().splitlines(), 1):
            if not line.strip():
                continue
            row = json.loads(line)
            row["source"] = f"{path}:{line_number}"
            if rows and (row["stamp"] <= rows[-1]["stamp"] or
                         row["sequence"] <= rows[-1]["sequence"]):
                raise ValueError("Trace files must be from one session, oldest first, without overlap")
            rows.append(row)
    if not rows:
        raise ValueError("Empty trace")
    return rows


def input_q(rows, index):
    row = rows[index]
    if row.get("solver_input_q") is not None:
        q = np.asarray(row["solver_input_q"], dtype=float)
    else:
        if index == 0 or row["sequence"] != rows[index - 1]["sequence"] + 1:
            raise ValueError("Cannot reconstruct pre-solve virtual state across missing rows")
        q = np.r_[row["actual_joints"], rows[index - 1]["virtual_model_joints"]]
    if q.shape != (12,) or not np.isfinite(q).all():
        raise ValueError("Invalid solver input q")
    return q


def solver_target(row):
    value = row.get("solver_target_position")
    target = np.asarray(row["limited_target"] if value is None else value, dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError("Invalid solver target")
    return target


def solved(row):
    return bool(row.get("solver_ran", row["active"] and row["feedback_updated"]
                        and not row.get("stationary_hold", False)))


def make_controller():
    model, data, _ = load_scene()
    alignment = json.loads((ROOT / "config/pose_alignment_right.json").read_text())
    reference = json.loads((ROOT / "config/right_rcm_reference.json").read_text())
    config = json.loads((ROOT / "config/omega7_hardware_migration.json").read_text())
    base = model.body("right_base").id
    model.body_pos[base] = alignment["base_xyz_m"]
    model.body_quat[base] = Rotation.from_euler(
        "xyz", alignment["base_rpy_deg"], degrees=True).as_quat()[[3, 0, 1, 2]]
    for index, value in enumerate(reference["joint_positions_rad"], 1):
        data.joint(f"right_j{index}").qpos[0] = value
    data.joint("right_ee_line").qpos[0] = reference["line_position_m"]
    mujoco.mj_kinematics(model, data)
    mujoco.mj_comPos(model, data)
    bottom = data.site("right_ee_cyl_bottom").xpos.copy()
    top = data.site("right_ee_cyl_top").xpos.copy()
    mu = reference["shaft_interpolation_mu"]
    rcm = dict(shaft_bottom_site="right_ee_cyl_bottom", shaft_top_site="right_ee_cyl_top",
               shaft_interpolation_mu=mu, point_world_m=bottom + mu * (top - bottom))
    controller = DecoupledRCMController(model, data, rcm,
        reference_extension_m=config["decoupled_reference_extension_m"],
        response_config=config, side="right")
    controller.diagnostics_enabled = True
    return controller


def set_q(controller, q):
    mujoco.mj_integratePos(controller.model, controller.data.qpos,
                          controller.velocity_map @ (q - controller.read_q()), 1.)
    mujoco.mj_kinematics(controller.model, controller.data)
    mujoco.mj_comPos(controller.model, controller.data)


def configure_row(controller, row):
    controller.maximum_reference_step_m = float(row["reference_step_m"])
    controller.set_hardware_target_lead(row.get("target_lead_scale", 1.))
    if row.get("rcm_point_world_m") is not None:
        controller.rcm_point[:] = row["rcm_point_world_m"]


def array_stats(values):
    values = np.asarray(values)
    delta = np.diff(values, axis=0)
    reversals = ((delta[1:] * delta[:-1] < 0) & (np.abs(delta[1:]) > 1e-5)
                 & (np.abs(delta[:-1]) > 1e-5))
    return dict(peak_to_peak_rad=np.ptp(values, axis=0).tolist(),
                rms_step_rad=float(np.sqrt(np.mean(delta ** 2))),
                reversals_per_joint=reversals.sum(axis=0).tolist())


def validate_reproduction(rows):
    controller = make_controller()
    errors, virtual_errors, repeats, skipped = [], [], [], []
    for index, row in enumerate(rows):
        if not solved(row):
            continue
        try:
            q = input_q(rows, index)
        except ValueError as error:
            skipped.append(dict(index=index, reason=str(error)))
            continue
        configure_row(controller, row)
        set_q(controller, q)
        result = controller.solve(solver_target(row))
        if not result.success:
            raise ValueError(f"Replay solve failed at row {index}")
        reference = row.get("solver_output_q")
        arm = reference[:6] if reference is not None else row["rcm_joint_target"]
        errors.append(float(np.max(np.abs(result.q_target[:6] - arm))))
        virtual_errors.append(float(abs(result.q_target[6] - row["virtual_joint_target"][0])))
        # Repeat without resetting the controller object: detect hidden solver state.
        again = controller.solve(solver_target(row))
        repeats.append(float(np.max(np.abs(again.q_target[:7] - result.q_target[:7]))))
    if not errors:
        raise ValueError("No replayable solved rows")
    return dict(rows=len(errors), skipped=skipped, arm_max_abs_error_rad=max(errors),
                arm_p95_abs_error_rad=float(np.percentile(errors, 95)),
                insertion_max_abs_error_m=max(virtual_errors),
                repeated_input_max_difference=max(repeats),
                matched=bool(max(errors) < 1e-10 and max(virtual_errors) < 1e-10))


def target_stamp(row):
    # Legacy traces have real monotonic cycle times, but no exact mapping time.
    return next(row[key] for key in ("mapped_target_stamp", "input_read_stamp", "stamp")
                if row.get(key) is not None)


def experiment(rows, start, stop, mode, position_gain=1., rcm_gain=.2, epsilon_m=0.,
               feedforward_s=0., velocity_window_s=.06):
    controller = make_controller()
    controller.position_softening_epsilon_m = epsilon_m
    controller.target_velocity_feedforward_s = feedforward_s
    controller.target_velocity_window_s = velocity_window_s
    # Warm up from contiguous preceding mapped targets; do not reset velocity
    # at the chosen analysis boundary in the middle of a movement.
    warmup = start
    while (warmup > 0 and solved(rows[warmup-1])
           and rows[warmup]["sequence"] == rows[warmup-1]["sequence"] + 1
           and target_stamp(rows[start]) - target_stamp(rows[warmup-1]) <= velocity_window_s):
        warmup -= 1
    for row in rows[warmup:start]:
        controller.update_target_velocity(solver_target(
            row if mode in ("both", "target_only", "recorded") else rows[start]), target_stamp(row))
    anchor = input_q(rows, start)
    configure_row(controller, rows[start])
    set_q(controller, anchor)
    controller.data.ctrl[controller.actuator_ids] = anchor
    controller.endpoint_target = anchor[7:].copy()
    controller.position_gain, controller.rcm_gain = position_gain, rcm_gain
    output, records = [], []
    for index in range(start, stop):
        row = rows[index]
        if not solved(row) or not row["active"] or not row["feedback_updated"]:
            raise ValueError("Choose a contiguous active window without hold or duplicate feedback")
        if index > start and row["sequence"] != rows[index - 1]["sequence"] + 1:
            raise ValueError("Missing control cycle in experiment window")
        if (row["reference_step_m"] != rows[start]["reference_step_m"] or
            row.get("target_lead_scale", 1.) != rows[start].get("target_lead_scale", 1.)):
            raise ValueError("Solver parameters changed in experiment window")
        q = controller.read_q()
        if mode == "fixed_all":
            q = anchor.copy()
        elif mode in ("fixed_arm", "target_only"):
            q[:6] = anchor[:6]
        elif mode in ("fixed_target", "both"):
            q[:6] = input_q(rows, index)[:6]
        elif mode == "recorded":
            q = input_q(rows, index)
        else:
            raise ValueError(mode)
        target = solver_target(row if mode in ("both", "target_only", "recorded") else rows[start])
        controller.update_target_velocity(target, target_stamp(row))
        set_q(controller, q)
        result = controller.solve(target)
        diag = controller.last_diagnostics
        if not result.success:
            raise ValueError(f"Counterfactual solve failed in {mode}, row {index}")
        output.append(result.q_target[:6].copy())
        record = dict(index=index, sequence=row["sequence"], stamp=row["stamp"], mode=mode,
                      line_before_m=q[6], line_target_m=result.q_target[6],
                      alpha=diag["alpha"], cartesian_factor=diag["cartesian_factor"],
                      rcm_mm=diag["rcm_mm"], tracking_mm=diag["feedback_mm"],
                      limiter=";".join(diag["alpha_limiters"]))
        for j in range(6):
            record[f"q{j+1}"] = q[j]
            record[f"command{j+1}"] = result.q_target[j]
        records.append(record)
        # Same virtual-axis integration as advance_virtual_joints; never plant dynamics.
        next_q = result.q_target.copy()
        next_q[:6] = q[:6]
        set_q(controller, next_q)
        controller.data.ctrl[controller.actuator_ids] = result.q_target
    output = np.asarray(output)
    stats = array_stats(output)
    stats["rms_second_difference_rad"] = float(np.sqrt(np.mean(np.diff(output, n=2, axis=0)**2)))
    stats["max_step_rad"] = float(np.max(np.abs(np.diff(output, axis=0))))
    stats.update(line_peak_to_peak_mm=1000 * float(np.ptp([r["line_target_m"] for r in records])),
                 alpha_min=min(r["alpha"] for r in records),
                 cartesian_factor_min=min(r["cartesian_factor"] for r in records))
    return output, stats, records


def local_sensitivity(rows, start, epsilon_m=0.):
    controller = make_controller()
    controller.position_softening_epsilon_m = epsilon_m
    configure_row(controller, rows[start])
    q, target = input_q(rows, start), solver_target(rows[start])
    matrices = []
    for epsilon in (1e-7, 5e-8):
        matrix = np.zeros((6, 6))
        for joint in range(6):
            plus, minus = q.copy(), q.copy()
            plus[joint] += epsilon
            minus[joint] -= epsilon
            set_q(controller, plus)
            upper = controller.solve(target).q_target[:6]
            set_q(controller, minus)
            lower = controller.solve(target).q_target[:6]
            matrix[:, joint] = (upper - lower) / (2 * epsilon)
        matrices.append(matrix)
    set_q(controller, q)
    controller.solve(target)
    _, _, segment = controller.shaft_state()
    mu = controller.mu
    factor = 1 + controller.reference_extension_m / np.linalg.norm(segment)
    scales = np.r_[STEP_LIMITS[:7] * controller.rigid_step_scale, .035]
    rcm = np.column_stack(((1-mu)*controller.jac_bottom @ controller.rigid_map
                           + mu*controller.jac_top @ controller.rigid_map, segment)) * scales
    task = np.column_stack((((1-factor)*controller.jac_bottom + factor*controller.jac_top)
                            @ controller.rigid_map, np.zeros(3))) * scales
    _, singular, vt = np.linalg.svd(rcm, full_matrices=True)
    rank = int(np.sum(singular > max(singular[0]*1e-9, 1e-12)))
    reduced = np.linalg.svd(task @ vt[rank:].T, compute_uv=False)
    return dict(command_wrt_feedback=matrices[0].tolist(),
                max_singular_gain=float(np.linalg.svd(matrices[0], compute_uv=False)[0]),
                finite_difference_crosscheck_max_abs=float(np.max(np.abs(matrices[0]-matrices[1]))),
                rcm_rank=rank, reduced_singular_values_m=reduced.tolist(),
                reduced_condition_number=float(reduced[0]/reduced[-1]),
                note="Static local sensitivity, not closed-loop stability or a plant model")


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", type=Path, nargs="+", required=True, help="Oldest rotation first")
    parser.add_argument("--start", type=int, required=True, help="Zero-based row, inclusive")
    parser.add_argument("--stop", type=int, required=True, help="Zero-based row, exclusive")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rows = load_rows(args.trace)
    if not 1 <= args.start < args.stop - 2 <= len(rows) - 2:
        parser.error("Window must contain >= 3 rows and have a predecessor")
    validation = validate_reproduction(rows)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "validation.json").write_text(json.dumps(validation, indent=2) + "\n")
    if not validation["matched"]:
        raise SystemExit("Historical reproduction failed; see validation.json. Do not attribute jitter from this replay.")
    outputs, metrics, records = {}, {}, []
    for mode in MODES:
        outputs[mode], metrics[mode], trace = experiment(rows, args.start, args.stop, mode)
        records.extend(trace)
    observed = np.asarray([r["rcm_joint_target"] for r in rows[args.start:args.stop]])
    feedback = np.asarray([r["actual_joints"] for r in rows[args.start:args.stop]])
    metrics["logged_command"], metrics["logged_feedback"] = array_stats(observed), array_stats(feedback)
    validation["sequential_window_max_abs_error_rad"] = float(np.max(np.abs(outputs["both"]-observed)))
    ablations = {}
    for label, position_gain, rcm_gain in (("no_rcm_correction", 1., 0.),
                                          ("no_position_correction", 0., .2),
                                          ("half_position_gain", .5, .2)):
        _, ablations[label], _ = experiment(rows, args.start, args.stop, "recorded", position_gain, rcm_gain)
    target = np.asarray([solver_target(r) for r in rows[args.start:args.stop]])
    files = list(args.trace) + [Path(__file__).resolve(),
        ROOT / "scripts/decoupled_rcm_controller.py", ROOT / "scripts/left_rcm_controller.py",
        ROOT / "scripts/hardware_rcm_runtime.py", ROOT / "models/dual_i5h_with_surgical_end_effectors.xml",
        ROOT / "config/rcm_points.json", ROOT / "config/pose_alignment_right.json",
        ROOT / "config/right_rcm_reference.json", ROOT / "config/omega7_hardware_migration.json"]
    summary = dict(validation=validation, window=dict(start=args.start, stop_exclusive=args.stop,
        first_sequence=rows[args.start]["sequence"], last_sequence=rows[args.stop-1]["sequence"],
        duration_s=rows[args.stop-1]["stamp"]-rows[args.start]["stamp"],
        target_axis_peak_to_peak_mm=(1000*np.ptp(target, axis=0)).tolist()),
        metrics=metrics, diagnostic_only_ablations=ablations,
        sensitivity=local_sensitivity(rows, args.start),
        versions=dict(python=sys.version, numpy=np.__version__, mujoco=mujoco.__version__),
        source_sha256={str(p.resolve()): sha256(p) for p in files},
        scope="Right-arm rigid 6-axis output + virtual insertion; no wrist replay, plant, ROS or hardware.",
        assumptions=["Current base calibration, reference pose, model and response config; checked against historical outputs",
                     "Old pre-solve virtual state is reconstructed from previous contiguous row",
                     "Feedback is prescribed historical data; counterfactual output does not change the plant",
                     "Ablations are one-step evaluations at recorded state, not deployable controllers"])
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    with (args.output / "cycles.csv").open("w") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    if validation["sequential_window_max_abs_error_rad"] >= 1e-10:
        raise SystemExit("Sequential window reproduction failed; see summary.json")
    print(json.dumps(dict(validation=validation, metrics=metrics, sensitivity=summary["sensitivity"]), indent=2))


if __name__ == "__main__":
    main()
