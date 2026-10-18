#!/usr/bin/env python3
"""Offline epsilon sweep: historical replay and delayed first-order joint plant.
No ROS/SDK/ServoJ. Plant parameters are hypothetical, not identified hardware.
"""
import argparse
from collections import deque
import json
from pathlib import Path

import numpy as np
import replay_rcm_jitter as replay


def closed_loop(epsilon_m, delay_s, tau_s, speed_mm_s, axis=0,
                feedforward_s=0., velocity_window_s=.06):
    controller = replay.make_controller()
    controller.position_softening_epsilon_m = epsilon_m
    controller.target_velocity_feedforward_s = feedforward_s
    controller.target_velocity_window_s = velocity_window_s
    dt = 1 / 70
    q = controller.read_q()
    actual = q[:6].copy()
    origin = controller.current_tip_pose()[0].copy()
    queue = deque([actual.copy() for _ in range(round(delay_s / dt))])
    errors, rcm, positions, commands = [], [], [], []
    # 4 s slow motion, reversal for 4 s, then 12 s stationary convergence.
    for tick in range(round(20 / dt)):
        t = tick * dt
        distance = speed_mm_s * 1e-3 * (t if t < 4 else max(0., 8 - t))
        target = origin.copy()
        target[axis] += distance
        q[:6] = actual
        replay.set_q(controller, q)
        controller.update_target_velocity(target, t)
        result = controller.solve(target)
        if not result.success:
            raise ValueError("Delayed plant solve failed")
        errors.append(result.position_error_m * 1000)
        rcm.append(result.rcm_error_m * 1000)
        positions.append(controller.current_tip_pose()[0][axis])
        commands.append(result.q_target[:6].copy())
        queue.append(result.q_target[:6].copy())
        delayed = queue.popleft()
        actual += (1 - np.exp(-dt / tau_s)) * (delayed - actual)
        # Match hardware's immediate virtual-axis advance, delayed arm only.
        q = result.q_target.copy()
    errors, rcm, positions = map(np.asarray, (errors, rcm, positions))
    velocity = np.diff(positions) / dt
    # First sustained (3 frames) physical reversal after the target reverses.
    reversal = next((i * dt - 4 for i in range(round(4/dt), round(8/dt)-3)
                     if np.all(velocity[i:i+3] < 0)), None)
    return dict(delay_s=delay_s, effective_delay_s=round(delay_s/dt)*dt,
                tau_s=tau_s, speed_mm_s=speed_mm_s, axis=axis,
                moving_rms_mm=float(np.sqrt(np.mean(errors[:round(8/dt)]**2))),
                steady_rms_mm=float(np.sqrt(np.mean(errors[-70:]**2))),
                reversal_delay_s=reversal, rcm_peak_mm=float(rcm.max()),
                rcm_rms_mm=float(np.sqrt(np.mean(rcm**2))),
                command_rms_second_difference_rad=float(np.sqrt(np.mean(np.diff(commands, n=2, axis=0)**2))),
                command_max_step_rad=float(np.max(np.abs(np.diff(commands, axis=0)))),
                hold_commands=replay.array_stats(commands[round(12/dt):]))


def evaluate(rows, epsilons, feedforward_s=None):
    validation = replay.validate_reproduction(rows)
    if not validation['matched']:
        raise ValueError("Historical reproduction failed")
    results = []
    scenarios = [(e, h) for h in ([0.] if feedforward_s is None else [0., feedforward_s])
                 for e in epsilons]
    for epsilon, horizon in scenarios:
        record = dict(epsilon_mm=epsilon * 1000, feedforward_s=horizon, velocity_window_s=.06)
        for name, start, stop in [('quiet', 1456, 1526), ('moving', 1000, 1350)]:
            _, stats, trace = replay.experiment(rows, start, stop, 'both', epsilon_m=epsilon,
                                                feedforward_s=horizon)
            stats['rcm_peak_mm'] = max(r['rcm_mm'] for r in trace)
            # With prescribed arm feedback this is counterfactual kinematics,
            # NOT physical tracking evidence.
            stats['kinematic_tracking_rms_mm'] = float(np.sqrt(np.mean(
                [r['tracking_mm']**2 for r in trace])))
            record[name] = stats
        record['sensitivity'] = replay.local_sensitivity(rows, 1456, epsilon)
        record['closed_loop'] = [closed_loop(epsilon, delay, tau, speed, axis, horizon)
            for delay, tau in [(0., .04), (.03, .04), (.07, .10), (.12, .10)]
            for speed in [.25, 1.] for axis in range(3)]
        results.append(record)
        print(f"epsilon={epsilon*1000:g} mm feedforward={horizon:g}s quiet RMS="
              f"{record['quiet']['rms_step_rad']*1000:.6f} mrad", flush=True)
    return dict(validation=validation, results=results,
                assumptions=['70 Hz first-order joint position response with transport delay; no plant identification',
                             'No noise, gravity, friction, joint coupling or wrist dynamics in simulated plant',
                             'Virtual insertion advances immediately as in hardware runtime',
                             'Replay uses historical feedback; only simulation estimates physical tracking',
                             'RMS/reversals follow replay_rcm_jitter.array_stats; reversal threshold 1e-5 rad',
                             'Closed-loop target: 4s forward, 4s reverse, 12s hold; steady RMS last 1s'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', type=Path, nargs='+', required=True)
    parser.add_argument('--epsilon-mm', type=float, nargs='+', default=[0, .025, .05, .1, .2, .4, .8])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--compare-feedforward-s', type=float,
                        help='Also evaluate each epsilon with this velocity lead horizon')
    args = parser.parse_args()
    if not np.isfinite(args.epsilon_mm).all() or min(args.epsilon_mm) < 0:
        parser.error('epsilon must be finite and nonnegative')
    if args.compare_feedforward_s is not None and (not np.isfinite(args.compare_feedforward_s)
                                                   or args.compare_feedforward_s <= 0):
        parser.error('feedforward horizon must be finite and positive')
    summary = evaluate(replay.load_rows(args.trace), np.asarray(args.epsilon_mm)/1000,
                       args.compare_feedforward_s)
    summary['source_sha256'] = {str(p.resolve()): replay.sha256(p) for p in
        args.trace + [Path(__file__), Path(replay.__file__),
                      Path(replay.__file__).with_name('decoupled_rcm_controller.py')]}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(summary, indent=2) + '\n')


if __name__ == '__main__':
    main()
