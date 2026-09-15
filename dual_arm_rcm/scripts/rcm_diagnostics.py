"""Observational decoupled telemetry; disk/terminal I/O stays off control thread.

Joint vectors use radians except index 6 (line, metres). End-of-cycle ctrl
is captured after all five ramp steps; pre-ramp ctrl is recorded separately.
"""
from collections import Counter
import json
from pathlib import Path
import queue
import threading
import time

import numpy as np


def json_value(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


def summarize(rows):
    """Aggregate every cycle, never infer saturation from just one 1 Hz sample."""
    if not rows:
        return {}
    def stats(key):
        a = np.array([r[key] for r in rows], dtype=float)
        return dict(min=float(a.min()), mean=float(a.mean()), max=float(a.max()), p95=float(np.percentile(a, 95)))
    keys = ('rcm_mm', 'slowdown', 'cartesian_factor', 'alpha', 'target_step_mm',
            'requested_step_mm', 'target_backlog_mm', 'cartesian_step_mm',
            'before_slowdown_mm', 'after_slowdown_mm', 'feedback_mm', 'feedforward_mm',
            'actual_step_mm', 'solve_ms', 'svd_ms', 'lstsq_ms', 'mapping_ms',
            'ramp_remaining_max', 'physics_ms', 'diagnostic_capture_ms', 'sample_age_ms')
    result = {k: stats(k) for k in keys}
    result['cycles'] = len(rows)
    result['clock_domain'] = rows[-1]['clock_domain']
    periods = [r['control_period_s'] for r in rows if r['control_period_s'] is not None and r['control_period_s'] > 0]
    result['control_hz'] = float(1 / np.mean(periods)) if periods else None
    result['fractions'] = {key: float(np.mean([r[key] < threshold for r in rows])) for key, threshold in
                           [('slowdown', .5), ('alpha', .5), ('cartesian_factor', .999), ('translation_limit_factor', .999)]}
    result['alpha_limiters'] = dict(Counter(label for r in rows for label in r['alpha_limiters']))
    for key in ('q_target_minus_actual_before', 'ctrl_minus_actual_before',
                'q_target_minus_actual_after', 'ctrl_minus_actual_after',
                'q_target_cycle_delta', 'actual_q_cycle_delta'):
        a = np.abs(np.array([r[key] for r in rows]))
        result[key] = dict(mean_abs=a.mean(axis=0).tolist(), max_abs=a.max(axis=0).tolist())
    result['force_saturation_fraction'] = np.mean([r['force_saturated'] for r in rows], axis=0).tolist()
    return result


def vector_text(v):
    v = np.asarray(v)
    arm = ','.join(f'{x:+.3f}' for x in np.rad2deg(v[:6]))
    wrist = ','.join(f'{x:+.3f}' for x in np.rad2deg(v[7:]))
    return f'J1..6(deg)=[{arm}] line(mm)={v[6]*1000:+.3f} wrist(deg/hinge)=[{wrist}]'


def print_summary(s, last, dropped=0):
    def triple(k):
        a = s[k]
        return f"{a['min']:.3f}/{a['mean']:.3f}/{a['max']:.3f}"
    hz = s['control_hz']
    hz_text = f'{hz:.1f}' if hz else 'n/a'
    print(f"[RCM调试 {s['clock_domain']}] {s['cycles']}周期 min/mean/max: RCM(mm)={triple('rcm_mm')} "
          f"slowdown={triple('slowdown')} Cartesian系数={triple('cartesian_factor')} alpha={triple('alpha')} "
          f"限制轴={s['alpha_limiters'] or '无'}", flush=True)
    print(f"  target步长(mm)={triple('target_step_mm')} Cartesian修正(mm)={triple('cartesian_step_mm')} "
          f"actual步长(mm)={triple('actual_step_mm')} 积压(mm)={triple('target_backlog_mm')} "
          f"solve(ms)={s['solve_ms']['mean']:.3f}/P95={s['solve_ms']['p95']:.3f} "
          f"SVD={s['svd_ms']['mean']:.3f} lstsq={s['lstsq_ms']['mean']:.3f} "
          f"control Hz={hz_text} 丢日志={dropped}", flush=True)
    print('  周期末 q_target-actual: ' + vector_text(last['q_target_minus_actual_after']), flush=True)
    print('  周期末 data.ctrl-actual: ' + vector_text(last['ctrl_minus_actual_after']), flush=True)
    print('  最近周期 Δq_target: ' + vector_text(last['q_target_cycle_delta']) +
          '\n  最近周期 Δactual_q: ' + vector_text(last['actual_q_cycle_delta']), flush=True)


class RCMDiagnostics:
    def __init__(self, enabled=False, log_path=None, console=True):
        self.enabled = enabled
        self.log_path = Path(log_path) if log_path else None
        self.console = console
        self.pending = None
        self.previous_stamp = None
        self.previous_target = self.previous_q = self.previous_reference = None
        self.cycle_period = None
        self.queue = queue.Queue(maxsize=4096)
        self.stop = threading.Event()
        self.thread = None
        self.dropped = 0
        self.error = None
        self.file = None

    def __enter__(self):
        if self.enabled:
            if self.log_path:
                self.log_path.parent.mkdir(parents=True, exist_ok=True)
                self.file = self.log_path.open('w', buffering=1024*1024)
            self.thread = threading.Thread(target=self._write, name='rcm-debug-output', daemon=True)
            self.thread.start()
        return self

    def _write(self):
        rows = []
        last_report = time.perf_counter()
        try:
            while not self.stop.is_set() or not self.queue.empty():
                try:
                    row = self.queue.get(timeout=.1)
                except queue.Empty:
                    row = None
                if row is not None:
                    if self.file:
                        self.file.write(json.dumps(row, default=json_value, ensure_ascii=False) + '\n')
                    rows.append(row)
                now = time.perf_counter()
                if now - last_report >= 1. or (self.stop.is_set() and self.queue.empty()):
                    if rows and self.console:
                        print_summary(summarize(rows), rows[-1], self.dropped)
                    rows.clear()
                    if self.file:
                        self.file.flush()
                    last_report = now
        except Exception as exc:
            self.error = str(exc)
            print(f'RCM诊断输出失败: {exc}', flush=True)
        finally:
            if self.file:
                self.file.close()

    def tick(self, stamp):
        """Call for every control cycle, including clutch-released cycles."""
        self.cycle_period = stamp - self.previous_stamp if self.previous_stamp is not None else None
        self.previous_stamp = stamp

    def begin(self, controller, targets, result, solve_ms, mapping_ms, sample_age_ms,
              clock_domain='wall', case='live'):
        if not self.enabled:
            return
        start = time.perf_counter()
        r = dict(controller.last_diagnostics)
        r.update(targets.last_diagnostics)
        r.update(solve_ms=solve_ms, mapping_ms=mapping_ms, sample_age_ms=sample_age_ms,
                 clock_domain=clock_domain, case=case, control_period_s=self.cycle_period,
                 sim_time_s=float(controller.data.time), physics_ms=0.)
        q, target = r['q_actual_before'], result.q_target.copy()
        r['q_target_minus_actual_before'] = target - q
        r['ctrl_minus_actual_before'] = r['ctrl_before'] - q
        r['q_target_cycle_delta'] = target - self.previous_target if self.previous_target is not None else np.zeros_like(q)
        r['actual_q_cycle_delta'] = q - self.previous_q if self.previous_q is not None else np.zeros_like(q)
        p = r['reference_before_m']
        # Same site-state sampling as the runner; mj_step updates sites before
        # integration, so this is cycle-to-cycle motion with a one-substep lag.
        r['actual_step_mm'] = float(np.linalg.norm(p - self.previous_reference) * 1000) if self.previous_reference is not None else 0.
        self.previous_target, self.previous_q, self.previous_reference = target, q.copy(), p.copy()
        r['diagnostic_capture_ms'] = (time.perf_counter() - start) * 1000
        self.pending = r

    def inactive(self):
        self.pending = None
        self.previous_target = self.previous_q = self.previous_reference = None

    def finish(self, controller, ramp):
        if self.pending is None:
            return None
        start = time.perf_counter()
        r = self.pending
        q = controller.read_q()
        ctrl = controller.data.ctrl[controller.actuator_ids].copy()
        r['q_actual_after'], r['ctrl_after'] = q, ctrl
        r['q_target_minus_actual_after'] = r['q_target'] - q
        r['ctrl_minus_actual_after'] = ctrl - q
        r['ramp_fraction'] = ramp.progress / ramp.substeps
        r['ramp_remaining_max'] = float(np.max(np.abs(ramp.target - ctrl)))
        ids = controller.actuator_ids
        forces = controller.data.actuator_force[ids].copy()
        limits = controller.model.actuator_forcerange[ids]
        limited = controller.model.actuator_forcelimited[ids].astype(bool)
        r['actuator_force'] = forces
        r['force_saturated'] = (limited & ((forces <= limits[:, 0] + 1e-6) | (forces >= limits[:, 1] - 1e-6))).tolist()
        r['diagnostic_capture_ms'] += (time.perf_counter() - start) * 1000
        self.pending = None
        if self.thread is not None and self.error is None:
            try:
                self.queue.put_nowait(r)
            except queue.Full:
                self.dropped += 1
        return r

    def __exit__(self, *args):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=3.)
            if self.thread.is_alive():
                print('RCM诊断线程仍在输出；尾部日志可能尚未写完。', flush=True)
        if self.dropped:
            print(f'RCM诊断队列丢弃了 {self.dropped} 个周期日志。', flush=True)
