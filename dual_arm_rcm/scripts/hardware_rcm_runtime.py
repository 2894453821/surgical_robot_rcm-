"""Hardware-only scheduling and asynchronous observation; no physics or GUI."""

from collections import deque
import json
import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path
import threading
import time

import mujoco
import numpy as np
import surgical_rcm_runtime as ros
from std_msgs.msg import Float64MultiArray, String
from sensor_msgs.msg import JointState
from line_ads import create_line_ads

# Protective software exit thresholds, not certified physical stop limits.
FEEDBACK_MAX_AGE_S = 0.100
RCM_ABORT_ERROR_M = 0.01
SCENE_PERIOD_S = 1.0 / 30.0


def assert_hardware_health(controller, last_feedback_received):
    now = time.monotonic()
    if last_feedback_received is None:
        raise RuntimeError("RCM 保护退出：没有有效反馈时间")
    age = now - last_feedback_received
    if not np.isfinite(age) or age < 0 or age > FEEDBACK_MAX_AGE_S:
        raise RuntimeError(f"RCM 保护退出：反馈陈旧 {age * 1000:.1f} ms（上限 {FEEDBACK_MAX_AGE_S * 1000:g} ms）")
    error = float(np.linalg.norm(controller.axis_error_vector()))
    if not np.isfinite(error) or error > RCM_ABORT_ERROR_M:
        raise RuntimeError(f"RCM 保护退出：模型轴线偏差 {error * 1000:.3f} mm（上限 {RCM_ABORT_ERROR_M * 1000:g} mm）")


def forward_kinematics(model, data):
    # The existing RCM Jacobians need sites and COM frames, not integration or
    # a dynamics/constraint solve. Keep contact detection as a stop condition.
    mujoco.mj_kinematics(model, data)
    mujoco.mj_comPos(model, data)
    mujoco.mj_collision(model, data)


def configure_hardware_response(controller, targets, lead_scale, target_ramp_enabled):
    """Startup-only hardware settings; no prediction or command accumulation."""
    if type(target_ramp_enabled) is not bool:
        raise ValueError("hardware_target_ramp_enabled must be boolean")
    if controller.unlimited_commands:
        raise ValueError("hardware response requires bounded RCM commands")
    controller.set_hardware_target_lead(lead_scale)
    if not target_ramp_enabled:
        # Only remove the redundant upstream translation ramp. The mapper's
        # workspace bound, rotation limits and worker's config remain intact.
        targets.config = dict(targets.config, translation_step_m=float("inf"))


class StationaryTargetHold:
    """Freeze the arm command while the raw master input is quiet.

    The mapped target can drift slowly because of sensor noise. Therefore the
    hardware path compares raw-master positions against a fixed anchor. Slow
    cumulative motion must release hold even when every adjacent step is small.
    Feedback health is checked by the caller on EVERY tick, including hold.
    """

    def __init__(self, config):
        self.enabled = config.get("hardware_stationary_hold_enabled", False)
        if type(self.enabled) is not bool:
            raise ValueError("hardware_stationary_hold_enabled must be boolean")
        defaults = dict(stable_s=0.25, quiet_m=0.00003, resume_m=0.00006,
                        master_step_m=0.00025,
                        tracking_m=0.0003, rcm_m=0.0003,
                        abort_tracking_m=0.001, abort_rcm_m=0.0005)
        for name, default in defaults.items():
            value = float(config.get("hardware_stationary_hold_" + name, default))
            if not np.isfinite(value) or value <= 0:
                raise ValueError("stationary hold thresholds must be finite and positive")
            setattr(self, name, value)
        if (self.resume_m <= self.quiet_m or self.abort_tracking_m <= self.tracking_m
                or self.abort_rcm_m <= self.rcm_m):
            raise ValueError("stationary hold exit thresholds must exceed entry thresholds")
        self.reset()

    def reset(self):
        self.holding = False
        self.anchor = None
        self.actual_anchor = None
        self.last_master = None
        self.quiet_since = None
        self.settled_since = None

    def update(self, now, active, fresh_feedback, requested, actual_position,
               rcm_error, master_position=None):
        if not self.enabled or not active:
            self.reset()
            return False
        requested = np.asarray(requested, dtype=float)
        actual_position = np.asarray(actual_position, dtype=float)
        raw_master = (None if master_position is None
                      else np.asarray(master_position, dtype=float))
        tracking_error = float(np.linalg.norm(requested - actual_position))
        if (not np.isfinite(requested).all()
                or not np.isfinite(actual_position).all()
                or (raw_master is not None and not np.isfinite(raw_master).all())
                or not np.isfinite([now, tracking_error, rcm_error]).all()):
            raise RuntimeError("静止保持检测含非有限值")
        master_step = None
        if raw_master is not None:
            master_step = (float(np.linalg.norm(raw_master - self.last_master))
                           if self.last_master is not None else 0.0)
            if self.last_master is None:
                self.last_master = raw_master.copy()
        if self.holding:
            # Do not silently re-enter a chasing loop when a held pose drifts.
            held_error = float(np.linalg.norm(self.actual_anchor - actual_position))
            if held_error > self.abort_tracking_m or rcm_error > self.abort_rcm_m:
                raise RuntimeError("静止保持偏差超限，请求停止并重新检查摆位")
            if raw_master is not None and master_step <= self.master_step_m:
                return True
            self.reset()
            if raw_master is not None:
                self.last_master = raw_master.copy()
        if raw_master is not None:
            if master_step is not None and master_step <= self.master_step_m:
                if self.quiet_since is None:
                    self.quiet_since = now
            else:
                self.last_master = raw_master.copy()
                self.quiet_since = now
                self.settled_since = None
        elif self.anchor is None or np.linalg.norm(requested - self.anchor) > self.quiet_m:
            self.anchor = requested.copy()
            self.quiet_since = now
            self.settled_since = None
        if not fresh_feedback:
            return False
        # Raw-master quieting freezes the Cartesian request, but final joint
        # hold must still wait for the robot to converge. Otherwise a stopped
        # master could freeze a command while the arm is still millimeters
        # away from it, which creates a second source of stop transients.
        if tracking_error > self.tracking_m:
            self.settled_since = None
            return False
        if rcm_error > self.rcm_m:
            self.settled_since = None
            return False
        if self.settled_since is None:
            self.settled_since = now
        if now - max(self.quiet_since, self.settled_since) >= self.stable_s:
            self.holding = True
            self.anchor = requested.copy()
            self.actual_anchor = actual_position.copy()
            if raw_master is not None:
                self.last_master = raw_master.copy()
        return self.holding


class SceneOutput:
    """One immutable latest snapshot; only the observer thread touches ROS I/O.

    Wire format: qpos, ctrl, body_pos, body_quat, RCM point, mapped target.
    The viewer uses the same model and checks the exact payload length.
    """

    def __init__(self, console=False, trace_path=None):
        self.console = console
        self.trace_path = trace_path
        self.servo_target = None
        self.driver_timing = None
        self._last_recorded_driver_timing = None
        self.record_sequence = 0
        self.latest = None
        self.rows = deque(maxlen=256)
        self.events = deque(maxlen=8)
        self.stop = threading.Event()
        self.publisher = ros.Publisher(
            "/surgical_rcm/simulation_state", Float64MultiArray, queue_size=1)
        self.signals = ros.Publisher(
            "/surgical_rcm/control_signals", String, queue_size=1)
        self.timing = ros.Publisher(
            "/surgical_rcm/timing", String, queue_size=1)
        self.keys = ros.Subscriber(
            "/surgical_rcm/viewer_key", String,
            lambda msg: self.events.append(msg.data), queue_size=1)
        self.servo_subscriber = ros.Subscriber(
            "/aubo_i5/servo_target", JointState, self._servo_callback,
            queue_size=1, tcp_nodelay=True)
        self.driver_timing_subscriber = ros.Subscriber(
            "/aubo_i5/timing", String, self._driver_timing_callback,
            queue_size=1, tcp_nodelay=True)
        self.thread = threading.Thread(target=self._run, daemon=True,
                                       name="rcm-observer-output")
        self.thread.start()

    def capture(self, model, data, rcm_point, target):
        self.latest = np.concatenate((data.qpos, data.ctrl,
                                      model.body_pos.ravel(), model.body_quat.ravel(),
                                      rcm_point, target))

    def record(self, row):
        self.record_sequence += 1
        row["sequence"] = self.record_sequence
        # Capture this immutable callback snapshot with the control row, not
        # later during file output, which may lag the control loop.
        row["servo_target_latest_at_record"] = self.servo_target
        driver = self.driver_timing
        if driver is not self._last_recorded_driver_timing:
            # Driver publishes at ~1 Hz: store each update once, not 100 times.
            row["driver_timing_update"] = driver
            self._last_recorded_driver_timing = driver
        self.rows.append(row)

    def _driver_timing_callback(self, message):
        received_at = time.monotonic()
        try:
            values = json.loads(message.data)
            if isinstance(values, dict):
                self.driver_timing = dict(received_at=received_at, values=values)
        except (ValueError, TypeError):
            pass

    def _servo_callback(self, message):
        self.servo_target = dict(stamp=ros.stamp_seconds(message.header.stamp),
                                 received=time.monotonic(),
                                 names=list(message.name), position=list(message.position))

    def _run(self):
        # File creation, formatting and rotation all stay on this observer.
        trace = None
        try:
            if self.trace_path:
                try:
                    trace = RotatingFileHandler(self.trace_path, maxBytes=5 * 1024 * 1024,
                                                backupCount=1, encoding="utf-8")
                    trace.setFormatter(logging.Formatter("%(message)s"))
                    ros.loginfo("RCM 逐周期观测日志: %s（最多约 10 MiB）", self.trace_path)
                except OSError as error:
                    ros.logwarn("无法保存 RCM 观测日志: %s", error)
            self._publish_loop(trace)
        finally:
            if trace is not None:
                trace.close()

    def _publish_loop(self, trace):
        import json
        last_report = time.monotonic()
        batch = []
        previous = None
        while not self.stop.wait(SCENE_PERIOD_S) and not ros.is_shutdown():
            snapshot = self.latest
            if snapshot is not None:
                self.publisher.publish(Float64MultiArray(data=snapshot.tolist()))
            latest_serialized = None
            for _ in range(len(self.rows)):
                if self.stop.is_set():
                    return
                row = self.rows.popleft()
                if previous is not None:
                    row["period_ms"] = 1000 * (row["stamp"] - previous)
                previous = row["stamp"]
                batch.append(row)
                serialized = json.dumps(row)
                if trace is not None:
                    trace.handle(logging.LogRecord("rcm_trace", logging.INFO, "", 0,
                                                   serialized, (), None))
                latest_serialized = serialized
            # Viewer consumes only the latest state at 30 Hz. Preserve every
            # row in the trace, but avoid publishing/reparsing a burst of old
            # JSON rows after an observer delay.
            if latest_serialized is not None:
                self.signals.publish(latest_serialized)
            now = time.monotonic()
            if now - last_report >= 1.0:
                if batch:
                    summary = {}
                    for key in ("period_ms", "feedback_ms", "mapping_ms", "mapping_cpu_ms",
                                "solve_ms", "publish_ms", "aubo_publish_ms", "line_enqueue_ms",
                                "work_ms", "input_age_ms",
                                "target_backlog_mm", "tracking_error_mm", "rcm_error_mm"):
                        values = np.array([r[key] for r in batch if key in r])
                        if values.size:
                            summary[key] = dict(mean=float(values.mean()),
                                                min=float(values.min()),
                                                max=float(values.max()),
                                                std=float(values.std()))
                    if "period_ms" in summary:
                        summary["control_hz"] = 1000 / summary["period_ms"]["mean"]
                    summary["omega_hz"] = batch[-1]["omega_hz"]
                    summary["omega_period"] = batch[-1]["omega_period"]
                    summary["omega_diagnostics"] = batch[-1].get("omega_diagnostics")
                    summary["line_ads_status"] = batch[-1].get("line_ads_status")
                    summary["missed_deadlines"] = sum(r["missed_deadlines"] for r in batch)
                    active_rows = [r for r in batch if r["active"]]
                    summary["active_cycles"] = len(active_rows)
                    summary["target_limited_fraction"] = (
                        sum(r["target_backlog_mm"] > 1e-6 for r in active_rows) / len(active_rows)
                        if active_rows else None)
                    for key in ("arm_lead_utilization", "solver_alpha", "cartesian_lead_factor", "rcm_slowdown"):
                        values = np.array([r[key] for r in active_rows if key in r])
                        if values.size:
                            summary[key] = dict(mean=float(values.mean()), min=float(values.min()),
                                                max=float(values.max()), std=float(values.std()))
                    summary["target_lead_scale"] = batch[-1].get("target_lead_scale", 1.0)
                    summary["master_target_ramp_enabled"] = batch[-1].get("master_target_ramp_enabled", True)
                    summary["driver_timing_latest"] = self.driver_timing
                    summary["stationary_hold"] = batch[-1].get("stationary_hold", False)
                    summary["stationary_hold_cycles"] = sum(r.get("stationary_hold", False) for r in batch)
                    self.timing.publish(json.dumps(summary))
                    if self.console:
                        ros.loginfo("[RCM timing] %s", json.dumps(summary))
                batch.clear()
                last_report = now

    def close(self):
        self.stop.set()
        # Never join an observer that may be blocked on terminal or ROS output.
        self.keys.unregister()
        self.servo_subscriber.unregister()
        self.driver_timing_subscriber.unregister()


def advance_virtual_joints(controller, target, include_arm=False):
    """Only axes without AUBO feedback use command kinematics.

    By default the six AUBO axes stay measured. The optional reference model
    advances all axes with the same reduced-coordinate map and followers.
    """
    model, data = controller.model, controller.data
    delta = np.asarray(target) - controller.read_q()
    if not include_arm:
        delta[:6] = 0.0
    mujoco.mj_integratePos(model, data.qpos, controller.velocity_map @ delta, 1.0)
    data.ctrl[controller.actuator_ids] = target
    data.qvel[:] = 0.0
    forward_kinematics(model, data)


def assert_reference_lead(target, measured, limit):
    lead = float(np.max(np.abs(np.asarray(target)[:6] - np.asarray(measured)[:6])))
    if not np.isfinite(lead):
        raise RuntimeError("虚拟参考与实测关节差值非有限")
    # None disables only this upper-loop magnitude guard; keep diagnostics
    # and finite-state validation, and leave the driver's guard untouched.
    if limit is not None and lead > limit:
        raise RuntimeError(f"虚拟参考超前实测关节 {lead:.6f} rad（上限 {limit:g} rad）")
    return lead


class VirtualReferenceGovernor:
    """Rate-limit mapped translation and retime the whole rigid RCM step.

    Cartesian acceleration applies to the mapped translation input, not each
    joint. Lead/hold safety takes priority over smooth deceleration. Optional
    target tracking uses virtual position error; no measured-position correction
    or integral backlog is accumulated here.
    """

    def __init__(self, config):
        self.tracking_mode = config.get("hardware_virtual_reference_tracking_mode", "incremental")
        if self.tracking_mode not in ("incremental", "target"):
            raise ValueError("hardware_virtual_reference_tracking_mode must be incremental or target")
        self.tracking_gain_s_inv = float(config.get("hardware_virtual_reference_tracking_gain_s_inv", 4.0))
        if not np.isfinite(self.tracking_gain_s_inv) or self.tracking_gain_s_inv <= 0:
            raise ValueError("hardware_virtual_reference_tracking_gain_s_inv must be finite and positive")
        defaults = dict(speed_m_s=.005, acceleration_m_s2=.025,
                        joint_speed_rad_s=.1, insertion_speed_m_s=.005,
                        slowdown_lead_rad=.005, hold_lead_rad=.015)
        for key, default in defaults.items():
            name = "hardware_virtual_reference_" + key
            value = float(config.get(name, default))
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
            setattr(self, key, value)
        if not self.slowdown_lead_rad < self.hold_lead_rad < .05:
            raise ValueError("virtual reference requires slowdown_lead_rad < hold_lead_rad < 0.05")
        self.lag_recovery_tau_s = float(config.get("hardware_virtual_reference_lag_recovery_tau_s", 0.))
        if not np.isfinite(self.lag_recovery_tau_s) or self.lag_recovery_tau_s < 0:
            raise ValueError("hardware_virtual_reference_lag_recovery_tau_s must be finite and nonnegative")
        self.reset()

    def reset(self):
        self.velocity = np.zeros(3)
        self.lag_factor = 1.0
        self.step_factor = 1.0

    def requested_increment(self, mapped_increment, target, virtual_position, dt):
        if self.tracking_mode == "incremental":
            return np.asarray(mapped_increment).copy()
        # A stable proportional step, before the existing rate/lag limits.
        # Recompute from the current virtual model every tick so limited motion
        # remains as target error, including after the master stops moving.
        return -np.expm1(-self.tracking_gain_s_inv * dt) * (
            np.asarray(target) - np.asarray(virtual_position))

    def limit_increment(self, increment, reference, measured, dt):
        lead = assert_reference_lead(reference, measured, None)
        fraction = np.clip((lead - self.slowdown_lead_rad) /
                           (self.hold_lead_rad - self.slowdown_lead_rad), 0., 1.)
        raw_lag_factor = float(1 - fraction * fraction * (3 - 2 * fraction))
        # Smooth speed recovery only; never delay protective reductions.
        if self.lag_recovery_tau_s > 0 and raw_lag_factor > self.lag_factor:
            self.lag_factor += -np.expm1(-dt / self.lag_recovery_tau_s) * (raw_lag_factor - self.lag_factor)
        else:
            self.lag_factor = raw_lag_factor
        self.step_factor = 1.0
        if self.lag_factor == 0:
            self.velocity.fill(0)
            return np.zeros(3)
        requested = np.asarray(increment) / dt
        norm = float(np.linalg.norm(requested))
        speed = self.speed_m_s * self.lag_factor
        if norm > speed:
            requested = requested * (speed / norm)
        change = requested - self.velocity
        change_norm = float(np.linalg.norm(change))
        if change_norm > self.acceleration_m_s2 * dt:
            change *= self.acceleration_m_s2 * dt / change_norm
        self.velocity += change
        return self.velocity * dt

    def limit_target(self, reference, target, measured, dt):
        # One scalar for all seven RCM variables preserves the direction of
        # the constrained step; independent axis clipping would not.
        delta = np.asarray(target)[:7] - np.asarray(reference)[:7]
        bounds = np.r_[np.full(6, self.joint_speed_rad_s), self.insertion_speed_m_s] * dt
        ratios = np.divide(bounds, np.abs(delta), out=np.full(7, np.inf),
                           where=np.abs(delta) > 0)
        factor = min(1., float(np.min(ratios))) * self.lag_factor
        # Bound the prospective step as well as the existing lead. This is a
        # reference hold, not the optional upper abort or a position correction.
        lead = np.asarray(reference)[:6] - np.asarray(measured)[:6]
        for offset, step in zip(lead, delta[:6]):
            if step > 0:
                factor = min(factor, (self.hold_lead_rad - offset) / step)
            elif step < 0:
                factor = min(factor, (-self.hold_lead_rad - offset) / step)
        self.step_factor = float(np.clip(factor, 0., 1.))
        limited = np.asarray(target).copy()
        limited[:7] = np.asarray(reference)[:7] + self.step_factor * delta
        return limited


def run_hardware_loop(model, data, controller, targets, config, sdk_root,
                      hardware_adapter, worker_factory=None, debug=False):
    from omega7_teleop import Omega7Error
    from omega7_process import ProcessOmegaWorker

    worker_factory = worker_factory or ProcessOmegaWorker
    stationary_hold = StationaryTargetHold(config)
    control_rate_hz = float(config.get("hardware_control_rate_hz", 100.0))
    if not np.isfinite(control_rate_hz) or control_rate_hz <= 0:
        raise ValueError("hardware_control_rate_hz must be finite and positive")
    period = 1.0 / control_rate_hz
    state_mode = config.get("hardware_solver_state_mode", "measured")
    if state_mode not in ("measured", "virtual_reference"):
        raise ValueError("hardware_solver_state_mode must be measured or virtual_reference")
    virtual_reference = state_mode == "virtual_reference"
    if not virtual_reference and config.get("hardware_virtual_reference_tracking_mode", "incremental") != "incremental":
        raise ValueError("target tracking requires virtual_reference solver state")
    reference_lead_limit = config.get("hardware_virtual_reference_max_lead_rad", 0.02)
    if reference_lead_limit is not None:
        reference_lead_limit = float(reference_lead_limit)
        if not np.isfinite(reference_lead_limit) or not 0 < reference_lead_limit <= 0.025:
            raise ValueError("hardware_virtual_reference_max_lead_rad must be null or in (0, 0.025]")
    if virtual_reference and (controller.position_gain != 0 or controller.unlimited_commands):
        raise ValueError("virtual_reference requires zero position gain and bounded commands")
    controller.hardware_virtual_reference = virtual_reference
    governor = VirtualReferenceGovernor(config) if virtual_reference else None
    trace_path = ros.trace_path() if debug else None
    output = SceneOutput(console=debug, trace_path=trace_path)
    paused = False
    next_scene = time.perf_counter()
    was_active = False
    held_arm = None
    # Freeze Tk-backed calibration values before entering the control loop.
    hardware_adapter.freeze_mapping()
    failure = None
    failure_context = None
    adapter_closed = False
    cycle_timings = {}
    stage = "startup"
    stage_started = cycle_started = time.monotonic()
    line_ads = create_line_ads(config)
    try:
        # ADS connection/setup may block. Finish it before opening the master.
        if line_ads is not None:
            hardware_adapter.sync_feedback(model, data, controller, kinematic=True)
            assert_hardware_health(controller, hardware_adapter.last_feedback_received)
            line_ads.start(controller.read_q()[6])
        with worker_factory(config, sdk_root) as worker:
            try:
                hardware_adapter.sync_feedback(model, data, controller, kinematic=True)
                assert_hardware_health(controller, hardware_adapter.last_feedback_received)
                def startup_poll():
                    snapshot = worker.latest()
                    if worker.error:
                        raise Omega7Error(str(worker.error))
                    if snapshot is None or time.perf_counter() - snapshot[0].timestamp_s > config["input_timeout_s"]:
                        raise Omega7Error("启动期间主手样本超时，停止真机控制")
                hardware_adapter.start(model, data, controller, startup_poll=startup_poll)
                held_arm = controller.read_q()[:6].copy()
                last_target = controller.read_q().copy()
                reference_qpos = data.qpos.copy()
                deadline = time.perf_counter()
                previous_begin = None
                while not ros.is_shutdown():
                    remaining = deadline - time.perf_counter()
                    if remaining > 0:
                        time.sleep(remaining)  # sole, deadline-based control pacing
                    begin = time.perf_counter()
                    # Do not catch up missed time with a large reference step.
                    reference_dt = period if previous_begin is None else min(period, max(1e-6, begin - previous_begin))
                    previous_begin = begin
                    cycle_started = time.monotonic()
                    cycle_timings = {}
                    stage, stage_started = "events", time.monotonic()
                    if line_ads is not None:
                        line_ads.check_health()
                    while output.events:
                        key = output.events.popleft()
                        if key == "quit":
                            return
                        if key == "pause":
                            paused = not paused
                            targets.need_release = True
                        elif key == "mode":
                            targets.rotation_only = not targets.rotation_only
                            targets.need_release = True
                    mark = time.perf_counter()
                    stage, stage_started = "feedback_sync_and_health", time.monotonic()
                    feedback_updated = hardware_adapter.sync_feedback(model, data, controller, kinematic=True) is True
                    assert_hardware_health(controller, hardware_adapter.last_feedback_received)
                    feedback_ms = 1000 * (time.perf_counter() - mark)
                    cycle_timings["feedback_ms"] = feedback_ms
                    stage, stage_started = "master_input", time.monotonic()
                    snapshot = worker.latest()
                    input_read_stamp = time.perf_counter()
                    if worker.error:
                        raise Omega7Error(str(worker.error))
                    input_age_s = None if snapshot is None else input_read_stamp - snapshot[0].timestamp_s
                    if input_age_s is None or input_age_s > config["input_timeout_s"]:
                        raise Omega7Error(
                            f"主手样本超时，停止真机控制：age_ms="
                            f"{None if input_age_s is None else round(input_age_s*1000, 3)}，"
                            f"limit_ms={config['input_timeout_s']*1000:g}")
                    if data.ncon or not np.isfinite(data.qpos).all():
                        raise RuntimeError("运动学状态无效或存在接触，停止真机控制")
                    measured_qpos = data.qpos.copy()
                    measured_q = controller.read_q().copy()
                    measured_position = controller.current_tip_pose()[0].copy()
                    measured_rcm_error = float(np.linalg.norm(controller.axis_error_vector()))
                    if virtual_reference and was_active:
                        data.qpos[:] = reference_qpos
                        forward_kinematics(model, data)
                    mark = time.perf_counter()
                    stage, stage_started = "mapping", time.monotonic()
                    mapping_cpu_begin = time.thread_time()
                    active = targets.update(snapshot[0], *controller.current_tip_pose(), paused=paused)
                    if line_ads is not None and not active:
                        line_ads.release_clutch()
                    mapping_cpu_ms = 1000 * (time.thread_time() - mapping_cpu_begin)
                    mapping_ms = 1000 * (time.perf_counter() - mark)
                    cycle_timings["mapping_ms"] = mapping_ms
                    mark = time.perf_counter()
                    stage, stage_started = "solve", time.monotonic()
                    q_target = controller.read_q()
                    # Preserve the measured/virtual state BEFORE virtual axes
                    # advance. Post-command q cannot replay this solver input.
                    solver_input_q = q_target.tolist() if debug else None
                    solver_ran = False
                    solver_start_stamp = solver_end_stamp = None
                    solver_output_q = solver_target_position = solver_success = None
                    reference_before = controller.current_tip_pose()[0]
                    rcm_error_before = float(np.linalg.norm(controller.axis_error_vector()))
                    # Use the requested target, so an upstream ramp cannot hide
                    # renewed master motion. Both errors use measured kinematics.
                    holding = stationary_hold.update(
                        time.monotonic(), active, feedback_updated,
                        targets.requested_position,
                        measured_position, measured_rcm_error,
                        master_position=snapshot[0].position_m)
                    if governor is not None:
                        if not active or holding or not was_active:
                            governor.reset()
                        if active and not holding:
                            requested_increment = governor.requested_increment(
                                controller.reference_increment, targets.position, reference_before, reference_dt)
                            controller.reference_increment = governor.limit_increment(
                                requested_increment, q_target, measured_q, reference_dt)
                    if holding:
                        # Keep the last commanded arm AND insertion coordinates;
                        # entering hold cannot introduce a new six-axis target.
                        q_target = last_target.copy()
                        if feedback_updated:
                            q_target[7:] = controller.wrist_command_target()
                    elif active and governor is not None and governor.lag_factor == 0:
                        # Keep the rigid reference while the lower loop catches
                        # up. Wrist mapping stays independent as before.
                        q_target[7:] = controller.wrist_command_target()
                    elif active and not feedback_updated and not virtual_reference:
                        q_target = last_target.copy()
                    elif active:
                        controller.prefer_master_motion(targets.translation_input, targets.rotation_input)
                        solver_ran = True
                        if debug:
                            solver_target_position = targets.position.tolist()
                        solver_start_stamp = time.perf_counter()
                        result = controller.solve(targets.position, targets.rotation)
                        solver_end_stamp = time.perf_counter()
                        solver_success = bool(result.success)
                        if debug:
                            solver_output_q = result.q_target.tolist()
                        if result.success:
                            q_target = result.q_target.copy()
                            if governor is not None:
                                q_target = governor.limit_target(
                                    controller.read_q(), q_target, measured_q, reference_dt)
                        else:
                            targets.need_release = True
                            targets.hold(*controller.current_tip_pose())
                            active = False
                            stationary_hold.reset()
                            if governor is not None:
                                governor.reset()
                    solve_ms = 1000 * (time.perf_counter() - mark)
                    cycle_timings["solve_ms"] = solve_ms
                    if virtual_reference:
                        # Never let reference kinematics stand in for measured
                        # health checks, visualization or the release latch.
                        data.qpos[:] = measured_qpos
                        forward_kinematics(model, data)
                    if not active:
                        if was_active:
                            # Latch once on release. Re-publishing noisy feedback
                            # every cycle would itself create a moving hold target.
                            held_arm = controller.read_q()[:6].copy()
                            controller.previous_step.fill(0.0)
                        q_target[:6] = held_arm
                    else:
                        held_arm = q_target[:6].copy()
                    if not np.isfinite(q_target).all():
                        raise RuntimeError("RCM 目标含非有限值")
                    reference_lead_rad = None
                    if virtual_reference:
                        reference_lead_rad = assert_reference_lead(
                            q_target, measured_q, reference_lead_limit)
                        if active:
                            data.qpos[:] = reference_qpos if was_active else measured_qpos
                            forward_kinematics(model, data)
                            advance_virtual_joints(controller, q_target, include_arm=True)
                            if data.ncon or not np.isfinite(data.qpos).all():
                                raise RuntimeError("虚拟参考状态无效或存在接触")
                            assert_hardware_health(controller, hardware_adapter.last_feedback_received)
                            reference_qpos = data.qpos.copy()
                            data.qpos[:] = measured_qpos
                            forward_kinematics(model, data)
                        else:
                            reference_qpos = measured_qpos.copy()
                    stage, stage_started = "virtual_joints_and_health", time.monotonic()
                    if feedback_updated or not active or virtual_reference:
                        advance_virtual_joints(controller, q_target)
                    last_target = q_target.copy()
                    if data.ncon:
                        raise RuntimeError("虚拟轴目标存在接触，停止真机控制")
                    # Recheck immediately before publish: mapping/solve or virtual
                    # insertion may invalidate the earlier freshness/RCM check.
                    assert_hardware_health(controller, hardware_adapter.last_feedback_received)
                    mark = time.perf_counter()
                    stage, stage_started = "publish", time.monotonic()
                    line_command_sequence = None
                    if line_ads is not None:
                        if active:
                            if not was_active:
                                # First engaged target defines zero displacement,
                                # preserving the last PLC target exactly.
                                line_ads.begin_clutch(q_target[6])
                            line_command_sequence = line_ads.publish(q_target[6])
                        else:
                            # Also covers a solver failure after clutch mapping.
                            line_ads.release_clutch()
                        assert_hardware_health(controller, hardware_adapter.last_feedback_received)
                        line_ads.check_health()
                    aubo_publish_start = time.perf_counter()
                    line_enqueue_ms = 1000 * (aubo_publish_start - mark)
                    hardware_adapter.publish_target(q_target[:6])
                    publish_end_stamp = time.perf_counter()
                    aubo_publish_ms = 1000 * (publish_end_stamp - aubo_publish_start)
                    publish_start_stamp = mark
                    publish_ms = 1000 * (publish_end_stamp - publish_start_stamp)
                    cycle_timings["publish_ms"] = publish_ms
                    cycle_timings["line_enqueue_ms"] = line_enqueue_ms
                    cycle_timings["aubo_publish_ms"] = aubo_publish_ms
                    stage, stage_started = "observation", time.monotonic()
                    was_active = active
                    if begin >= next_scene:
                        output.capture(model, data, controller.rcm_point, targets.position)
                        next_scene += (int((begin - next_scene) / SCENE_PERIOD_S) + 1) * SCENE_PERIOD_S
                    target_backlog_mm = 1000 * float(np.linalg.norm(targets.requested_position - targets.position))
                    tracking_error_mm = 1000 * float(np.linalg.norm(
                        targets.position - controller.current_tip_pose()[0]))
                    rcm_error_mm = 1000 * float(np.linalg.norm(controller.axis_error_vector()))
                    finish = time.perf_counter()
                    # Skip missed slots; never replay a burst of stale commands.
                    deadline += period
                    missed = 0
                    if finish >= deadline:
                        missed = int((finish - deadline) // period) + 1
                        deadline += missed * period
                    output.record(dict(
                        stamp=begin, input_stamp=snapshot[0].timestamp_s,
                        input_read_stamp=input_read_stamp,
                        omega_hz=snapshot[2], input_age_ms=1000 * (input_read_stamp - snapshot[0].timestamp_s),
                        omega_period=getattr(worker, "timing", {}),
                        omega_diagnostics=(worker.diagnostics() if hasattr(worker, "diagnostics") else None),
                        measured_position=snapshot[0].position_m.tolist(),
                        measured_rotation=snapshot[0].rotation_matrix.tolist(),
                        mapped_target=targets.requested_position.tolist(),
                        limited_target=targets.position.tolist(),
                        mapped_target_stamp=controller.mapped_target_stamp,
                        target_velocity_m_s=controller.target_velocity_m_s.tolist(),
                        target_velocity_feedforward_s=controller.target_velocity_feedforward_s,
                        target_velocity_window_s=controller.target_velocity_window_s,
                        position_softening_epsilon_m=controller.position_softening_epsilon_m,
                        rcm_correction_gain=controller.rcm_gain,
                        position_tracking_gain=controller.position_gain,
                        reference_mode=controller.reference_mode,
                        solver_state_mode=state_mode,
                        translation_drive_mode=(("virtual_target_tracking" if governor.tracking_mode == "target"
                                                 else "rate_limited_mapped_increment") if virtual_reference
                                                else "position_and_velocity_lead"),
                        virtual_reference_tracking_mode=governor.tracking_mode if governor is not None else None,
                        virtual_reference_tracking_gain_s_inv=governor.tracking_gain_s_inv if governor is not None else None,
                        virtual_reference_tracking_error_mm=(1000 * float(np.linalg.norm(
                            targets.position - reference_before)) if virtual_reference and active else None),
                        virtual_reference_lead_rad=reference_lead_rad,
                        virtual_reference_dt_s=reference_dt if governor is not None else None,
                        virtual_reference_lag_factor=governor.lag_factor if governor is not None else None,
                        virtual_reference_lag_recovery_tau_s=governor.lag_recovery_tau_s if governor is not None else None,
                        virtual_reference_step_factor=governor.step_factor if governor is not None else None,
                        virtual_reference_velocity_m_s=governor.velocity.tolist() if governor is not None else None,
                        rcm_joint_target=q_target[:6].tolist(),
                        commanded_joints=(hardware_adapter.last_physical_target.tolist()
                                          if hardware_adapter.last_physical_target is not None else None),
                        command_stamp_ros_s=getattr(hardware_adapter, "last_command_stamp_ros_s", None),
                        publish_start_stamp=publish_start_stamp, publish_end_stamp=publish_end_stamp,
                        feedback_stamp_monotonic_s=hardware_adapter.last_feedback_received,
                        actual_joints_physical=(hardware_adapter.last_physical_feedback.tolist()
                                                if getattr(hardware_adapter, "last_physical_feedback", None)
                                                is not None else None),
                        solver_ran=solver_ran, solver_input_q=solver_input_q,
                        solver_start_stamp=solver_start_stamp, solver_end_stamp=solver_end_stamp,
                        solver_output_q=solver_output_q, solver_success=solver_success,
                        solver_target_position=solver_target_position,
                        reference_before_m=reference_before.tolist() if debug else None,
                        rcm_error_before_mm=1000 * rcm_error_before,
                        rcm_point_world_m=controller.rcm_point.tolist() if debug else None,
                        feedback_age_ms=(1000 * (time.monotonic() - hardware_adapter.last_feedback_received)
                                         if hardware_adapter.last_feedback_received is not None else None),
                        actual_joints=controller.read_q()[:6].tolist(),
                        virtual_model_joints=controller.read_q()[6:].tolist(),
                        virtual_joint_target=q_target[6:].tolist(),
                        line_ads=(line_ads.last_write if line_ads is not None else None),
                        line_ads_status=(line_ads.diagnostics() if line_ads is not None else None),
                        line_command_sequence=line_command_sequence,
                        line_enqueue_ms=line_enqueue_ms, aubo_publish_ms=aubo_publish_ms,
                        reference_step_m=controller.maximum_reference_step_m,
                        feedback_sequence=getattr(hardware_adapter, "_last_applied_feedback_sequence", None),
                        active=bool(active), feedback_updated=feedback_updated, feedback_ms=feedback_ms,
                        stationary_hold=holding,
                        translation_stop_latched=bool(getattr(targets, "translation_stop_latched", False)),
                        translation_master_step_mm=(1000 * getattr(targets, "last_master_step_m", 0.0)),
                        translation_quiet_ms=(getattr(targets, "last_diagnostics", {}).get(
                            "translation_quiet_ms") if getattr(targets, "last_diagnostics", None) else None),
                        master_target_ramp_enabled=bool(np.isfinite(targets.config["translation_step_m"])),
                        mapping_ms=mapping_ms, mapping_cpu_ms=mapping_cpu_ms,
                        target_backlog_mm=target_backlog_mm, tracking_error_mm=tracking_error_mm,
                        rcm_error_mm=rcm_error_mm, solve_ms=solve_ms, publish_ms=publish_ms,
                        work_ms=1000 * (finish - begin), missed_deadlines=missed,
                        **(getattr(controller, "hardware_limit_status", {}) if active else
                           dict(target_lead_scale=getattr(controller, "hardware_target_lead_scale", 1.0)))))
            except Exception as exc:
                failure = str(exc)
                now = time.monotonic()
                failure_context = dict(stage=stage, stage_ms=1000 * (now - stage_started),
                                       cycle_elapsed_ms=1000 * (now - cycle_started),
                                       completed_stage_ms=dict(cycle_timings))
                try:
                    diagnostic = getattr(hardware_adapter, "feedback_diagnostics", None)
                    if diagnostic is not None:
                        failure_context["feedback"] = diagnostic()
                    failure_context["driver_timing_latest"] = getattr(output, "driver_timing", None)
                    failure_context["omega"] = worker.diagnostics() if hasattr(worker, "diagnostics") else None
                    failure_context["line_ads"] = line_ads.diagnostics() if line_ads is not None else None
                except Exception as diagnostic_error:
                    failure_context["diagnostic_error"] = str(diagnostic_error)
                # Ask the driver to stop BEFORE waiting for the OMEGA worker's
                # SDK cleanup/join. Its independent watchdog remains enabled.
                if line_ads is not None:
                    line_ads.stop()
                hardware_adapter.close(fault_reason=failure)
                adapter_closed = True
                raise
            finally:
                # Discard pending line work before OMEGA SDK cleanup/join,
                # including normal viewer quit and ROS shutdown.
                if line_ads is not None:
                    line_ads.stop()
                if not adapter_closed:
                    hardware_adapter.close()
                    adapter_closed = True
    except Exception as exc:
        failure = str(exc)
        raise
    finally:
        if line_ads is not None:
            line_ads.stop()
        if not adapter_closed:
            if failure is not None:
                hardware_adapter.close(fault_reason=failure)
            else:
                hardware_adapter.close()
        output.close()
        if line_ads is not None:
            try:
                line_ads.close()
            except Exception as close_error:
                ros.logerr("line ADS退出未确认：%s", close_error)
                if failure is None:
                    raise
        if failure is not None:
            ros.logerr("RCM 控制已退出并请求关闭 Servo（非物理停止确认）：%s；诊断=%s",
                         failure, json.dumps(failure_context, ensure_ascii=False, default=str))
