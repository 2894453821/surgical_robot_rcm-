"""Single OMEGA7 acquisition and six-dimensional RCM target mapping."""

from pathlib import Path
from dataclasses import replace
import sys
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "aubo-dual-arm-sim"))
from input_devices.omega7_reader import Omega7Reader, Omega7Error, DEFAULT_SDK_ROOT
from teleoperation.pose_mapper import GripperClutch, IncrementalPoseMapper


class SingleOmegaWorker:
    """Own the SDK connection and refresh gravity compensation in one thread.

    Invalid data or lost consumer heartbeat ends force output. No automatic
    reconnection or motor re-enable occurs after a fault.
    """

    def __init__(self, config, sdk_root=DEFAULT_SDK_ROOT, reader_factory=Omega7Reader):
        self.config, self.sdk_root, self.reader_factory = config, sdk_root, reader_factory
        self.stop_event, self.ready = threading.Event(), threading.Event()
        self.lock = threading.Lock()
        self.snapshot = None
        self.timing = {}
        self.error = None
        self.info = {}
        self.thread = None
        self.heartbeat = time.perf_counter()
        self._stage = ("startup", time.perf_counter())
        self._call_ms = {}

    def _timed_call(self, stage, function):
        begin = time.perf_counter()
        self._stage = (stage, begin)
        try:
            return function()
        finally:
            self._call_ms = dict(self._call_ms, **{
                stage: 1000 * (time.perf_counter() - begin)})

    def diagnostics(self):
        stage, started = self._stage
        now = time.perf_counter()
        with self.lock:
            snapshot = self.snapshot
        return dict(stage=stage, stage_elapsed_ms=1000*(now-started),
                    last_call_ms=dict(self._call_ms),
                    sample_age_ms=1000*(now-snapshot[0].timestamp_s) if snapshot else None,
                    publication_age_ms=1000*(now-snapshot[1]) if snapshot else None,
                    error=str(self.error) if self.error else None)

    def latest(self):
        with self.lock:
            self.heartbeat = time.perf_counter()
            return self.snapshot

    def _consumer_age(self, now):
        with self.lock:
            return now - self.heartbeat

    def _publish_snapshot(self, snapshot):
        with self.lock:
            self.snapshot = snapshot

    def _run(self):
        reader = None
        try:
            reader = self.reader_factory(self.sdk_root, self.config["device_index"])
            reader.open()
            serial = reader.serial_number()
            name = reader.system_name()
            if "omega.7" not in name.lower() or not reader.has_gripper():
                raise Omega7Error(f"所选设备不是OMEGA7: {name}")
            if self.config.get("expected_serial") is not None and serial != self.config["expected_serial"]:
                raise Omega7Error(f"设备序列号不符: {serial}")
            sample = reader.read()
            if not sample.valid:
                raise Omega7Error(sample.error_message)
            status = reader.status()
            if status[3] or not status[12]:
                raise Omega7Error("主手或手腕尚未完成初始化，请按厂家要求手动初始化后重启。")
            if not status[0] or status[9]:
                raise Omega7Error(f"主手未上电或报告设备错误: {status}")
            if self.config["gravity_compensation"]:
                reader.enable_gravity_compensation()
            self.info = {"name": name, "serial": serial}
            with self.lock:
                self.heartbeat = time.perf_counter()
            self.ready.set()
            period = 1 / self.config["sample_rate_hz"]
            next_read = rate_start = time.perf_counter()
            count, rate = 0, 0.0
            previous_read = None
            dt_count, dt_mean, dt_m2 = 0, 0.0, 0.0
            dt_min, dt_max = float("inf"), 0.0
            while not self.stop_event.is_set():
                now = time.perf_counter()
                age = self._consumer_age(now)
                if self.stop_event.is_set():
                    break
                if age > self.config["consumer_timeout_s"]:
                    raise Omega7Error("仿真心跳超时，关闭主手力输出")
                sample = self._timed_call("read_pose_gripper", reader.read)
                if not sample.valid:
                    raise Omega7Error(sample.error_message)
                # Never apply a force after an invalid read.
                if self.config["gravity_compensation"]:
                    self._timed_call("gravity_compensation", reader.update_gravity_compensation)
                count += 1
                arrival = time.perf_counter()
                if previous_read is not None:
                    dt = 1000 * (arrival - previous_read)
                    dt_count += 1
                    delta = dt - dt_mean
                    dt_mean += delta / dt_count
                    dt_m2 += delta * (dt - dt_mean)
                    dt_min, dt_max = min(dt_min, dt), max(dt_max, dt)
                previous_read = arrival
                if arrival - rate_start >= 0.25:
                    rate = count / (arrival - rate_start)
                    count, rate_start = 0, arrival
                    if dt_count:
                        self.timing = dict(mean_ms=dt_mean, min_ms=dt_min,
                                           max_ms=dt_max, std_ms=(dt_m2 / dt_count) ** .5)
                    dt_count, dt_mean, dt_m2 = 0, 0.0, 0.0
                    dt_min, dt_max = float("inf"), 0.0
                    status = self._timed_call("status", reader.status)
                    if self.config["gravity_compensation"] and (not status[5] or not status[10]):
                        raise Omega7Error(f"主手力输出/重力补偿已停止，状态: {status}")
                self._publish_snapshot((sample, arrival, rate, tuple(status)))
                next_read += period
                if arrival - next_read > 5 * period:
                    next_read = arrival + period
                self._stage = ("wait", time.perf_counter())
                self.stop_event.wait(max(0, next_read - time.perf_counter()))
        except BaseException as error:
            self.error = error
        finally:
            if reader is not None:
                try:
                    self._stage = ("close", time.perf_counter())
                    reader.close()
                except BaseException as error:
                    self.error = self.error or error
            self.ready.set()

    def __enter__(self):
        self.thread = threading.Thread(target=self._run, name="omega7-gravity-loop", daemon=False)
        self.thread.start()
        if not self.ready.wait(10):
            self.__exit__(None, None, None)
            raise Omega7Error("等待OMEGA7启动超时")
        if self.error:
            self.__exit__(None, None, None)
            raise Omega7Error(str(self.error)) from self.error
        return self

    def __exit__(self, *args):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(5)
            if self.thread.is_alive():
                raise Omega7Error("主手线程未退出，无法确认关闭力输出")
        if self.error is not None and (not args or args[0] is None):
            raise Omega7Error(str(self.error)) from self.error


class ForwardPoseMapper(IncrementalPoseMapper):
    """Independent device-X gain/range; preserve the transverse disk."""

    def __init__(self, config):
        super().__init__(config["position_scale"], config["orientation_scale"],
                         np.asarray(config["axis_alignment"]),
                         config["max_target_translation_m"],
                         np.deg2rad(config["max_target_rotation_deg"]))
        self.forward_scale = float(config["forward_position_scale"])
        self.forward_range = float(config["max_forward_translation_m"])
        self.forward_direction = float(config.get("forward_direction", 1.0))
        if self.forward_direction not in (-1.0, 1.0):
            raise ValueError("Forward direction must be +1 or -1")
        if (not np.isfinite([self.forward_scale, self.forward_range]).all()
                or min(self.forward_scale, self.forward_range) <= 0):
            raise ValueError("Forward translation scale/range must be finite and positive")

    def limit_translation(self, world_delta):
        local = self.axis_alignment.T @ world_delta
        local[0] = np.clip(local[0], -self.forward_range, self.forward_range)
        transverse = np.linalg.norm(local[1:])
        if transverse > self.max_translation_m:
            local[1:] *= self.max_translation_m / transverse
        return self.axis_alignment @ local

    def update(self, sample, target_position_m, target_rotation_matrix, clutch_pressed):
        mapped = super().update(sample, target_position_m, target_rotation_matrix, clutch_pressed)
        if mapped is None or mapped.just_engaged:
            return mapped
        local = (sample.position_m - self._master_position_anchor).copy()
        local *= np.array([self.forward_direction * self.forward_scale,
                           self.position_scale, self.position_scale])
        world = self.axis_alignment @ local
        limited = self.limit_translation(world)
        return replace(mapped, position_m=self._target_position_anchor + limited,
                       translation_limited=bool(np.linalg.norm(world-limited) > 1e-12))


class OmegaTargets:
    """Clutch-relative mapping with global bounds and pose rate limits."""

    def __init__(self, config, position, rotation):
        self.config = config
        self.origin, self.initial_rotation = position.copy(), rotation.copy()
        self.position, self.rotation = position.copy(), rotation.copy()
        self.requested_position, self.requested_rotation = position.copy(), rotation.copy()
        self.mapper = IncrementalPoseMapper(
            config["position_scale"], config["orientation_scale"],
            np.asarray(config["axis_alignment"]), config["max_target_translation_m"],
            np.deg2rad(config["max_target_rotation_deg"]),
        )
        if "forward_position_scale" in config or "max_forward_translation_m" in config:
            self.mapper = ForwardPoseMapper(config)
        self.clutch = GripperClutch(config["engage_travel_m"], config["release_travel_m"])
        self.engaged = False
        self.need_release = True
        self.rotation_only = bool(config.get("rotation_only", False))
        self.rotation_position = position.copy()
        self.master_rotation = None
        self.integrated_rotation = rotation.copy()
        self.alignment = np.asarray(config["axis_alignment"], dtype=float)
        self.translation_input, self.rotation_input = np.zeros(3), np.zeros(3)
        self.previous_translation_step = np.zeros(3)
        self.last_master_position = None
        self.last_master_step_m = 0.0
        self.translation_quiet_since = None
        self.translation_stop_latched = False
        self.translation_stop_enabled = config.get("translation_stop_enabled", True)
        if type(self.translation_stop_enabled) is not bool:
            raise ValueError("translation_stop_enabled must be boolean")
        self.diagnostics_enabled = False
        self.last_diagnostics = {}
        self.translation_filter_tau = float(config.get("master_translation_filter_tau_s", 0.0))
        if not np.isfinite(self.translation_filter_tau) or self.translation_filter_tau < 0:
            raise ValueError("master_translation_filter_tau_s must be finite and nonnegative")
        self.filtered_request = None
        self.filter_stamp = None

    def hold(self, position, rotation):
        self.filtered_request = None
        self.filter_stamp = None
        self.position, self.rotation = position.copy(), rotation.copy()
        self.requested_position, self.requested_rotation = position.copy(), rotation.copy()
        self.mapper.release()
        self.master_rotation = None
        self.integrated_rotation = rotation.copy()
        self.engaged = False
        self.translation_input.fill(0)
        self.rotation_input.fill(0)
        self.previous_translation_step.fill(0)
        self.last_master_position = None
        self.last_master_step_m = 0.0
        self.translation_quiet_since = None
        self.translation_stop_latched = False

    def update(self, sample, actual_position, actual_rotation, paused=False):
        if self.diagnostics_enabled:
            self.last_diagnostics = {}
        if not sample.valid:
            self.need_release = True
            self.hold(actual_position, actual_rotation)
            return False
        pressed = (self.clutch.update(sample.gripper_gap_m)
                   if self.config["clutch_source"] == "gripper" else sample.button_pressed)
        if paused:
            self.need_release = True
        if not pressed and not paused:
            self.need_release = False
        if paused or self.need_release or not pressed:
            if self.engaged:
                self.hold(actual_position, actual_rotation)
            return False
        mapped = self.mapper.update(sample, actual_position, actual_rotation, True)
        self.engaged = True
        if mapped.just_engaged:
            self.rotation_position = actual_position.copy()
            self.master_rotation = sample.rotation_matrix.copy()
            self.integrated_rotation = actual_rotation.copy()
            self.last_master_position = sample.position_m.copy()
            self.translation_quiet_since = time.monotonic()
            self.translation_stop_latched = False
        master_step = (float(np.linalg.norm(sample.position_m - self.last_master_position))
                       if self.last_master_position is not None else 0.0)
        self.last_master_position = sample.position_m.copy()
        self.last_master_step_m = master_step
        stop_step = float(self.config.get("translation_stop_step_m", 0.00025))
        resume_step = float(self.config.get("translation_resume_step_m", 0.0005))
        stop_stable_s = float(self.config.get("translation_stop_stable_s", 0.08))
        if not self.translation_stop_enabled:
            # Continuous teleoperation must not classify slow deliberate motion
            # as rest, then release accumulated clutch-relative displacement.
            self.translation_stop_latched = False
            self.translation_quiet_since = None
        elif not self.rotation_only:
            if master_step > resume_step:
                self.translation_stop_latched = False
                self.translation_quiet_since = time.monotonic()
            elif master_step <= stop_step:
                if self.translation_quiet_since is None:
                    self.translation_quiet_since = time.monotonic()
                if time.monotonic() - self.translation_quiet_since >= stop_stable_s:
                    self.translation_stop_latched = True
            else:
                self.translation_quiet_since = time.monotonic()
        delta = (self.rotation_position if self.rotation_only else mapped.position_m) - self.origin
        length = np.linalg.norm(delta)
        if isinstance(self.mapper, ForwardPoseMapper):
            delta = self.mapper.limit_translation(delta)
        elif length > self.config["max_target_translation_m"]:
            delta *= self.config["max_target_translation_m"] / length
        requested = self.origin + delta
        if self.translation_filter_tau > 0:
            # Filter the absolute mapped request before the existing slew limits.
            # Source time prevents a repeated sample from advancing the filter.
            if mapped.just_engaged or self.filtered_request is None:
                self.filtered_request = requested.copy()
                self.filter_stamp = sample.timestamp_s
            elif sample.timestamp_s > self.filter_stamp:
                dt = sample.timestamp_s - self.filter_stamp
                alpha = -np.expm1(-dt / self.translation_filter_tau)
                self.filtered_request += alpha * (requested - self.filtered_request)
                self.filter_stamp = sample.timestamp_s
            requested = self.filtered_request.copy()
        if self.translation_stop_latched:
            requested = self.requested_position.copy()
        # Integrate adjacent measured rotations: using a principal logarithm
        # of the entire clutch-relative rotation flips sign at +/-180 degrees.
        delta_master = sample.rotation_matrix @ self.master_rotation.T
        world_delta = self.alignment @ delta_master @ self.alignment.T
        increment = Rotation.from_matrix(world_delta).as_rotvec() * self.config["orientation_scale"]
        self.master_rotation = sample.rotation_matrix.copy()
        self.integrated_rotation = Rotation.from_rotvec(increment).as_matrix() @ self.integrated_rotation
        angular = Rotation.from_matrix(self.integrated_rotation @ self.initial_rotation.T).as_rotvec()
        angle = np.linalg.norm(angular)
        limit = np.deg2rad(self.config["max_target_rotation_deg"])
        if angle > limit:
            angular *= limit / angle
        requested_rotation = Rotation.from_rotvec(angular).as_matrix() @ self.initial_rotation
        # Anti-windup: after saturation, reversing the wrist responds at once.
        self.integrated_rotation = requested_rotation.copy()
        self.translation_input = requested - self.requested_position
        self.rotation_input = Rotation.from_matrix(requested_rotation @ self.requested_rotation.T).as_rotvec()
        self.requested_position, self.requested_rotation = requested, requested_rotation
        step = requested - self.position
        distance = np.linalg.norm(step)
        if distance > self.config["translation_step_m"]:
            step *= self.config["translation_step_m"] / distance
        acceleration_step = float(self.config.get("translation_acceleration_step_m", float("inf")))
        acceleration_delta = step - self.previous_translation_step
        acceleration_distance = np.linalg.norm(acceleration_delta)
        # Use the same bounded transition for acceleration, braking and reversal.
        # A forced neutral sample both interrupted tracking and bypassed this bound.
        if acceleration_distance > acceleration_step:
            step = self.previous_translation_step + acceleration_delta * (
                acceleration_step / acceleration_distance)
        self.previous_translation_step = step.copy()
        self.position += step
        if self.diagnostics_enabled:
            self.last_diagnostics = {
                "requested_step_mm": float(np.linalg.norm(self.translation_input) * 1000),
                "target_step_mm": float(np.linalg.norm(step) * 1000),
                "translation_limit_factor": float(min(1., self.config["translation_step_m"] / distance)) if distance else 1.,
                "acceleration_limit_factor": float(min(1., acceleration_step / acceleration_distance)) if acceleration_distance else 1.,
                "target_backlog_mm": float(np.linalg.norm(requested - self.position) * 1000),
                "target_position_m": self.position.copy(),
                "requested_position_m": requested.copy(),
                "translation_stop_latched": bool(self.translation_stop_latched),
                "translation_master_step_mm": master_step * 1000,
                "translation_quiet_ms": (1000 * (time.monotonic() - self.translation_quiet_since)
                                          if self.translation_quiet_since is not None else None),
            }
        rot_step = Rotation.from_matrix(requested_rotation @ self.rotation.T).as_rotvec()
        rot_length = np.linalg.norm(rot_step)
        if rot_length > np.deg2rad(self.config["rotation_step_deg"]):
            rot_step *= np.deg2rad(self.config["rotation_step_deg"]) / rot_length
        self.rotation = Rotation.from_rotvec(rot_step).as_matrix() @ self.rotation
        return True
