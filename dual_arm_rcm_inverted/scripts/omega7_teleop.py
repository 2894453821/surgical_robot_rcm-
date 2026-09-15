"""Single OMEGA7 acquisition and six-dimensional RCM target mapping."""

from pathlib import Path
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
        self.error = None
        self.info = {}
        self.thread = None
        self.heartbeat = time.perf_counter()

    def latest(self):
        with self.lock:
            self.heartbeat = time.perf_counter()
            return self.snapshot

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
            while not self.stop_event.is_set():
                now = time.perf_counter()
                with self.lock:
                    age = now - self.heartbeat
                if age > self.config["consumer_timeout_s"]:
                    raise Omega7Error("仿真心跳超时，关闭主手力输出")
                sample = reader.read()
                if not sample.valid:
                    raise Omega7Error(sample.error_message)
                # Never apply a force after an invalid read.
                if self.config["gravity_compensation"]:
                    reader.update_gravity_compensation()
                count += 1
                arrival = time.perf_counter()
                if arrival - rate_start >= 0.25:
                    rate = count / (arrival - rate_start)
                    count, rate_start = 0, arrival
                    status = reader.status()
                    if self.config["gravity_compensation"] and (not status[5] or not status[10]):
                        raise Omega7Error(f"主手力输出/重力补偿已停止，状态: {status}")
                with self.lock:
                    self.snapshot = (sample, arrival, rate, tuple(status))
                next_read += period
                if arrival - next_read > 5 * period:
                    next_read = arrival + period
                self.stop_event.wait(max(0, next_read - time.perf_counter()))
        except BaseException as error:
            self.error = error
        finally:
            if reader is not None:
                try:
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
        self.clutch = GripperClutch(config["engage_travel_m"], config["release_travel_m"])
        self.engaged = False
        self.need_release = True
        self.rotation_only = bool(config.get("rotation_only", False))
        self.rotation_position = position.copy()
        self.master_rotation = None
        self.integrated_rotation = rotation.copy()
        self.alignment = np.asarray(config["axis_alignment"], dtype=float)
        self.translation_input, self.rotation_input = np.zeros(3), np.zeros(3)
        self.diagnostics_enabled = False
        self.last_diagnostics = {}

    def hold(self, position, rotation):
        self.position, self.rotation = position.copy(), rotation.copy()
        self.requested_position, self.requested_rotation = position.copy(), rotation.copy()
        self.mapper.release()
        self.master_rotation = None
        self.integrated_rotation = rotation.copy()
        self.engaged = False
        self.translation_input.fill(0)
        self.rotation_input.fill(0)

    def translation_target(self, sample, mapped):
        return mapped.position_m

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
        translation_target = self.translation_target(sample, mapped)
        delta = (self.rotation_position if self.rotation_only else translation_target) - self.origin
        length = np.linalg.norm(delta)
        if length > self.config["max_target_translation_m"]:
            delta *= self.config["max_target_translation_m"] / length
        requested = self.origin + delta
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
        self.position += step
        if self.diagnostics_enabled:
            self.last_diagnostics = {
                "requested_step_mm": float(np.linalg.norm(self.translation_input) * 1000),
                "target_step_mm": float(np.linalg.norm(step) * 1000),
                "translation_limit_factor": float(min(1., self.config["translation_step_m"] / distance)) if distance else 1.,
                "target_backlog_mm": float(np.linalg.norm(requested - self.position) * 1000),
                "target_position_m": self.position.copy(),
                "requested_position_m": requested.copy(),
            }
        rot_step = Rotation.from_matrix(requested_rotation @ self.rotation.T).as_rotvec()
        rot_length = np.linalg.norm(rot_step)
        if rot_length > np.deg2rad(self.config["rotation_step_deg"]):
            rot_step *= np.deg2rad(self.config["rotation_step_deg"]) / rot_length
        self.rotation = Rotation.from_rotvec(rot_step).as_matrix() @ self.rotation
        return True
