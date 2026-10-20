#!/usr/bin/env python3
"""Gate the right-arm RCM hardware path with measured AUBO joint pose."""

from __future__ import annotations

import sys
import json
import threading
import time
from contextlib import nullcontext
from pathlib import Path
from typing import Optional, Tuple

import numpy as np
import surgical_rcm_runtime as ros
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT / "scripts"))
from pose_gate import PoseGate, wrapped_joint_error


class JointStateBuffer:
    def __init__(self, expected_names) -> None:
        self.expected_names = tuple(expected_names)
        self._lock = threading.Lock()
        self._sequence = 0
        self._last_source_stamp = None
        self._last_transport_sequence = None
        self._last_callback = None
        self._rejected_age_count = 0
        self._sample: Optional[Tuple[np.ndarray, float, int]] = None

    def callback(self, message: JointState) -> None:
        received_at = time.monotonic()
        received_ros = ros.stamp_seconds(ros.now())
        if len(message.name) != len(message.position):
            ros.logwarn_throttle(2.0, "AUBO JointState name/position 长度不一致")
            return
        positions = dict(zip(message.name, message.position))
        missing = [name for name in self.expected_names if name not in positions]
        if missing:
            ros.logwarn_throttle(2.0, "AUBO JointState 缺少关节: %s", missing)
            return
        values = np.asarray([positions[name] for name in self.expected_names], dtype=float)
        if not np.isfinite(values).all():
            ros.logwarn_throttle(2.0, "AUBO JointState 含非有限数值")
            return
        source_stamp = ros.stamp_seconds(message.header.stamp)
        source_age = received_ros - source_stamp
        callback_info = dict(received_at=received_at, source_age_ms=source_age * 1000,
                             source_sequence=self._sequence + 1, accepted=False)
        if source_stamp <= 0 or not np.isfinite(source_age) or not 0 <= source_age <= 0.100:
            with self._lock:
                self._last_callback = callback_info
                self._rejected_age_count += 1
            ros.logwarn_throttle(2.0, "AUBO JointState 源时间戳陈旧或无效")
            return
        with self._lock:
            self._last_callback = callback_info
            if self._last_source_stamp is not None and source_stamp <= self._last_source_stamp:
                return
            # ROS 2 Header has no seq. Strictly increasing source stamps
            # reject duplicate and reordered feedback without refreshing age.
            self._last_source_stamp = source_stamp
            self._sequence += 1
            # Parsing or lock contention must not make an old source frame fresh.
            self._sample = values, received_at - source_age, self._sequence
            callback_info["accepted"] = True

    def diagnostics(self):
        with self._lock:
            now = time.monotonic()
            callback = dict(self._last_callback) if self._last_callback else None
            if callback is not None:
                callback["callback_age_ms"] = 1000 * (now - callback.pop("received_at"))
            return dict(latest_callback=callback, rejected_age_count=self._rejected_age_count,
                        accepted_sequence=self._sequence,
                        accepted_source_age_ms=(1000 * (now - self._sample[1])
                                                if self._sample else None))

    def latest(self) -> Optional[Tuple[np.ndarray, float, int]]:
        with self._lock:
            if self._sample is None:
                return None
            values, received_at, sequence = self._sample
            return values.copy(), received_at, sequence


class AuboRcmHardwareAdapter:
    """Feed measured right-arm joints into MuJoCo and publish six-axis targets."""

    def __init__(self, state_buffer, panel, feedback_joint_names,
                 model_joint_names, state_timeout_s) -> None:
        self.state_buffer = state_buffer
        self.panel = panel
        self.feedback_joint_names = tuple(feedback_joint_names)
        self.model_joint_names = tuple(model_joint_names)
        self.state_timeout_s = float(state_timeout_s)
        self.command_publisher = ros.Publisher(
            "/aubo_i5/joint_target_command", JointState, queue_size=1)
        self.pose_command_publisher = ros.Publisher(
            "/aubo_i5/pose_return_target", JointState, queue_size=1)
        self.control_publisher = ros.Publisher(
            "/aubo_i5/control_command", String, queue_size=1)
        self._lock = threading.Lock()
        self._control_status = ""
        self._started = False
        self._mode = None
        self._closed = False
        self._last_applied_feedback_sequence = -1
        self._frozen_mapping = None
        self._source_check = (0.0, "尚未检查命令源")
        self._source_timer = None
        self._pose_stream = None
        self.last_physical_target = None
        self.last_physical_feedback = None
        self.last_command_stamp_ros_s = None
        self.last_feedback_received = None
        self._status_subscriber = ros.Subscriber(
            "/aubo_i5/control_status", String,
            self._control_status_callback, queue_size=1)

    def _control_status_callback(self, message: String) -> None:
        with self._lock:
            self._control_status = message.data

    def _status(self) -> str:
        with self._lock:
            return self._control_status

    def start(self, model, data, controller, startup_poll=None) -> None:
        if controller.side != "right":
            raise RuntimeError("真机迁移入口只允许控制右臂")
        self.sync_feedback(controller.model, controller.data, controller, kinematic=True)
        del model, data
        sample = self.state_buffer.latest()
        if sample is None:
            raise RuntimeError("没有 AUBO 右臂关节反馈")
        self._start_mode(
            "enable_rcm_control", "ACTIVE|rcm_six_axis_unlimited",
            sample[0], "RCM ServoJ", startup_poll=startup_poll)
        ros.logwarn("AUBO 右臂六轴无限制 RCM ServoJ 已启用")

    def start_pose_return(self, physical_target) -> None:
        sample = self.state_buffer.latest()
        if sample is None:
            raise RuntimeError("没有 AUBO 右臂关节反馈")
        positions, received_at, _ = sample
        age = time.monotonic() - received_at
        if age > self.state_timeout_s:
            raise RuntimeError(f"AUBO 右臂关节反馈超时 {age:.3f} s")
        self._start_mode(
            "enable_pose_return", "ACTIVE|pose_return_slow",
            physical_target, "慢速自动回位")
        ros.logwarn("AUBO 右臂慢速自动回位已启用")

    def _start_mode(self, command, expected_status,
                    initial_physical_positions, description, startup_poll=None) -> None:
        def wait_for_startup(duration):
            if startup_poll is None:
                ros.sleep(duration)
                return
            end = time.monotonic() + duration
            while not ros.is_shutdown():
                startup_poll()
                remaining = end - time.monotonic()
                if remaining <= 0:
                    return
                ros.sleep(min(.01, remaining))

        if self._started:
            raise RuntimeError(f"AUBO {self._mode} 已经启用")
        self._check_sources()
        self._assert_sources()
        if self._source_timer is None:
            self._source_timer = ros.Timer(ros.Duration(1.0), self._check_sources)
        with self._lock:
            self._control_status = ""
        self._mode = description
        wait_for_startup(0.2)
        if command == "enable_pose_return":
            from pose_return_stream import PoseReturnStream
            goal = np.asarray(initial_physical_positions, dtype=float).copy()
            self._pose_stream = PoseReturnStream(
                lambda: self.publish_physical_target(goal), self._pose_stream_guard,
                on_error=lambda: self.control_publisher.publish("fault_rcm_control"))
            self._pose_stream.start()
        deadline = time.monotonic() + 3.0
        while not ros.is_shutdown() and time.monotonic() < deadline:
            if startup_poll is not None:
                startup_poll()
            # Publish on the mode's own mailbox before asking its worker to
            # enter. Pose return receives the final goal; its driver starts
            # the speed-limited trajectory from measured q.
            if command == "enable_pose_return":
                self.refresh_pose_return_lease()
            else:
                self.publish_physical_target(initial_physical_positions)
            self.control_publisher.publish(command)
            status = self._status()
            if status.startswith(expected_status):
                self._started = True
                self._mode = description
                return
            if status.startswith(("ERROR", "FAULT", "REJECTED")):
                raise RuntimeError(f"AUBO 拒绝进入{description}: {status}")
            wait_for_startup(0.05)
        raise RuntimeError(f"等待 AUBO {description}使能确认超时")

    def _pose_stream_guard(self):
        self._assert_sources()
        sample = self.state_buffer.latest()
        if sample is None or time.monotonic() - sample[1] > .1:
            raise RuntimeError("自动回位反馈超时")
        status = self._status()
        if status.startswith(("FAULT", "ERROR", "REJECTED")):
            raise RuntimeError(status)
        return not self._closed and not status.startswith("INACTIVE|pose_return_complete")

    def refresh_pose_return_lease(self):
        if self._pose_stream is not None:
            self._pose_stream.touch()

    def _stop_pose_stream(self):
        stream = getattr(self, "_pose_stream", None)
        if stream is not None:
            stream.stop()
            self._pose_stream = None

    def _check_sources(self, event=None):
        # DDS graph inspection must never run inside the 100 Hz loop. This runs before enable
        # and then on a timer; stale or conflicting graph results fail closed.
        try:
            ros.assert_command_sources((
                "/aubo_i5/joint_target_command", "/aubo_i5/control_command",
                "/aubo_i5/pose_return_target"))
            error = ""
        except Exception as exc:
            error = str(exc)
        self._source_check = (time.monotonic(), error)

    def _assert_sources(self):
        checked, error = self._source_check
        if error or time.monotonic() - checked > 3.0:
            raise RuntimeError("AUBO 控制源检查失败: " + (error or "ROS graph 检查超时"))

    def freeze_mapping(self):
        self._frozen_mapping = (
            np.asarray([v.get() for v in self.panel.sign_vars], dtype=float),
            np.deg2rad([v.get() for v in self.panel.offset_vars]))

    def feedback_diagnostics(self):
        return dict(applied_sequence=self._last_applied_feedback_sequence,
                    applied_feedback_age_ms=(1000 * (time.monotonic() - self.last_feedback_received)
                                             if self.last_feedback_received is not None else None),
                    receiver=self.state_buffer.diagnostics(), control_status=self._status())

    def sync_feedback(self, model, data, controller, kinematic=False) -> bool:
        if self._started:
            self._assert_sources()
        sample = self.state_buffer.latest()
        if sample is None:
            raise RuntimeError("没有 AUBO 右臂关节反馈")
        positions, received_at, sequence = sample
        self.last_feedback_received = received_at
        age = time.monotonic() - received_at
        if age > self.state_timeout_s:
            raise RuntimeError(f"AUBO 右臂关节反馈超时 {age:.3f} s")
        status = self._status()
        if self._started and status.startswith(("ERROR", "FAULT", "INACTIVE")):
            raise RuntimeError(f"AUBO RCM ServoJ 已退出: {status}")
        # Consume each measured frame once. Hardware uses kinematics only;
        # duplicate frames must not advance a predicted arm state.
        if sequence == self._last_applied_feedback_sequence:
            return False

        self.last_physical_feedback = positions.copy()
        if self._frozen_mapping is None:
            mapped = self.panel.mapping(positions)
        else:
            signs, offsets = self._frozen_mapping
            mapped = signs * positions + offsets
        if kinematic:
            from hardware_rcm_runtime import forward_kinematics
            data.qpos[controller.qpos_addresses[:6]] = mapped
            data.qvel[controller.dof_addresses[:6]] = 0.0
            forward_kinematics(model, data)
        else:
            apply_aubo_pose(model, data, self.model_joint_names, mapped)
            controller.previous_step.fill(0.0)
        self._last_applied_feedback_sequence = sequence
        return True

    def publish_target(self, simulated_positions) -> None:
        if self._frozen_mapping is None:
            physical = self.panel.physical_from_simulated(simulated_positions)
        else:
            signs, offsets = self._frozen_mapping
            physical = signs * (simulated_positions - offsets)
        self.publish_physical_target(physical)

    def publish_physical_target(self, physical_positions) -> None:
        physical = np.asarray(physical_positions, dtype=float)
        if physical.shape != (6,) or not np.isfinite(physical).all():
            raise RuntimeError("AUBO 六轴目标无效")
        message = JointState()
        message.header.stamp = ros.now()
        message.name = list(self.feedback_joint_names)
        message.position = physical.tolist()
        publisher = (self.pose_command_publisher if self._mode == "慢速自动回位"
                     else self.command_publisher)
        publisher.publish(message)
        self.last_physical_target = physical.copy()
        self.last_command_stamp_ros_s = ros.stamp_seconds(message.header.stamp)

    def assert_active(self, expected_status) -> None:
        self._assert_sources()
        status = self._status()
        if not status.startswith(expected_status):
            raise RuntimeError(f"AUBO 六轴 ServoJ 已退出: {status}")

    def stop_pose_return(self, reason="operator_request") -> None:
        # A fixed sleep is not proof of exit. Never let the next RCM session
        # start until the owner worker has acknowledged leaving Servo mode.
        self._stop_pose_stream()
        with self._lock:
            self._control_status = ""
        self.control_publisher.publish("disable_pose_return")
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and not ros.is_shutdown():
            status = self._status()
            if status.startswith("INACTIVE"):
                break
            if status.startswith(("FAULT", "ERROR")):
                raise RuntimeError(f"自动回位退出失败：{status}")
            time.sleep(0.01)
        else:
            self.control_publisher.publish("fault_rcm_control")
            raise RuntimeError("自动回位退出未确认，禁止切入 RCM")
        self._started = False
        self._mode = None
        ros.logwarn("AUBO 右臂慢速自动回位已停止: %s", reason)

    def close(self, fault_reason=None) -> None:
        if self._closed:
            return
        self._closed = True
        if self._source_timer is not None:
            self._source_timer.shutdown()
        # Also send this when enable acknowledgement timed out: the driver may
        # have entered Servo mode even if its latched reply was not observed.
        command = ("fault_rcm_control" if fault_reason is not None else "disable_pose_return"
                   if self._mode == "慢速自动回位"
                   else "disable_rcm_control")
        # Signal stop first; never switch to RCM with a publisher still alive.
        stream = getattr(self, "_pose_stream", None)
        if stream is not None:
            stream.stop_event.set()
        self.control_publisher.publish(command)
        self._stop_pose_stream()
        # Give DDS a short opportunity to flush the stop command before
        # tearing down the subscriber and returning from the control loop.
        time.sleep(0.05)
        self._started = False
        self._mode = None
        self._status_subscriber.unregister()


def parameter_vector(name: str, count: int) -> np.ndarray:
    value = ros.get_param(name)
    array = np.asarray(value, dtype=float)
    if array.ndim == 0:
        array = np.full(count, float(array))
    if array.shape != (count,):
        raise ValueError(f"{name} 必须是标量或 {count} 个数")
    return array


def configure_core_paths(package_root: Path):
    core_root = package_root
    support_root_value = str(ros.get_param("~support_root", "")).strip()
    support_root = (Path(support_root_value).expanduser().resolve()
                    if support_root_value else
                    package_root.parent)
    required = (
        core_root / "scripts" / "run_omega7_rcm.py",
        support_root / "aubo-dual-arm-sim" / "input_devices" / "omega7_reader.py",
        support_root / "sdk-3.17.7",
    )
    missing = [str(path) for path in required if not path.exists()]
    if missing:
        raise RuntimeError("RCM 依赖缺失: " + ", ".join(missing))
    sys.path.insert(0, str(support_root / "aubo-dual-arm-sim"))
    sys.path.insert(0, str(core_root / "scripts"))
    return core_root, support_root


def materialize_model(core_root: Path, support_root: Path) -> Path:
    """Return the ordinary-installation MJCF kept in this source tree."""
    del support_root
    source = core_root / "models" / "dual_i5h_with_surgical_end_effectors.xml"
    if not source.exists():
        raise RuntimeError(f"双臂 RCM 模型不存在: {source}")
    return source


def apply_aubo_pose(model, data, model_joint_names, positions, kinematic=False) -> None:
    import mujoco

    for name, value in zip(model_joint_names, positions):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0:
            raise RuntimeError(f"MuJoCo 模型缺少关节 {name}")
        data.qpos[model.jnt_qposadr[joint_id]] = value
        data.qvel[model.jnt_dofadr[joint_id]] = 0.0
        actuator_name = (name.replace("left_j", "left_act_j")
                         .replace("right_j", "right_act_j"))
        actuator_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name)
        if actuator_id >= 0:
            data.ctrl[actuator_id] = value
    if kinematic:
        from hardware_rcm_runtime import forward_kinematics
        forward_kinematics(model, data)
    else:
        mujoco.mj_forward(model, data)


def apply_joint_target(model, data, joint_name: str,
                       actuator_name: str, value: float) -> None:
    import mujoco

    joint_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    actuator_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name)
    if joint_id < 0 or actuator_id < 0:
        raise RuntimeError(
            f"MuJoCo 模型缺少关节/执行器: {joint_name}/{actuator_name}")
    data.qpos[model.jnt_qposadr[joint_id]] = value
    data.ctrl[actuator_id] = value
    mujoco.mj_forward(model, data)


def rcm_axis_error(model, data, left_config) -> float:
    import mujoco

    bottom_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_SITE, left_config["shaft_bottom_site"])
    top_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_SITE, left_config["shaft_top_site"])
    bottom = data.site_xpos[bottom_id].copy()
    segment = data.site_xpos[top_id] - bottom
    norm = float(np.linalg.norm(segment))
    if norm <= 1e-12:
        return float("inf")
    unit = segment / norm
    rcm_point = np.asarray(left_config["point_world_m"], dtype=float)
    offset = rcm_point - bottom
    return float(np.linalg.norm(offset - unit * np.dot(offset, unit)))


def shaft_reference_point(model, data, left_config):
    import mujoco

    bottom_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_SITE, left_config["shaft_bottom_site"])
    top_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_SITE, left_config["shaft_top_site"])
    bottom = data.site_xpos[bottom_id].copy()
    top = data.site_xpos[top_id].copy()
    return bottom + float(left_config["shaft_interpolation_mu"]) * (top - bottom)


def main() -> None:
    ros.init_node("pose_gated_rcm")
    hardware_lead_scale = float(ros.get_param("~hardware_target_lead_scale", 1.0))
    hardware_target_ramp_enabled = ros.get_param("~hardware_target_ramp_enabled", True)
    if type(hardware_target_ramp_enabled) is not bool:
        raise ValueError("hardware_target_ramp_enabled must be boolean")
    if not np.isfinite(hardware_lead_scale) or not 1 <= hardware_lead_scale <= 2:
        raise ValueError("hardware_target_lead_scale must be in [1, 2]")
    if hardware_lead_scale != 1.0 or not hardware_target_ramp_enabled:
        if not ros.get_param("~hardware_motion_enabled", False):
            raise ValueError("hardware response settings are only available in hardware mode")
    # Removing the upstream target ramp does not widen any joint lead bound.
    # configure_hardware_response still requires a bounded RCM controller.
    # Only a widened lead range requires the separate driver speed capability.
    if hardware_lead_scale != 1.0:
        if (ros.get_param("~driver_rcm_speed_limit_supported", True) is not True or
                ros.get_param("/aubo_i5_joint_reader/rcm_speed_limit_enabled", False) is not True):
            raise ValueError("hardware target lead requires driver RCM command speed limiting")
    package_root = PACKAGE_ROOT
    core_root, support_root = configure_core_paths(package_root)
    runtime_config_path = Path(ros.get_param("~control_config", str(
        core_root / "config" / "omega7_hardware_migration.json")))

    import mujoco
    from mujoco import viewer
    import run_left_rcm_control
    run_left_rcm_control.MODEL_PATH = materialize_model(core_root, support_root)
    import run_omega7_rcm
    from pose_alignment_panel import PoseAlignmentPanel
    load_scene = run_left_rcm_control.load_scene

    model, data, rcm_config = load_scene()
    simulation_side = str(ros.get_param("~simulation_side", "right")).lower()
    if simulation_side != "right":
        raise ValueError("当前真机迁移入口只控制右臂，~simulation_side 必须为 right")
    pose_config = rcm_config["left"]["reference_pose"]
    model_joint_names = tuple(
        name.replace("left_", f"{simulation_side}_")
        for name in pose_config["aubo_joint_names"])
    if simulation_side == "right":
        reference = np.asarray(ros.get_param(
            "~right_reference_joint_positions_rad",
            [-0.116, 0.314, -2.01, -0.88, -1.63, -1.51]), dtype=float)
        reference_line_position = float(ros.get_param(
            "~right_reference_line_position_m", 0.084))
        reference_mu = float(ros.get_param("~right_reference_mu", 0.5))
        reference_path = Path(ros.get_param(
            "~right_reference_config",
            str(package_root / "config" / "right_rcm_reference.json")))
        if reference_path.exists():
            saved_reference = json.loads(
                reference_path.read_text(encoding="utf-8"))
            reference = np.asarray(
                saved_reference["joint_positions_rad"], dtype=float)
            reference_line_position = float(saved_reference.get(
                "line_position_m", reference_line_position))
            reference_mu = float(saved_reference.get(
                "shaft_interpolation_mu", reference_mu))
    else:
        reference = np.asarray(
            pose_config["aubo_joint_positions_rad"], dtype=float)
        reference_line_position = float(
            pose_config["end_effector_positions"]["left_ee_line"])
        reference_mu = float(rcm_config["left"]["shaft_interpolation_mu"])
        reference_path = package_root / "config" / "left_rcm_reference.json"
    if reference.shape != (6,):
        raise ValueError("RCM 初始构型必须包含六个 AUBO 关节角")
    control_config = {
        "shaft_bottom_site": f"{simulation_side}_ee_cyl_bottom",
        "shaft_top_site": f"{simulation_side}_ee_cyl_top",
        "shaft_interpolation_mu": reference_mu,
        "point_world_m": [0.0, 0.0, 0.0],
    }
    apply_aubo_pose(model, data, model_joint_names, reference)
    apply_joint_target(
        model, data, f"{simulation_side}_ee_line",
        f"{simulation_side}_ee_line", reference_line_position)
    control_config["point_world_m"] = shaft_reference_point(
        model, data, control_config).tolist()
    feedback_joint_names = ros.get_param("~joint_names", [
        "shoulder_joint", "upperArm_joint", "foreArm_joint",
        "wrist1_joint", "wrist2_joint", "wrist3_joint",
    ])
    if len(feedback_joint_names) != len(reference):
        raise ValueError("~joint_names 数量必须与仿真 AUBO 六轴一致")

    tolerance = parameter_vector("~joint_tolerance_rad", len(reference))
    stable_duration = float(ros.get_param("~stable_duration_s", 1.0))
    state_timeout = float(ros.get_param("~state_timeout_s", 0.25))
    wait_timeout = float(ros.get_param("~wait_timeout_s", 30.0))
    axis_tolerance = float(ros.get_param("~rcm_axis_tolerance_m", 0.002))
    if state_timeout <= 0.0 or wait_timeout <= 0.0 or axis_tolerance <= 0.0:
        raise ValueError("状态超时、等待超时和 RCM 轴线容差必须为正数")

    gate = PoseGate(reference, tolerance, stable_duration)
    state_buffer = JointStateBuffer(feedback_joint_names)
    status_publisher = ros.Publisher(
        "/surgical_rcm/gate_status", String, queue_size=1, latch=True)
    error_publisher = ros.Publisher(
        "/surgical_rcm/joint_pose_error", Float64MultiArray, queue_size=1)
    topic = ros.get_param("~joint_state_topic", "/aubo_i5/joint_states")
    subscriber = ros.Subscriber(topic, JointState, state_buffer.callback, queue_size=1)
    default_alignment_name = (
        "pose_alignment_right.json" if simulation_side == "right"
        else "pose_alignment.json")
    alignment_path = Path(ros.get_param(
        "~alignment_config", str(package_root / "config" / default_alignment_name)))
    preflight_only = bool(ros.get_param("~preflight_only", False))
    hardware_motion_enabled = bool(ros.get_param(
        "~hardware_motion_enabled", False))
    auto_return_speed = float(ros.get_param(
        "~auto_return_max_speed_rad_s", np.deg2rad(2.0)))
    auto_return_tolerance = float(ros.get_param(
        "~auto_return_tolerance_rad", np.deg2rad(0.5)))
    if auto_return_speed <= 0.0 or auto_return_tolerance <= 0.0:
        raise ValueError("自动回位速度和到位容差必须为正数")
    from line_ads import create_line_zero_callback
    line_zero_callback = create_line_zero_callback(
        runtime_config_path, hardware_motion_enabled, preflight_only)
    panel = PoseAlignmentPanel(
        alignment_path, reference_path, feedback_joint_names, reference, preflight_only,
        simulation_side=simulation_side,
        hardware_motion_enabled=hardware_motion_enabled,
        pose_return_supported=ros.get_param("~driver_pose_return_supported", False),
        line_zero_callback=line_zero_callback)
    placement_hardware_adapter = None
    if hardware_motion_enabled:
        placement_hardware_adapter = AuboRcmHardwareAdapter(
            state_buffer, panel, feedback_joint_names,
            model_joint_names, state_timeout)
        ros.on_shutdown(placement_hardware_adapter.close)
    base_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_BODY, f"{simulation_side}_base")
    initial_base_xyz, initial_base_quaternion = panel.base_pose()
    model.body_pos[base_id] = initial_base_xyz
    model.body_quat[base_id] = initial_base_quaternion
    apply_aubo_pose(model, data, model_joint_names, reference)
    control_config["point_world_m"] = shaft_reference_point(
        model, data, control_config).tolist()
    shaft_bottom = data.site(control_config["shaft_bottom_site"]).xpos.copy()
    shaft_top = data.site(control_config["shaft_top_site"]).xpos.copy()
    reference_axis = shaft_top - shaft_bottom
    reference_axis /= np.linalg.norm(reference_axis)
    status_publisher.publish("WAITING_FOR_JOINT_STATE")
    actual_target = panel.actual_target()
    ros.loginfo("========== AUBO RCM 标准摆位 ==========")
    ros.loginfo(
        "右臂直接关节映射：仿真角 = 真机角；方向=%s；零偏(deg)=%s",
        [1, 1, 1, 1, 1, 1], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    ros.loginfo("直线轴参考伸出量 = %.1f mm", reference_line_position * 1000.0)
    ros.loginfo(
        "当前基座坐标: XYZ(m)=%s；RCM世界坐标(m)=%s；杆轴=%s；mu=%.3f",
        np.round(initial_base_xyz, 6).tolist(),
        np.round(control_config["point_world_m"], 6).tolist(),
        np.round(reference_axis, 6).tolist(), reference_mu)
    for feedback_name, simulation_value, physical_value in zip(
            feedback_joint_names, reference, actual_target):
        ros.loginfo(
            "%-18s  仿真目标=% .2f deg  真机示教目标=% .5f rad (% .2f deg)",
            feedback_name, np.rad2deg(simulation_value),
            physical_value, np.rad2deg(physical_value))
    ros.loginfo(
        "请切换 AUBO 示教模式并手动摆位；仿真%s将通过 %s 实时跟随真机。",
        "右臂" if simulation_side == "right" else "左臂", topic)

    started_at = time.monotonic()
    last_sequence = -1
    accepted_pose = None
    final_base_xyz = None
    final_base_quaternion = None
    announced_ready = False
    auto_return_active = False
    auto_return_target = None

    def fail_auto_return(error):
        nonlocal auto_return_active, auto_return_target, accepted_pose, announced_ready
        reason = str(error)
        auto_return_active = False
        auto_return_target = accepted_pose = None
        announced_ready = False
        gate.reset()
        panel.set_hardware_fault(reason)
        try:
            placement_hardware_adapter.close(fault_reason=reason)
        except Exception as stop_error:
            reason += f"；停止请求/退出也失败：{stop_error}"
            panel.set_hardware_fault(reason)
        status_publisher.publish(f"AUTO_RETURN_FAULT|{reason}")
        ros.logerr("自动回位已请求停止，保留面板显示故障：%s", reason)

    def stop_auto_return(reason):
        nonlocal auto_return_active, auto_return_target
        try:
            placement_hardware_adapter.stop_pose_return(reason)
        except RuntimeError as error:
            fail_auto_return(error)
            return False
        auto_return_active = False
        auto_return_target = None
        panel.set_auto_return_state(False)
        return True

    rate = ros.Rate(50)
    scene_output = None
    if hardware_motion_enabled:
        from hardware_rcm_runtime import SceneOutput
        scene_output = SceneOutput()
    placement_context = (nullcontext(None) if hardware_motion_enabled else
                         viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False))
    with placement_context as placement_viewer:
        def sync_placement():
            if scene_output is not None:
                scene_output.capture(model, data, control_config["point_world_m"],
                                     control_config["point_world_m"])
            else:
                placement_viewer.sync()

        if placement_viewer is not None:
            placement_viewer.cam.lookat[:] = np.asarray(control_config["point_world_m"])
            placement_viewer.cam.distance = 1.15
            placement_viewer.cam.azimuth = 135
            placement_viewer.cam.elevation = -18
        while not ros.is_shutdown() and (placement_viewer is None or placement_viewer.is_running()):
            if not panel.pump():
                status_publisher.publish("CANCELLED|alignment_panel_closed")
                break
            if panel.hardware_fault:
                rate.sleep()
                continue
            if auto_return_active:
                try:
                    placement_hardware_adapter.refresh_pose_return_lease()
                except RuntimeError as error:
                    fail_auto_return(error)
                    continue
            if panel.auto_return_requested and not auto_return_active:
                auto_return_target = panel.physical_target_near_actual().copy()
                try:
                    placement_hardware_adapter.start_pose_return(auto_return_target)
                except RuntimeError as error:
                    fail_auto_return(error)
                    continue
                auto_return_active = True
                gate.reset()
                accepted_pose = None
                announced_ready = False
                panel.set_auto_return_state(
                    True,
                    f"慢速自动回位已启动｜限速 {np.rad2deg(auto_return_speed):.1f}°/s")
                status_publisher.publish("AUTO_RETURN_ACTIVE|pose_return_slow")
            if panel.auto_return_cancel_requested and auto_return_active:
                if not stop_auto_return("operator_request"):
                    continue
                auto_return_active = False
                auto_return_target = None
                gate.reset()
                panel.set_auto_return_state(False, "自动回位已由操作者停止")
                status_publisher.publish("AUTO_RETURN_STOPPED|operator_request")
            base_xyz, base_quaternion = panel.base_pose()
            model.body_pos[base_id] = base_xyz
            model.body_quat[base_id] = base_quaternion
            from hardware_rcm_runtime import forward_kinematics
            forward_kinematics(model, data)
            requested_reference = panel.reference_pose()
            if not np.allclose(requested_reference, reference, atol=1e-12):
                if auto_return_active:
                    if not stop_auto_return("rcm_target_changed"):
                        continue
                    auto_return_active = False
                    auto_return_target = None
                    panel.set_auto_return_state(
                        False, "RCM 目标已修改，自动回位已停止；请重新确认目标")
                reference = requested_reference
                gate = PoseGate(reference, tolerance, stable_duration)
                accepted_pose = None
                announced_ready = False
                status_publisher.publish("RCM_TARGET_UPDATED|waiting_for_pose")
            if panel.confirm_requested and accepted_pose is not None:
                final_base_xyz = base_xyz.copy()
                final_base_quaternion = base_quaternion.copy()
                break
            now = time.monotonic()
            if now - started_at > wait_timeout:
                status_publisher.publish("REJECTED|wait_timeout")
                raise RuntimeError(f"{wait_timeout:g}s 内真机姿态未通过门控")
            sample = state_buffer.latest()
            if sample is None:
                sync_placement()
                rate.sleep()
                continue
            positions, received_at, sequence = sample
            age = now - received_at
            if age > state_timeout:
                gate.reset()
                status_publisher.publish(f"REJECTED|stale_joint_state|age_s={age:.3f}")
                ros.logwarn_throttle(1.0, "真机关节反馈超时 %.3f s", age)
                sync_placement()
                rate.sleep()
                continue
            if sequence == last_sequence:
                sync_placement()
                rate.sleep()
                continue
            last_sequence = sequence

            mapped_positions = panel.mapping(positions)
            # 基座标定变化后，在自动生成的参考摆位上重新计算目标 RCM 世界坐标。
            apply_aubo_pose(model, data, model_joint_names, reference, kinematic=True)
            control_config["point_world_m"] = shaft_reference_point(
                model, data, control_config).tolist()
            apply_aubo_pose(model, data, model_joint_names, mapped_positions, kinematic=True)
            axis_error = rcm_axis_error(model, data, control_config)
            result = gate.update(
                mapped_positions, now, extra_condition=axis_error <= axis_tolerance)
            error_message = Float64MultiArray()
            error_message.data = result.joint_error.tolist()
            error_publisher.publish(error_message)
            panel.update_display(
                positions, mapped_positions, result.joint_error,
                axis_error, result.ready, result.stable_elapsed_s)
            if auto_return_active and placement_hardware_adapter._status().startswith(
                    "INACTIVE|pose_return_complete"):
                if not stop_auto_return("driver_target_reached"):
                    continue
                auto_return_active = False
                auto_return_target = None
                panel.set_auto_return_state(
                    False, "自动回位完成｜已退出 Servo 模式｜请确认 RCM 摆位")
                status_publisher.publish("AUTO_RETURN_COMPLETE|servo_disabled")
            if auto_return_active:
                try:
                    placement_hardware_adapter.assert_active(
                        "ACTIVE|pose_return_slow")
                except RuntimeError as error:
                    fail_auto_return(error)
                    continue
                physical_error = wrapped_joint_error(
                    positions, auto_return_target)
                maximum_physical_error = float(
                    np.max(np.abs(physical_error)))
                panel.set_auto_return_progress(
                    maximum_physical_error, auto_return_speed)
                if (result.ready
                        and maximum_physical_error <= auto_return_tolerance):
                    if not stop_auto_return("target_reached"):
                        continue
                    auto_return_active = False
                    auto_return_target = None
                    panel.set_auto_return_state(
                        False,
                        "自动回位完成｜已退出 Servo 模式｜请确认 RCM 摆位")
                    status_publisher.publish("AUTO_RETURN_COMPLETE|servo_disabled")
            if panel.show_reference_pose:
                apply_aubo_pose(model, data, model_joint_names, reference, kinematic=True)
            sync_placement()

            error_deg = np.rad2deg(result.joint_error)
            if result.ready:
                accepted_pose = mapped_positions.copy()
                status_publisher.publish(
                    f"READY|joint_max_rad={result.maximum_error_rad:.6f}"
                    f"|rcm_axis_m={axis_error:.6f}")
                if not announced_ready:
                    ros.loginfo("========================================")
                    ros.loginfo("摆位正确：请在控制面板中保存并点击确认")
                    ros.loginfo(
                        "最大关节误差 %.3f deg，杆轴到 RCM 点 %.3f mm，稳定 %.2f s",
                        np.rad2deg(result.maximum_error_rad), axis_error * 1000.0,
                        result.stable_elapsed_s)
                    ros.loginfo("========================================")
                    announced_ready = True
            else:
                accepted_pose = None
                announced_ready = False
                reason = "stabilizing" if result.within_tolerance else "pose_mismatch"
                status_publisher.publish(
                    f"CHECKING|{reason}|joint_max_rad={result.maximum_error_rad:.6f}"
                    f"|rcm_axis_m={axis_error:.6f}|stable_s={result.stable_elapsed_s:.3f}")
            ros.loginfo_throttle(
                1.0,
                "真机(deg)=%s；仿真(deg)=%s；与RCM目标误差(deg)=%s；"
                "RCM轴线=%.3f mm；稳定=%.2f/%.2f s",
                np.round(np.rad2deg(positions), 2).tolist(),
                np.round(np.rad2deg(mapped_positions), 2).tolist(),
                np.round(error_deg, 3).tolist(), axis_error * 1000.0,
                result.stable_elapsed_s, stable_duration)
            rate.sleep()

    if scene_output is not None:
        scene_output.close()
    if auto_return_active:
        stop_auto_return("alignment_window_closed")
        panel.set_auto_return_state(False)

    if accepted_pose is None or final_base_xyz is None:
        if placement_hardware_adapter is not None:
            placement_hardware_adapter.close()
        subscriber.unregister()
        ros.loginfo("姿态对齐窗口已关闭；未进入 RCM")
        return
    if preflight_only:
        if placement_hardware_adapter is not None:
            placement_hardware_adapter.close()
        subscriber.unregister()
        status_publisher.publish("PREFLIGHT_COMPLETE|no_motion_command")
        ros.loginfo("仅摆位检查模式完成；未启动 OMEGA7，也未下发任何真机运动命令")
        return

    original_load_scene = run_omega7_rcm.load_scene

    def load_scene_from_measured_pose():
        loaded_model, loaded_data, loaded_config = original_load_scene()

        loaded_base_id = mujoco.mj_name2id(
            loaded_model,
            mujoco.mjtObj.mjOBJ_BODY,
            f"{simulation_side}_base"
        )

        loaded_model.body_pos[loaded_base_id] = final_base_xyz
        loaded_model.body_quat[loaded_base_id] = final_base_quaternion

        # 先恢复参考 AUBO 六轴姿态
        apply_aubo_pose(
            loaded_model,
            loaded_data,
            model_joint_names,
            reference
        )

        # ★ 关键修复：
        # 重新加载 MuJoCo 后，直线进给轴默认又回到 0 m。
        # 必须恢复 RCM 标准摆位时保存的 line_position。
        apply_joint_target(
            loaded_model,
            loaded_data,
            f"{simulation_side}_ee_line",
            f"{simulation_side}_ee_line",
            reference_line_position
        )

        # 必须在正确的 line_position 下计算 RCM 世界坐标
        side_config = dict(control_config)

        side_config["point_world_m"] = shaft_reference_point(
            loaded_model,
            loaded_data,
            side_config
        ).tolist()

        loaded_config[simulation_side] = side_config

        # 最后再把 AUBO 六轴切换到真实测量姿态
        apply_aubo_pose(
            loaded_model,
            loaded_data,
            model_joint_names,
            accepted_pose
        )

        return loaded_model, loaded_data, loaded_config

    run_omega7_rcm.load_scene = load_scene_from_measured_pose
    hardware_adapter = None
    if hardware_motion_enabled:
        hardware_adapter = placement_hardware_adapter
        status_publisher.publish("STARTING_RIGHT_AUBO_UNLIMITED_RCM")
        ros.logwarn("准备启动右臂无限制 RCM 真机控制；目标将发布到 AUBO ServoJ")
    else:
        subscriber.unregister()
        status_publisher.publish("RUNNING_SHADOW_RCM|hardware_commands_disabled")
        ros.logwarn(
            "启动无限制 RCM 影子仿真：初始 AUBO 六轴来自真机；本节点不发布 AUBO/PLC 运动命令")

    sys.argv = [sys.argv[0]]
    sys.argv.extend(["--hardware-target-lead-scale", str(hardware_lead_scale)])
    if not hardware_target_ramp_enabled:
        sys.argv.append("--no-hardware-target-ramp")
    sys.argv.extend(["--reference-extension-m", str(ros.get_param(
        "~rcm_reference_extension_m", 0.1))])
    if bool(ros.get_param("~rcm_debug", True)):
        sys.argv.append("--rcm-debug")
    if bool(ros.get_param("~no_gravity_compensation", False)):
        sys.argv.append("--no-gravity-compensation")
    run_omega7_rcm.main(
        default_control_mode="decoupled",
        default_config=runtime_config_path,
        control_side="right",
        hardware_adapter=hardware_adapter)


if __name__ == "__main__":
    try:
        main()
    except ros.ROSInterruptException:
        pass
    finally:
        ros.shutdown()
