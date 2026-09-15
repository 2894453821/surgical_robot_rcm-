"""Launch the dual-arm MuJoCo simulation with joint position controls only.

This program has no network or hardware SDK code.  The control panel writes
only MuJoCo position-actuator targets, so it is safe for offline pose checks.
"""

from __future__ import annotations

import math
import json
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import mujoco
import numpy as np

from picture_in_picture_viewer import PictureInPictureViewer
from simulation_safety import SimulationSafetySupervisor
from task_space_controller import TaskSpaceServo


ROOT = Path(__file__).resolve().parent
MODEL_PATH = ROOT / "models" / "mujoco" / "dual_i5h_side_mount.xml"
SAFETY_CONFIG_PATH = ROOT / "config" / "scene.json"
SIDES = ("左臂", "右臂")
JOINT_NAMES = ("J1", "J2", "J3", "J4", "J5", "J6")


class JointPositionPanel:
    """Small local GUI that supplies degree setpoints to MuJoCo only."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self.model = model
        self.data = data
        self.targets = np.array(data.ctrl, dtype=float, copy=True)
        self._updating = False
        self._safety_reset_handler = lambda: None
        self._safe_home_handler = lambda: None
        self._capture_targets_handler = lambda: None
        self._target_component_handler = lambda side, axis, value: None
        self._target_orientation_handler = lambda side, axis, value: None
        self._task_ready_handler = lambda: None
        self._front_view_handler = lambda: None
        self._free_view_handler = lambda: None
        self._last_safety_status = ""
        self._variables: list[tk.DoubleVar] = []
        self._value_labels: list[ttk.Label] = []
        self._target_updating = False
        self._target_variables: dict[str, list[tk.DoubleVar]] = {"left": [], "right": []}
        self._target_value_labels: dict[str, list[ttk.Label]] = {"left": [], "right": []}

        self.root = tk.Tk()
        self.root.title("AUBO 双臂 — Joint 模块（仅 MuJoCo 仿真）")
        self.root.resizable(False, False)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        main = ttk.Frame(self.root, padding=12)
        main.grid(sticky="nsew")
        ttk.Label(main, text="关节位置目标（单位：°；仅写入 MuJoCo，不连接真实机械臂）").grid(
            row=0, column=0, columnspan=2, sticky="w", pady=(0, 8)
        )
        for side_index, side_name in enumerate(SIDES):
            group = ttk.LabelFrame(main, text=side_name, padding=8)
            group.grid(row=1, column=side_index, padx=(0, 8) if side_index == 0 else 0, sticky="nsew")
            self._build_arm_group(group, side_index)

        actions = ttk.Frame(main)
        actions.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(10, 0))
        self.task_space_enabled = tk.BooleanVar(value=False)
        ttk.Checkbutton(actions, text="末端目标控制", variable=self.task_space_enabled).pack(side="left")
        ttk.Button(actions, text="用当前TCP重置目标", command=self.capture_targets).pack(side="left", padx=(8, 0))
        ttk.Button(actions, text="末端控制准备位", command=self.set_task_ready_pose).pack(side="left", padx=(8, 0))
        ttk.Button(actions, text="全部回零", command=self.home).pack(side="left")
        ttk.Button(actions, text="读取当前关节角", command=self.sync_from_simulation).pack(side="left", padx=(8, 0))
        ttk.Button(actions, text="安全复位", command=self.reset_safety).pack(side="left", padx=(8, 0))
        ttk.Button(actions, text="仿真安全回零", command=self.reset_to_safe_home).pack(side="left", padx=(8, 0))
        ttk.Button(actions, text="正面视角", command=self.show_front_view).pack(side="left", padx=(8, 0))
        ttk.Button(actions, text="自由视角", command=self.show_free_view).pack(side="left", padx=(8, 0))
        ttk.Label(actions, text="关闭此窗口将结束仿真", foreground="#9b1c1c").pack(side="right")
        self._safety_label = ttk.Label(main, text="安全状态：正在初始化")
        self._safety_label.grid(row=3, column=0, columnspan=2, sticky="w", pady=(8, 0))
        target_frame = ttk.LabelFrame(main, text="左右 TCP 目标位姿（位置 m；姿态 °）", padding=8)
        target_frame.grid(row=4, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        for side_index, side in enumerate(("left", "right")):
            target_group = ttk.LabelFrame(target_frame, text="左臂" if side == "left" else "右臂", padding=6)
            target_group.grid(row=0, column=side_index, padx=(0, 8) if side_index == 0 else 0, sticky="nsew")
            self._build_target_group(target_group, side)

    def _build_arm_group(self, group: ttk.LabelFrame, side_index: int) -> None:
        for joint_index, joint_name in enumerate(JOINT_NAMES):
            actuator_id = side_index * len(JOINT_NAMES) + joint_index
            low, high = self.model.actuator_ctrlrange[actuator_id]
            low_deg, high_deg = math.degrees(low), math.degrees(high)
            target_deg = math.degrees(self.targets[actuator_id])
            variable = tk.DoubleVar(value=target_deg)

            row = joint_index * 2
            ttk.Label(group, text=joint_name).grid(row=row, column=0, sticky="w")
            value_label = ttk.Label(group, text=f"{target_deg:7.1f}°", width=9, anchor="e")
            value_label.grid(row=row, column=1, sticky="e")
            scale = tk.Scale(
                group,
                from_=low_deg,
                to=high_deg,
                orient="horizontal",
                resolution=0.1,
                showvalue=False,
                length=220,
                variable=variable,
                command=lambda value, actuator_id=actuator_id: self.set_target(actuator_id, float(value)),
            )
            scale.grid(row=row + 1, column=0, columnspan=2, sticky="ew", pady=(0, 4))
            self._variables.append(variable)
            self._value_labels.append(value_label)

    def _build_target_group(self, group: ttk.LabelFrame, side: str) -> None:
        components = (
            ("X", -1.5, 1.5, 0.001, "m"),
            ("Y", -1.5, 1.5, 0.001, "m"),
            ("Z", 0.05, 2.3, 0.001, "m"),
            ("Roll", -180.0, 180.0, 0.1, "°"),
            ("Pitch", -180.0, 180.0, 0.1, "°"),
            ("Yaw", -180.0, 180.0, 0.1, "°"),
        )
        for row, (axis, lower, upper, resolution, unit) in enumerate(components):
            variable = tk.DoubleVar(value=0.0)
            ttk.Label(group, text=axis).grid(row=row, column=0, sticky="w")
            value_label = ttk.Label(group, text=f" 0.000{unit}", width=9, anchor="e")
            value_label.grid(row=row, column=1, sticky="e")
            scale = tk.Scale(
                group,
                from_=lower,
                to=upper,
                orient="horizontal",
                resolution=resolution,
                showvalue=False,
                length=150,
                variable=variable,
                command=lambda value, side=side, axis=row: self.set_target_component(side, axis, float(value)),
            )
            scale.grid(row=row, column=2, sticky="ew")
            self._target_variables[side].append(variable)
            self._target_value_labels[side].append(value_label)

    def set_target(self, actuator_id: int, target_deg: float) -> None:
        if self._updating:
            return
        low, high = self.model.actuator_ctrlrange[actuator_id]
        target_rad = float(np.clip(math.radians(target_deg), low, high))
        self.targets[actuator_id] = target_rad
        self._value_labels[actuator_id].configure(text=f"{math.degrees(target_rad):7.1f}°")

    def _apply_targets_to_widgets(self) -> None:
        self._updating = True
        try:
            for actuator_id, target_rad in enumerate(self.targets):
                target_deg = math.degrees(target_rad)
                self._variables[actuator_id].set(target_deg)
                self._value_labels[actuator_id].configure(text=f"{target_deg:7.1f}°")
        finally:
            self._updating = False

    def home(self) -> None:
        self.targets.fill(0.0)
        self._apply_targets_to_widgets()

    def set_joint_targets(self, targets: np.ndarray) -> None:
        self.targets[:] = targets
        self._apply_targets_to_widgets()

    def sync_from_simulation(self) -> None:
        for actuator_id in range(self.model.nu):
            joint_id = self.model.actuator_trnid[actuator_id, 0]
            qpos_address = self.model.jnt_qposadr[joint_id]
            self.targets[actuator_id] = self.data.qpos[qpos_address]
        self._apply_targets_to_widgets()

    def set_safety_reset_handler(self, handler) -> None:
        self._safety_reset_handler = handler

    def set_safe_home_handler(self, handler) -> None:
        self._safe_home_handler = handler

    def set_capture_targets_handler(self, handler) -> None:
        self._capture_targets_handler = handler

    def set_target_component_handler(self, handler) -> None:
        self._target_component_handler = handler

    def set_target_orientation_handler(self, handler) -> None:
        self._target_orientation_handler = handler

    def set_task_ready_handler(self, handler) -> None:
        self._task_ready_handler = handler

    def set_camera_handlers(self, front_view_handler, free_view_handler) -> None:
        """设置 MuJoCo 固定正面相机和自由相机的切换回调。"""
        self._front_view_handler = front_view_handler
        self._free_view_handler = free_view_handler

    def reset_safety(self) -> None:
        self._safety_reset_handler()

    def reset_to_safe_home(self) -> None:
        self._safe_home_handler()

    def capture_targets(self) -> None:
        self._capture_targets_handler()

    def set_task_ready_pose(self) -> None:
        self._task_ready_handler()

    def show_front_view(self) -> None:
        self._front_view_handler()

    def show_free_view(self) -> None:
        self._free_view_handler()

    def set_target_component(self, side: str, axis_index: int, value: float) -> None:
        if self._target_updating:
            return
        if axis_index < 3:
            self._target_component_handler(side, axis_index, value)
            text = f"{value: .3f}m"
        else:
            self._target_orientation_handler(side, axis_index - 3, value)
            text = f"{value: .1f}°"
        self._target_value_labels[side][axis_index].configure(text=text)

    def sync_task_target_pose(
        self, positions: dict[str, np.ndarray], orientations_deg: dict[str, np.ndarray]
    ) -> None:
        self._target_updating = True
        try:
            for side, position in positions.items():
                pose_components = np.concatenate((position, orientations_deg[side]))
                for axis_index, value in enumerate(pose_components):
                    self._target_variables[side][axis_index].set(value)
                    text = f"{value: .3f}m" if axis_index < 3 else f"{value: .1f}°"
                    self._target_value_labels[side][axis_index].configure(text=text)
        finally:
            self._target_updating = False

    def update_safety_status(self, status: str) -> None:
        if status != self._last_safety_status:
            self._safety_label.configure(text=status)
            self._last_safety_status = status

    def process_events(self) -> bool:
        try:
            self.root.update_idletasks()
            self.root.update()
            return True
        except tk.TclError:
            return False

    def close(self) -> None:
        self.root.destroy()


def configure_free_camera(model: mujoco.MjModel, viewer) -> None:
    """恢复可用鼠标旋转、平移和缩放的默认自由视角。"""
    mujoco.mjv_defaultFreeCamera(model, viewer.cam)
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    viewer.cam.lookat[:] = (0.0, 0.0, 1.15)
    viewer.cam.distance = 3.5
    viewer.cam.azimuth = 90.0
    viewer.cam.elevation = -18.0


def configure_front_camera(model: mujoco.MjModel, viewer) -> None:
    """切换到模型中定义的机械臂正面固定相机。"""
    camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "front_view")
    if camera_id < 0:
        raise RuntimeError("MuJoCo 模型缺少 front_view 正面相机")
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
    viewer.cam.fixedcamid = camera_id


def main() -> None:
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    safety_config = json.loads(SAFETY_CONFIG_PATH.read_text(encoding="utf-8"))["simulation_safety"]
    task_space_config = json.loads(SAFETY_CONFIG_PATH.read_text(encoding="utf-8"))["task_space_control"]
    safety = SimulationSafetySupervisor(model, data, safety_config)
    task_servo = TaskSpaceServo(model, data, task_space_config)
    mujoco.mj_forward(model, data)
    panel = JointPositionPanel(model, data)
    panel.set_safety_reset_handler(safety.reset)

    def capture_targets() -> None:
        task_servo.capture_targets()
        mujoco.mj_forward(model, data)
        panel.sync_task_target_pose(task_servo.target_positions(), task_servo.target_orientations_deg())

    def set_task_ready_pose() -> None:
        panel.task_space_enabled.set(False)
        panel.set_joint_targets(np.deg2rad(task_space_config["task_ready_joint_deg"]))

    def reset_to_safe_home() -> None:
        panel.home()
        mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)
        capture_targets()
        safety.reset()
        panel.update_safety_status(safety.status_text)

    panel.set_safe_home_handler(reset_to_safe_home)
    panel.set_capture_targets_handler(capture_targets)
    panel.set_target_component_handler(task_servo.set_target_component)
    panel.set_target_orientation_handler(task_servo.set_target_orientation_component)
    panel.set_task_ready_handler(set_task_ready_pose)
    panel.sync_task_target_pose(task_servo.target_positions(), task_servo.target_orientations_deg())
    panel.update_safety_status(safety.status_text)

    with PictureInPictureViewer(model, data) as viewer:
        # A fixed camera disables mouse orbit.  Start from a useful free-camera
        # pose so left-button drag remains available throughout the simulation.
        panel.set_camera_handlers(
            lambda: configure_front_camera(model, viewer),
            lambda: configure_free_camera(model, viewer),
        )
        configure_free_camera(model, viewer)
        while viewer.is_running() and panel.process_events():
            step_start = time.perf_counter()
            if panel.task_space_enabled.get():
                if safety.latched_reason:
                    task_servo.sync_to_current()
                requested_targets = task_servo.joint_targets(model.opt.timestep)
            else:
                requested_targets = panel.targets
            data.ctrl[:] = safety.limit_targets(requested_targets, model.opt.timestep)
            # The imported i5 model has physical link masses.  Compensate the
            # model gravity term so a stationary position target does not sag.
            data.qfrc_applied[:] = data.qfrc_bias
            mujoco.mj_step(model, data)
            safety.observe()
            panel.update_safety_status(safety.status_text)
            viewer.sync()
            remaining = model.opt.timestep - (time.perf_counter() - step_start)
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
