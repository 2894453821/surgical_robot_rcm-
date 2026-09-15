"""Offline-only motion limiting and stop logic for the MuJoCo twin."""

from __future__ import annotations

import math

import mujoco
import numpy as np


class SimulationSafetySupervisor:
    """Rate-limit joint targets and latch on unsafe simulated states.

    This class is intentionally limited to MuJoCo.  It is not a replacement for
    the AUBO controller safety I/O, an emergency stop, or a hardware safety PLC.
    """

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, config: dict) -> None:
        self.model = model
        self.data = data
        self.max_velocity = np.deg2rad(np.tile(config["joint_speed_limit_deg_s"], 2))
        self.max_acceleration = np.deg2rad(np.tile(config["joint_acceleration_limit_deg_s2"], 2))
        self.stop_on_robot_contact = bool(config["stop_on_robot_contact"])
        self.keepout_boxes = [
            (
                item["name"],
                np.asarray(item["center_xyz"], dtype=float),
                np.asarray(item["half_size_xyz"], dtype=float),
            )
            for item in config["tcp_keepout_boxes"]
        ]
        self.ctrl_low = model.actuator_ctrlrange[:, 0].copy()
        self.ctrl_high = model.actuator_ctrlrange[:, 1].copy()
        self.qpos_addresses = np.asarray(
            [model.jnt_qposadr[model.actuator_trnid[index, 0]] for index in range(model.nu)], dtype=int
        )
        self.tcp_sites = {
            side: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")
            for side in ("left", "right")
        }
        if any(site_id < 0 for site_id in self.tcp_sites.values()):
            raise RuntimeError("Safety supervisor requires left_tcp and right_tcp sites")
        self.commanded = self._joint_positions()
        self.command_velocity = np.zeros(model.nu)
        self.latched_reason: str | None = None

    @property
    def status_text(self) -> str:
        if self.latched_reason:
            return f"安全状态：已停止 — {self.latched_reason}"
        return "安全状态：正常（速度/加速度限幅已启用）"

    def _joint_positions(self) -> np.ndarray:
        return self.data.qpos[self.qpos_addresses].copy()

    def _robot_side(self, body_id: int) -> str | None:
        name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
        if name.startswith("left_"):
            return "left"
        if name.startswith("right_"):
            return "right"
        return None

    def _contact_reason(self) -> str | None:
        for contact_index in range(self.data.ncon):
            contact = self.data.contact[contact_index]
            body_a = self.model.geom_bodyid[contact.geom1]
            body_b = self.model.geom_bodyid[contact.geom2]
            side_a = self._robot_side(body_a)
            side_b = self._robot_side(body_b)
            if side_a is None and side_b is None:
                continue
            if side_a and side_b:
                if side_a != side_b:
                    return "左右机械臂发生接触"
                return f"{side_a} 臂发生自碰撞"
            robot_side = side_a or side_b
            fixture_geom = contact.geom2 if side_a else contact.geom1
            fixture_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, fixture_geom) or "固定结构"
            return f"{robot_side} 臂接触 {fixture_name}"
        return None

    def _keepout_reason(self) -> str | None:
        for side, site_id in self.tcp_sites.items():
            position = self.data.site_xpos[site_id]
            for name, center, half_size in self.keepout_boxes:
                if np.all(np.abs(position - center) <= half_size):
                    return f"{side} TCP 进入禁区 {name}"
        return None

    def observe(self) -> None:
        """Latch after the physics step when a contact or TCP-zone violation occurs."""
        if self.latched_reason:
            return
        reason = self._keepout_reason()
        if reason is None and self.stop_on_robot_contact:
            reason = self._contact_reason()
        if reason:
            self.latched_reason = reason
            self.commanded = self._joint_positions()
            self.command_velocity.fill(0.0)

    def limit_targets(self, requested_targets: np.ndarray, dt: float) -> np.ndarray:
        """Return a jerk-bounded position command, or hold pose if latched."""
        if self.latched_reason:
            return self.commanded.copy()
        targets = np.clip(np.asarray(requested_targets, dtype=float), self.ctrl_low, self.ctrl_high)
        delta = targets - self.commanded
        desired_velocity = np.clip(delta / dt, -self.max_velocity, self.max_velocity)
        velocity_change = np.clip(
            desired_velocity - self.command_velocity,
            -self.max_acceleration * dt,
            self.max_acceleration * dt,
        )
        next_velocity = np.clip(self.command_velocity + velocity_change, -self.max_velocity, self.max_velocity)
        next_command = self.commanded + next_velocity * dt
        crossed_target = delta * (targets - next_command) <= 0.0
        next_command[crossed_target] = targets[crossed_target]
        next_velocity[crossed_target] = 0.0
        self.commanded = next_command
        self.command_velocity = next_velocity
        return self.commanded.copy()

    def reset(self) -> None:
        """Clear an offline latch and restart from the simulated joint position."""
        self.latched_reason = None
        self.commanded = self._joint_positions()
        self.command_velocity.fill(0.0)
