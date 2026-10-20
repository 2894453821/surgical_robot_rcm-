#!/usr/bin/env python3
"""Tk control panel for aligning measured AUBO joints with the MuJoCo model."""

from __future__ import annotations

import json
import math
import tkinter as tk
from pathlib import Path
from tkinter import font as tkfont
from tkinter import messagebox, ttk

import numpy as np


def wrapped(values):
    values = np.asarray(values, dtype=float)
    return (values + np.pi) % (2.0 * np.pi) - np.pi


def rpy_degrees_to_quaternion(rpy_degrees):
    roll, pitch, yaw = np.deg2rad(np.asarray(rpy_degrees, dtype=float))
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return np.asarray([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


class PoseAlignmentPanel:
    def __init__(self, config_path: Path, reference_path: Path,
                 joint_names, reference,
                 preflight_only=False, simulation_side="left",
                 hardware_motion_enabled=False, pose_return_supported=True,
                 line_zero_callback=None):
        self.config_path = Path(config_path)
        self.reference_path = Path(reference_path)
        self.joint_names = tuple(joint_names)
        self.reference = np.asarray(reference, dtype=float)
        self.initial_reference = self.reference.copy()
        self.latest_actual = None
        self.closed = False
        self.confirm_requested = False
        self.ready = False
        self.show_reference_pose = False
        self.hardware_motion_enabled = bool(hardware_motion_enabled)
        self.pose_return_supported = bool(pose_return_supported)
        self.auto_return_requested = False
        self.auto_return_cancel_requested = False
        self.auto_return_active = False
        self.hardware_fault = None
        self.line_zero_callback = line_zero_callback

        config = json.loads(self.config_path.read_text(encoding="utf-8"))
        self.root = tk.Tk()
        self._configure_fonts()
        self.side_text = "右臂" if simulation_side == "right" else "左臂"
        self.root.title(f"MuJoCo AUBO {self.side_text}实时姿态对齐滑条")
        self.root.geometry("1280x900+20+40")
        self.root.minsize(1180, 860)
        self.root.protocol("WM_DELETE_WINDOW", self._close)

        self.sign_vars = [tk.IntVar(value=int(value)) for value in config["joint_signs"]]
        offsets_deg = np.rad2deg(config["joint_offsets_rad"])
        self.offset_vars = [tk.DoubleVar(value=float(value)) for value in offsets_deg]
        self.base_xyz_vars = [tk.DoubleVar(value=float(value)) for value in config["base_xyz_m"]]
        self.base_rpy_vars = [tk.DoubleVar(value=float(value)) for value in config["base_rpy_deg"]]
        self.actual_vars = [tk.StringVar(value="—") for _ in self.joint_names]
        self.mapped_vars = [tk.StringVar(value="—") for _ in self.joint_names]
        self.physical_target_vars = [
            tk.StringVar(value="—") for _ in self.joint_names]
        self.reference_slider_vars = [
            tk.DoubleVar(value=float(value))
            for value in np.rad2deg(self.reference)]
        self.error_vars = [tk.StringVar(value="—") for _ in self.joint_names]
        self.status_var = tk.StringVar(value="等待真机关节反馈")
        self.line_zero_status = tk.StringVar(
            value="仅清除 line 发送指令，不重定义当前位置"
            if line_zero_callback else "当前入口未启用 line ADS 清零")
        self.reference_button_text = tk.StringVar(value="显示 RCM 目标姿态")
        self.auto_return_button_text = tk.StringVar(
            value=("慢速自动回到 RCM 摆位" if self.pose_return_supported
                   else "当前驱动不支持自动回位"))

        self._build(preflight_only)
        self._refresh_target_display()

    def _configure_fonts(self):
        """Use one readable Chinese font instead of Conda Tk defaults."""
        family = "Noto Sans CJK SC"
        for name in (
                "TkDefaultFont", "TkTextFont", "TkMenuFont",
                "TkHeadingFont", "TkCaptionFont", "TkSmallCaptionFont"):
            try:
                named_font = tkfont.nametofont(name, root=self.root)
            except tk.TclError:
                continue
            named_font.configure(family=family, size=12)

        self.ui_font = tkfont.Font(
            root=self.root, family=family, size=12)
        self.header_font = tkfont.Font(
            root=self.root, family=family, size=12, weight="bold")
        self.status_font = tkfont.Font(
            root=self.root, family=family, size=13, weight="bold")
        self.note_font = tkfont.Font(
            root=self.root, family=family, size=11)
        self.root.option_add("*Font", self.ui_font)

        style = ttk.Style(self.root)
        style.configure(".", font=self.ui_font)
        style.configure("Header.TLabel", font=self.header_font)
        style.configure(
            "Target.TLabel", font=self.header_font, foreground="#12612f")
        style.configure("Status.TLabel", font=self.status_font)
        style.configure("Note.TLabel", font=self.note_font)
        style.configure("TButton", font=self.ui_font, padding=(8, 5))
        style.configure("TLabelframe.Label", font=self.header_font)

    def _build(self, preflight_only):
        frame = ttk.Frame(self.root, padding=10)
        frame.pack(fill="both", expand=True)
        headers = (
            "关节", "真机当前°", "仿真当前°", "真机应到°",
            "拖动 RCM 目标角（度）", "误差°")
        for column, text in enumerate(headers):
            ttk.Label(frame, text=text, style="Header.TLabel").grid(
                row=0, column=column, padx=4, pady=5)
        for row, name in enumerate(self.joint_names, start=1):
            ttk.Label(frame, text=name).grid(row=row, column=0, sticky="w")
            ttk.Label(frame, textvariable=self.actual_vars[row - 1], width=10).grid(row=row, column=1)
            ttk.Label(frame, textvariable=self.mapped_vars[row - 1], width=10).grid(row=row, column=2)
            ttk.Label(
                frame, textvariable=self.physical_target_vars[row - 1],
                width=11, style="Target.TLabel").grid(row=row, column=3)
            tk.Scale(
                frame, variable=self.reference_slider_vars[row - 1],
                from_=-360.0, to=360.0, resolution=0.1,
                orient="horizontal", length=700,
                showvalue=True, sliderlength=26, font=self.ui_font).grid(
                    row=row, column=4, sticky="ew")
            ttk.Label(frame, textvariable=self.error_vars[row - 1], width=10).grid(row=row, column=5)

        base = ttk.LabelFrame(frame, text=f"仿真{self.side_text}基座位姿", padding=8)
        base.grid(row=8, column=0, columnspan=6, sticky="ew", pady=(10, 4))
        labels = ("X(m)", "Y(m)", "Z(m)", "Roll(°)", "Pitch(°)", "Yaw(°)")
        variables = self.base_xyz_vars + self.base_rpy_vars
        ranges = (
            (-1.5, 1.5, 0.001), (-1.5, 1.5, 0.001), (0.0, 2.5, 0.001),
            (-180.0, 180.0, 0.5), (-180.0, 180.0, 0.5), (-180.0, 180.0, 0.5),
        )
        for row, (label, variable, limits) in enumerate(zip(labels, variables, ranges)):
            ttk.Label(base, text=label, width=10).grid(row=row, column=0, sticky="w")
            tk.Scale(
                base, variable=variable, from_=limits[0], to=limits[1],
                resolution=limits[2], orient="horizontal", length=850,
                showvalue=True, sliderlength=26, font=self.ui_font).grid(
                    row=row, column=1, sticky="ew")
        base.columnconfigure(1, weight=1)

        buttons = ttk.Frame(frame)
        buttons.grid(row=9, column=0, columnspan=6, sticky="ew", pady=8)
        ttk.Button(
            buttons, text="保存当前 RCM 摆位",
            command=self._save_reference).pack(side="left", padx=3)
        ttk.Button(
            buttons, text="恢复启动时 RCM 摆位",
            command=self._reset_reference).pack(side="left", padx=3)
        ttk.Button(
            buttons, text="保存当前基座",
            command=self._save).pack(side="left", padx=3)
        ttk.Button(
            buttons, textvariable=self.reference_button_text,
            command=self._toggle_reference_pose).pack(side="left", padx=3)
        self.auto_return_button = ttk.Button(
            buttons, textvariable=self.auto_return_button_text,
            command=self._request_auto_return)
        self.auto_return_button.pack(side="left", padx=3)
        if not self.hardware_motion_enabled or not self.pose_return_supported:
            self.auto_return_button.state(["disabled"])
        confirm_text = "摆位正确，确认退出" if preflight_only else "摆位正确，进入 RCM"
        self.confirm_button = ttk.Button(buttons, text=confirm_text, command=self._confirm)
        self.confirm_button.pack(side="right", padx=3)

        ttk.Label(
            frame, textvariable=self.status_var, foreground="#125a9c",
            style="Status.TLabel").grid(
                row=10, column=0, columnspan=6, sticky="w")
        ttk.Label(
            frame,
            text=("“真机应到°”按当前关节圈数显示最近的 ±360° 等效目标；"
                  "只有真机入口的“慢速自动回到 RCM 摆位”按钮会发送运动命令。"),
            foreground="#404040", style="Note.TLabel").grid(
                row=11, column=0, columnspan=6, sticky="w", pady=(5, 0))
        line_controls = ttk.Frame(frame)
        line_controls.grid(row=12, column=0, columnspan=6, sticky="ew", pady=6)
        self.line_zero_button = ttk.Button(
            line_controls, text="启动前：line发送值置0",
            command=self._clear_line_command)
        self.line_zero_button.pack(side="left", padx=3)
        ttk.Label(line_controls, textvariable=self.line_zero_status,
                  style="Note.TLabel").pack(side="left", padx=8)
        if self.line_zero_callback is None:
            self.line_zero_button.state(["disabled"])
        frame.columnconfigure(4, weight=1)

    def _clear_line_command(self):
        if (getattr(self, "hardware_fault", None) or self.closed or self.confirm_requested or self.auto_return_active
                or self.auto_return_requested or self.line_zero_callback is None):
            self.line_zero_status.set("当前状态不允许清零：请在自动回位及主从启动前操作")
            return
        if not messagebox.askyesno(
                "确认清除 line 发送值",
                "将向当前配置的 PLC 直线轴发送值 0，并读回确认。\n"
                "请先停止其他 ADS 发送程序及 PLC 跟随。\n"
                "这不是当前位置置零；随后开启跟随可能使直线轴向坐标零运动。\n"
                "是否继续？", parent=self.root, icon="warning"):
            return
        self.line_zero_button.state(["disabled"])
        try:
            # Synchronous, bounded ADS calls before motion only. No nested Tk
            # pump: starting RCM or auto return cannot interleave with the write.
            self.line_zero_callback()
        except Exception as error:
            self.line_zero_status.set(f"line 清零失败：{error}")
        else:
            self.line_zero_status.set("line发送值已清零（读回0）")
        finally:
            self.line_zero_button.state(["!disabled"])

    def _close(self):
        self.closed = True

    def _reset_reference(self):
        for variable, value in zip(
                self.reference_slider_vars,
                np.rad2deg(self.initial_reference)):
            variable.set(float(value))

    def reference_pose(self):
        return np.deg2rad([
            value.get() for value in self.reference_slider_vars])

    def _save_reference(self):
        if self.hardware_fault:
            return
        payload = {}
        if self.reference_path.exists():
            payload = json.loads(
                self.reference_path.read_text(encoding="utf-8"))
        payload["joint_positions_rad"] = self.reference_pose().tolist()
        try:
            self.reference_path.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8")
            self.status_var.set(
                f"RCM 摆位已保存：{self.reference_path}")
        except OSError as error:
            messagebox.showerror("RCM 摆位保存失败", str(error))

    def _toggle_reference_pose(self):
        self.show_reference_pose = not self.show_reference_pose
        self.reference_button_text.set(
            "恢复真机实时姿态" if self.show_reference_pose
            else "显示 RCM 目标姿态")

    def _request_auto_return(self):
        if self.hardware_fault:
            return
        if self.auto_return_active:
            self.auto_return_cancel_requested = True
            self.auto_return_button_text.set("正在停止自动回位…")
            self.auto_return_button.state(["disabled"])
            return
        if not self.hardware_motion_enabled or not self.pose_return_supported:
            messagebox.showwarning(
                "影子模式", "当前入口禁止真机运动，请使用右臂真机入口。")
            return
        if self.latest_actual is None:
            messagebox.showwarning("没有真机反馈", "尚未收到 AUBO 六轴关节反馈。")
            return
        target_text = ", ".join(
            f"{value:.2f}°"
            for value in np.rad2deg(self.physical_target_near_actual()))
        confirmed = messagebox.askyesno(
            "确认慢速自动回位",
            "右臂将通过 ServoJ 慢速运动到当前 RCM 摆位。\n\n"
            f"目标角：[{target_text}]\n\n"
            "回位过程为关节空间慢速回位，不保证途中保持 RCM 约束。\n"
            "请确认器械尚未插入、机器人周围无人员和障碍物，"
            "并准备使用急停。是否开始？",
            icon="warning")
        if confirmed:
            self.auto_return_requested = True
            self.auto_return_button_text.set("正在启动自动回位…")
            self.auto_return_button.state(["disabled"])

    def set_auto_return_state(self, active, status=None):
        self.auto_return_active = bool(active)
        self.auto_return_requested = False
        self.auto_return_cancel_requested = False
        self.auto_return_button_text.set(
            "停止自动回位" if active else "慢速自动回到 RCM 摆位")
        if self.hardware_motion_enabled and self.pose_return_supported and not self.hardware_fault:
            self.auto_return_button.state(["!disabled"])
        if status:
            self.status_var.set(status)

    def set_hardware_fault(self, reason):
        self.hardware_fault = str(reason)
        self.ready = self.confirm_requested = False
        self.auto_return_active = self.auto_return_requested = False
        self.auto_return_cancel_requested = False
        self.auto_return_button_text.set("回位故障，请检查后重启")
        for button in (self.auto_return_button, self.confirm_button, self.line_zero_button):
            button.state(["disabled"])
        self.status_var.set(f"已请求停止（非物理停止确认）｜{reason}｜请检查后重启")

    def set_auto_return_progress(self, maximum_error_rad, speed_rad_s):
        if self.auto_return_active:
            self.status_var.set(
                "慢速自动回位中｜最大关节误差 "
                f"{np.rad2deg(maximum_error_rad):.2f}°｜"
                f"限速 {np.rad2deg(speed_rad_s):.1f}°/s｜可点击按钮停止")

    def actual_target(self):
        """Return physical joint angles that map to the simulated RCM pose."""
        signs = np.asarray([value.get() for value in self.sign_vars], dtype=float)
        offsets = np.deg2rad([value.get() for value in self.offset_vars])
        return wrapped(signs * (self.reference_pose() - offsets))

    def physical_target_near_actual(self):
        """Return the equivalent physical target nearest each measured joint."""
        target = self.actual_target()
        if self.latest_actual is None:
            return target
        turns = np.rint((self.latest_actual - target) / (2.0 * np.pi))
        return target + turns * (2.0 * np.pi)

    def _refresh_target_display(self):
        self.reference = self.reference_pose()
        physical_target = self.physical_target_near_actual()
        for variable, value in zip(self.physical_target_vars, physical_target):
            variable.set(f"{np.rad2deg(value):.2f}")

    def _save(self):
        if self.hardware_fault:
            return
        payload = {
            "joint_signs": [int(value.get()) for value in self.sign_vars],
            "joint_offsets_rad": np.deg2rad(
                [value.get() for value in self.offset_vars]).tolist(),
            "base_xyz_m": [value.get() for value in self.base_xyz_vars],
            "base_rpy_deg": [value.get() for value in self.base_rpy_vars],
        }
        try:
            self.config_path.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8")
            self.status_var.set(f"标定已保存：{self.config_path}")
        except OSError as error:
            messagebox.showerror("保存失败", str(error))

    def _confirm(self):
        if self.hardware_fault:
            return
        if self.auto_return_active:
            messagebox.showwarning(
                "自动回位尚未结束", "请等待自动回位完成，或先点击停止自动回位。")
            return
        if not self.ready:
            messagebox.showwarning("摆位未通过", "当前误差仍未达到摆位条件。")
            return
        self._save_reference()
        self._save()
        self.confirm_requested = True

    def mapping(self, actual):
        self.latest_actual = np.asarray(actual, dtype=float).copy()
        signs = np.asarray([value.get() for value in self.sign_vars], dtype=float)
        offsets = np.deg2rad([value.get() for value in self.offset_vars])
        return signs * self.latest_actual + offsets

    def physical_from_simulated(self, simulated):
        """Invert the saved joint sign/offset mapping for AUBO commands."""
        simulated = np.asarray(simulated, dtype=float)
        signs = np.asarray([value.get() for value in self.sign_vars], dtype=float)
        offsets = np.deg2rad([value.get() for value in self.offset_vars])
        return signs * (simulated - offsets)

    def base_pose(self):
        xyz = np.asarray([value.get() for value in self.base_xyz_vars], dtype=float)
        rpy = np.asarray([value.get() for value in self.base_rpy_vars], dtype=float)
        return xyz, rpy_degrees_to_quaternion(rpy)

    def update_display(self, actual, mapped, error, axis_error_m, ready, stable_s):
        if self.hardware_fault:
            return
        self.ready = bool(ready)
        for index in range(len(self.joint_names)):
            self.actual_vars[index].set(f"{np.rad2deg(actual[index]):.2f}")
            self.mapped_vars[index].set(f"{np.rad2deg(mapped[index]):.2f}")
            self.error_vars[index].set(f"{np.rad2deg(error[index]):+.2f}")
        if self.auto_return_active:
            return
        if ready:
            self.status_var.set(
                f"摆位正确｜RCM轴线误差 {axis_error_m * 1000:.2f} mm｜请保存并点击确认")
        else:
            self.status_var.set(
                f"正在对齐｜RCM轴线误差 {axis_error_m * 1000:.2f} mm｜稳定 {stable_s:.2f} s")

    def pump(self):
        if self.closed:
            try:
                self.root.destroy()
            except tk.TclError:
                pass
            return False
        try:
            self._refresh_target_display()
            self.root.update_idletasks()
            self.root.update()
            return True
        except tk.TclError:
            self.closed = True
            return False
