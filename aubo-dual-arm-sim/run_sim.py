"""A no-hardware dual-AUBO i5H shadow visualizer.

This program deliberately has no network, ADS, or AUBO SDK code.  It is the
first safe test target for the teleoperation mapping.
"""

from __future__ import annotations

import json
import math
import tkinter as tk
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parent
JOINT_NAMES = [
    "shoulder_joint", "upperArm_joint", "foreArm_joint",
    "wrist1_joint", "wrist2_joint", "wrist3_joint",
]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def transform(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # URDF fixed-axis RPY: Rz(yaw) @ Ry(pitch) @ Rx(roll)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
        [-sp, cp * sr, cp * cr, xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def axis_rotation(axis, angle):
    x, y, z = axis
    length = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / length, y / length, z / length
    c, s, t = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return [
        [t*x*x+c, t*x*y-s*z, t*x*z+s*y, 0.0],
        [t*x*y+s*z, t*y*y+c, t*y*z-s*x, 0.0],
        [t*x*z-s*y, t*y*z+s*x, t*z*z+c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def parse_floats(text, count):
    values = [float(value) for value in text.split()]
    return tuple(values + [0.0] * (count - len(values)))


def load_chain(urdf_path: Path):
    root = ET.parse(urdf_path).getroot()
    joints = {}
    for item in root.findall("joint"):
        name = item.get("name")
        if name not in JOINT_NAMES:
            continue
        origin = item.find("origin")
        axis = item.find("axis")
        joints[name] = {
            "xyz": parse_floats(origin.get("xyz", "0 0 0"), 3),
            "rpy": parse_floats(origin.get("rpy", "0 0 0"), 3),
            "axis": parse_floats(axis.get("xyz", "0 0 1"), 3),
        }
    missing = set(JOINT_NAMES) - set(joints)
    if missing:
        raise RuntimeError(f"URDF missing expected joints: {sorted(missing)}")
    return [joints[name] for name in JOINT_NAMES]


def fk(base_xyz, base_rpy, chain, q, tcp_offset):
    t = transform(base_xyz, base_rpy)
    points = [(t[0][3], t[1][3], t[2][3])]
    for joint, angle in zip(chain, q):
        t = matmul(t, transform(joint["xyz"], joint["rpy"]))
        t = matmul(t, axis_rotation(joint["axis"], angle))
        points.append((t[0][3], t[1][3], t[2][3]))
    t = matmul(t, transform((0.0, 0.0, tcp_offset)))
    points.append((t[0][3], t[1][3], t[2][3]))
    return points


def distance(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


class DualAuboSim:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.cfg = json.loads((ROOT / "config" / "scene.json").read_text(encoding="utf-8"))
        self.chain = load_chain(ROOT / "models" / "aubo_i5" / "aubo_i5.urdf")
        self.limits = self.cfg["i5h_joint_limits_deg"]
        self.q = {side: [tk.DoubleVar(value=0.0) for _ in JOINT_NAMES] for side in ("left", "right")}
        self.status = tk.StringVar()
        root.title("双 AUBO i5H 影子仿真 - 无真机接口")
        self._build()
        self.redraw()

    def _build(self):
        tk.Label(self.root, text="双 AUBO i5H 影子仿真（无真机接口）", font=("Microsoft YaHei", 13, "bold")).pack(pady=4)
        tk.Label(self.root, text="警告：公开 i5 URDF 仅用于视觉/运动学基线；当前左右朝向尚未实测标定。", fg="#9c5700").pack()
        canvases = tk.Frame(self.root)
        canvases.pack(padx=8, pady=6)
        self.top = tk.Canvas(canvases, width=560, height=360, bg="white")
        self.front = tk.Canvas(canvases, width=560, height=360, bg="white")
        self.top.grid(row=0, column=0, padx=4)
        self.front.grid(row=0, column=1, padx=4)
        self.top.create_text(280, 14, text="俯视图：X-Y", font=("Microsoft YaHei", 10))
        self.front.create_text(280, 14, text="正视图：X-Z", font=("Microsoft YaHei", 10))

        controls = tk.Frame(self.root)
        controls.pack(fill="x", padx=8)
        for col, side in enumerate(("left", "right")):
            box = tk.LabelFrame(controls, text=f"{side.upper()} 虚拟机械臂关节角（deg）")
            box.grid(row=0, column=col, padx=8, pady=4, sticky="nsew")
            for index, name in enumerate(JOINT_NAMES):
                low, high = self.limits[index]
                scale = tk.Scale(box, from_=low, to=high, resolution=1.0, orient="horizontal", length=250,
                                 label=f"J{index + 1}  {name}", variable=self.q[side][index], command=lambda _: self.redraw())
                scale.pack(anchor="w")
        buttons = tk.Frame(self.root)
        buttons.pack(pady=4)
        tk.Button(buttons, text="全部回零", command=self.zero).pack(side="left", padx=4)
        tk.Label(buttons, textvariable=self.status, fg="#9c5700").pack(side="left", padx=12)

    def zero(self):
        for values in self.q.values():
            for value in values:
                value.set(0.0)
        self.redraw()

    @staticmethod
    def project(canvas, point, view):
        # Workcell views use X horizontal.  The top view is centred on the
        # column; the front view uses a floor line at the bottom.
        x, y, z = point
        horizontal = x
        vertical = y if view == "top" else z
        scale = 120.0
        baseline = 180.0 if view == "top" else 340.0
        return 280.0 + horizontal * scale, baseline - vertical * scale

    def draw_scene(self, canvas, view):
        canvas.delete("all")
        canvas.create_text(280, 14, text="俯视图：X-Y" if view == "top" else "正视图：X-Z", font=("Microsoft YaHei", 10))
        scene = self.cfg["scene"]
        if view == "top":
            r = scene["main_column_diameter"] * 60
            canvas.create_oval(280-r, 180-r, 280+r, 180+r, fill="#b8b8b8", outline="#555")
            canvas.create_line(20, 180, 540, 180, fill="#cccccc")
            canvas.create_line(280, 35, 280, 335, fill="#cccccc")
            canvas.create_line(*self.project(canvas, (-0.30, 0.0, 1.4), view),
                               *self.project(canvas, (0.30, 0.0, 1.4), view), fill="#777777", width=12)
        else:
            width = scene["main_column_diameter"] * 120
            height = scene["main_column_height"] * 120
            canvas.create_rectangle(280-width/2, 340-height, 280+width/2, 340, fill="#b8b8b8", outline="#555")
            canvas.create_line(20, 340, 540, 340, fill="#cccccc")
            canvas.create_line(*self.project(canvas, (-0.30, 0.0, 1.4), view),
                               *self.project(canvas, (0.30, 0.0, 1.4), view), fill="#777777", width=12)
        canvas.create_text(12, 340, anchor="w", text="灰色：中央 Ø160 mm 主柱；蓝：左臂；绿：右臂")

    def draw_arm(self, canvas, points, view, color):
        pixels = [self.project(canvas, point, view) for point in points]
        for a, b in zip(pixels, pixels[1:]):
            canvas.create_line(*a, *b, fill=color, width=8, capstyle="round")
        for index, point in enumerate(pixels):
            r = 5 if index < len(pixels) - 1 else 7
            canvas.create_oval(point[0]-r, point[1]-r, point[0]+r, point[1]+r, fill=color, outline="white")

    def warnings(self, left, right):
        margin = self.cfg["scene"]["visual_warning_margin"]
        column_r = self.cfg["scene"]["main_column_diameter"] / 2 + margin
        for side, points in (("左臂", left), ("右臂", right)):
            for point in points:
                radial = math.hypot(point[0], point[1])
                if radial < column_r and 0.0 <= point[2] <= self.cfg["scene"]["main_column_height"] + margin:
                    return f"视觉警告：{side} 进入中央立柱保守包络。"
        closest = min(distance(a, b) for a in left for b in right)
        if closest < 2 * margin:
            return f"视觉警告：双臂点距仅 {closest*1000:.0f} mm。"
        return "仅仿真：未发现基础包络警告（不代表真机安全）。"

    def redraw(self):
        scene = self.cfg["scene"]
        poses = {}
        for side in ("left", "right"):
            robot = self.cfg["robots"][side]
            q_rad = [math.radians(value.get()) for value in self.q[side]]
            rpy = [math.radians(value) for value in robot["base_rpy_deg"]]
            poses[side] = fk(robot["base_xyz"], rpy, self.chain, q_rad, scene["display_tcp_offset"])
        self.draw_scene(self.top, "top")
        self.draw_scene(self.front, "front")
        self.draw_arm(self.top, poses["left"], "top", "#1769aa")
        self.draw_arm(self.front, poses["left"], "front", "#1769aa")
        self.draw_arm(self.top, poses["right"], "top", "#26855a")
        self.draw_arm(self.front, poses["right"], "front", "#26855a")
        self.status.set(self.warnings(poses["left"], poses["right"]))


if __name__ == "__main__":
    app = tk.Tk()
    DualAuboSim(app)
    app.mainloop()
