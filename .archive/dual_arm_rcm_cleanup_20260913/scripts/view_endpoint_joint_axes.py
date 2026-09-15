#!/usr/bin/env python3
"""Visualize local frames from xz through sg16 on both surgical tools."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import mujoco
from mujoco import viewer
import numpy as np
from continuum_state import apply_endpoint_pose


ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = ROOT / "models" / "dual_i5h_with_surgical_end_effectors.xml"
CONFIG_PATH = ROOT / "config" / "rcm_points.json"
JOINT_SUFFIXES = ("xz", *(f"sg{i}" for i in range(1, 17)))
AXIS_COLORS = (
    np.array([1.0, 0.08, 0.08, 1.0], dtype=np.float32),
    np.array([0.08, 1.0, 0.08, 1.0], dtype=np.float32),
    np.array([0.12, 0.38, 1.0, 1.0], dtype=np.float32),
)
JOINT_AXIS_COLOR = np.array([1.0, 0.82, 0.05, 1.0], dtype=np.float32)
ORIGIN_COLOR = np.array([0.95, 0.95, 0.95, 1.0], dtype=np.float32)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="显示双臂手术末端从xz到sg16的局部坐标轴"
    )
    parser.add_argument(
        "--side",
        choices=("left", "right", "both"),
        default="both",
        help="显示左侧、右侧或两侧坐标轴（默认两侧）",
    )
    parser.add_argument(
        "--pose",
        choices=("reference", "zero"),
        default="reference",
        help="reference加载已记录的左臂参考姿态；zero使用双臂零位",
    )
    parser.add_argument(
        "--axis-length-mm",
        type=float,
        default=18.0,
        help="选中坐标轴的显示长度，单位mm（默认18）",
    )
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="只输出坐标方向，不打开MuJoCo窗口",
    )
    return parser.parse_args()


def object_id(model: mujoco.MjModel, object_type, name: str) -> int:
    result = mujoco.mj_name2id(model, object_type, name)
    if result < 0:
        raise RuntimeError(f"模型缺少对象: {name}")
    return result


def set_joint_position(
    model: mujoco.MjModel, data: mujoco.MjData, name: str, value: float
) -> None:
    joint_id = object_id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    data.qpos[model.jnt_qposadr[joint_id]] = value


def set_actuator_target(
    model: mujoco.MjModel, data: mujoco.MjData, name: str, value: float
) -> None:
    actuator_id = object_id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
    data.ctrl[actuator_id] = value


def apply_left_reference_pose(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    left = config["left"]
    if left.get("status") != "recorded":
        raise RuntimeError("左臂RCM参考姿态尚未记录")
    pose = left["reference_pose"]
    for joint_name, value in zip(
        pose["aubo_joint_names"], pose["aubo_joint_positions_rad"]
    ):
        set_joint_position(model, data, joint_name, float(value))
        set_actuator_target(
            model,
            data,
            joint_name.replace("left_j", "left_act_j"),
            float(value),
        )

    apply_endpoint_pose(model, data, pose["end_effector_positions"])
    mujoco.mj_forward(model, data)


def selected_sides(side: str) -> tuple[str, ...]:
    if side == "both":
        return ("left", "right")
    return (side,)


def joint_frame(
    model: mujoco.MjModel, data: mujoco.MjData, joint_name: str
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    joint_id = object_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    body_id = int(model.jnt_bodyid[joint_id])
    origin = data.xanchor[joint_id].copy()
    rotation = data.xmat[body_id].reshape(3, 3).copy()
    positive_joint_axis = data.xaxis[joint_id].copy()
    return origin, rotation, positive_joint_axis


def vector_text(vector: np.ndarray) -> str:
    return "[" + ", ".join(f"{value:+.6f}" for value in vector) + "]"


def print_directions(
    model: mujoco.MjModel, data: mujoco.MjData, sides: tuple[str, ...]
) -> None:
    print("方向向量均以世界坐标 [X, Y, Z] 分量表示。")
    print("颜色: +X=红, +Y=绿, +Z=蓝, 关节正方向=黄。")
    for side in sides:
        print(f"\n{side.upper()} 末端:")
        for suffix in JOINT_SUFFIXES:
            joint_name = f"{side}_ee_{suffix}"
            _, rotation, joint_axis = joint_frame(
                model, data, joint_name
            )
            print(
                f"  {suffix:>3}  "
                f"+X={vector_text(rotation[:, 0])}  "
                f"+Y={vector_text(rotation[:, 1])}  "
                f"+Z={vector_text(rotation[:, 2])}  "
                f"关节+={vector_text(joint_axis)}"
            )


def add_sphere(scene, radius: float, color: np.ndarray):
    if scene.ngeom >= scene.maxgeom:
        raise RuntimeError("MuJoCo用户场景没有足够空间显示坐标轴")
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom,
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=np.array([radius, 0.0, 0.0]),
        pos=np.zeros(3),
        mat=np.eye(3).reshape(9),
        rgba=color,
    )
    scene.ngeom += 1
    return geom


def create_frame_visual(scene, label: str):
    visual = {
        "origin": add_sphere(scene, 0.0012, ORIGIN_COLOR),
        "axes": [],
        "joint_axis": [],
    }
    visual["origin"].label = label
    for color in AXIS_COLORS:
        markers = [add_sphere(scene, 0.00065, color) for _ in range(5)]
        markers[-1].size[0] = 0.00105
        visual["axes"].append(markers)
    visual["joint_axis"] = [
        add_sphere(scene, 0.00055, JOINT_AXIS_COLOR) for _ in range(5)
    ]
    visual["joint_axis"][-1].size[0] = 0.0010
    return visual


def set_visible(geom, visible: bool) -> None:
    geom.rgba[3] = 1.0 if visible else 0.0


def update_frame_visual(
    visual,
    origin: np.ndarray,
    rotation: np.ndarray,
    joint_axis: np.ndarray,
    length: float,
    visible: bool,
) -> None:
    visual["origin"].pos[:] = origin
    set_visible(visual["origin"], visible)
    fractions = np.linspace(0.2, 1.0, 5)
    for axis_index, markers in enumerate(visual["axes"]):
        direction = rotation[:, axis_index]
        for fraction, marker in zip(fractions, markers):
            marker.pos[:] = origin + fraction * length * direction
            set_visible(marker, visible)
    for fraction, marker in zip(fractions, visual["joint_axis"]):
        marker.pos[:] = origin + fraction * length * joint_axis
        set_visible(marker, visible)


def main() -> None:
    args = parse_args()
    if args.axis_length_mm <= 0.0:
        raise ValueError("--axis-length-mm必须大于0")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    if args.pose == "reference":
        apply_left_reference_pose(model, data)
    else:
        mujoco.mj_forward(model, data)

    sides = selected_sides(args.side)
    print(f"模型: {MODEL_PATH}")
    print(
        "姿态: 左臂记录的RCM参考姿态、右臂零位"
        if args.pose == "reference"
        else "姿态: 双臂零位"
    )
    print_directions(model, data, sides)
    print("\n关节定义: xz绕局部+Z；sg1...sg16绕各自局部-Z。")
    if args.validate_only:
        return

    state = {
        "selected": None,
        "sides": set(sides),
    }

    def print_selection() -> None:
        suffix = (
            "xz、sg1...sg16（全部）"
            if state["selected"] is None
            else JOINT_SUFFIXES[state["selected"]]
        )
        active = ", ".join(sorted(state["sides"]))
        print(f"当前显示: {active} {suffix}")

    def key_callback(keycode: int) -> None:
        if keycode == ord("0"):
            state["selected"] = None
            print_selection()
        elif ord("1") <= keycode <= ord("7"):
            state["selected"] = keycode - ord("1")
            print_selection()
        elif keycode in (ord("["), ord("]")):
            current = state["selected"] if state["selected"] is not None else 0
            state["selected"] = (current + (1 if keycode == ord("]") else -1)) % len(JOINT_SUFFIXES)
            print_selection()
        elif keycode in (ord("L"), ord("l")):
            state["sides"] = {"left"}
            print_selection()
        elif keycode in (ord("R"), ord("r")):
            state["sides"] = {"right"}
            print_selection()
        elif keycode in (ord("B"), ord("b")):
            state["sides"] = {"left", "right"}
            print_selection()

    all_names = [
        f"{side}_ee_{suffix}"
        for side in ("left", "right")
        for suffix in JOINT_SUFFIXES
    ]
    with viewer.launch_passive(
        model, data, key_callback=key_callback
    ) as handle:
        visuals = {
            name: create_frame_visual(
                handle.user_scn,
                name.replace("left_ee_", "L:").replace("right_ee_", "R:"),
            )
            for name in all_names
        }
        selected_origins = [
            joint_frame(model, data, f"{side}_ee_xz")[0]
            for side in sides
        ]
        handle.cam.lookat[:] = np.mean(selected_origins, axis=0)
        handle.cam.distance = 1.2 if args.side == "both" else 0.55
        handle.cam.azimuth = 135.0
        handle.cam.elevation = -18.0
        print(
            "\n按键: 0=全部, 1=xz, 2=sg1, ..., 7=sg6; "
            "[/]=前/后一个关节（可选至sg16）; L=左, R=右, B=双侧。"
        )
        print_selection()

        length = args.axis_length_mm / 1000.0
        while handle.is_running():
            step_start = time.perf_counter()
            data.qfrc_applied[:] = data.qfrc_bias
            mujoco.mj_step(model, data)
            for side in ("left", "right"):
                for index, suffix in enumerate(JOINT_SUFFIXES):
                    name = f"{side}_ee_{suffix}"
                    origin, rotation, joint_axis = joint_frame(
                        model, data, name
                    )
                    update_frame_visual(
                        visuals[name],
                        origin,
                        rotation,
                        joint_axis,
                        (
                            min(length, 0.007)
                            if state["selected"] is None
                            else length
                        ),
                        side in state["sides"]
                        and (
                            state["selected"] is None
                            or index == state["selected"]
                        ),
                    )
            handle.sync()
            remaining = model.opt.timestep - (
                time.perf_counter() - step_start
            )
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
