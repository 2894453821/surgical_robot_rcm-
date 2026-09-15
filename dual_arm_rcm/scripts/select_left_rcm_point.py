#!/usr/bin/env python3
"""Interactively select and record a fixed left-arm RCM point on the shaft."""

from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import time

import mujoco
from mujoco import viewer
import numpy as np
from continuum_state import apply_endpoint_pose, endpoint_positions


RCM_ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = RCM_ROOT / "models" / "dual_i5h_with_surgical_end_effectors.xml"
CONFIG_PATH = RCM_ROOT / "config" / "rcm_points.json"

# Pose copied from the user's MuJoCo control-panel screenshot.  The program
# writes the actual settled qpos values when S is pressed.
SCREENSHOT_LEFT_JOINTS = np.array([
    -0.116,
    0.314,
    -2.010,
    -0.880,
    -1.630,
    -1.510,
])
SCREENSHOT_LINE_POSITION_M = 0.084
LEFT_JOINT_NAMES = tuple(f"left_j{index}" for index in range(1, 7))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="在左侧xz直杆轴线上交互选择RCM点")
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="只加载截图姿态并计算轴线，不打开窗口或修改配置",
    )
    return parser.parse_args()


def object_id(model: mujoco.MjModel, object_type, name: str) -> int:
    result = mujoco.mj_name2id(model, object_type, name)
    if result < 0:
        raise RuntimeError(f"模型缺少对象: {name}")
    return result


def joint_position(
    model: mujoco.MjModel, data: mujoco.MjData, name: str
) -> float:
    joint_id = object_id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    return float(data.qpos[model.jnt_qposadr[joint_id]])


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


def apply_screenshot_pose(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    for joint_name, value in zip(LEFT_JOINT_NAMES, SCREENSHOT_LEFT_JOINTS):
        set_joint_position(model, data, joint_name, float(value))
        set_actuator_target(
            model,
            data,
            joint_name.replace("left_j", "left_act_j"),
            float(value),
        )

    apply_endpoint_pose(model, data, {"left_ee_line": SCREENSHOT_LINE_POSITION_M})
    mujoco.mj_forward(model, data)


def shaft_geometry(
    model: mujoco.MjModel, data: mujoco.MjData, config: dict
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    left = config["left"]
    bottom_id = object_id(
        model, mujoco.mjtObj.mjOBJ_SITE, left["shaft_bottom_site"]
    )
    top_id = object_id(
        model, mujoco.mjtObj.mjOBJ_SITE, left["shaft_top_site"]
    )
    bottom = data.site_xpos[bottom_id].copy()
    top = data.site_xpos[top_id].copy()
    segment = top - bottom
    length = float(np.linalg.norm(segment))
    if length < 1e-9:
        raise RuntimeError("xz轴线定义点重合")
    return bottom, top, segment / length, length


def save_selection(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    config: dict,
    point: np.ndarray,
    mu: float,
    axis: np.ndarray,
) -> None:
    left = config["left"]
    left.update({
        "status": "recorded",
        "point_world_m": [float(value) for value in point],
        "shaft_interpolation_mu": float(mu),
        "reference_pose": {
            "aubo_joint_names": list(LEFT_JOINT_NAMES),
            "aubo_joint_positions_rad": [
                joint_position(model, data, name) for name in LEFT_JOINT_NAMES
            ],
            "end_effector_positions": endpoint_positions(model, data),
        },
        "reference_axis_world": [float(value) for value in axis],
        "source": "interactive_xz_shaft_selector",
        "recorded_at": datetime.now().astimezone().isoformat(timespec="seconds"),
    })
    temporary = CONFIG_PATH.with_suffix(".json.tmp")
    temporary.write_text(
        json.dumps(config, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    temporary.replace(CONFIG_PATH)


def init_candidate_marker(scene, point: np.ndarray) -> None:
    if scene.ngeom >= scene.maxgeom:
        raise RuntimeError("MuJoCo用户场景没有空间显示候选RCM点")
    mujoco.mjv_initGeom(
        scene.geoms[scene.ngeom],
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=np.array([0.012, 0.0, 0.0]),
        pos=point,
        mat=np.eye(3).reshape(9),
        rgba=np.array([1.0, 0.82, 0.05, 1.0], dtype=np.float32),
    )
    scene.ngeom += 1


def main() -> None:
    args = parse_args()
    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    if config["left"].get("status") == "recorded":
        from run_left_rcm_control import apply_recorded_pose
        apply_recorded_pose(model, data, config["left"])
        print("左臂已加载保存的参考姿态。")
    else:
        apply_screenshot_pose(model, data)
        print("左臂已加载默认截图姿态。")
    bottom, top, axis, length = shaft_geometry(model, data, config)
    midpoint = 0.5 * (bottom + top)

    print(f"xz选点段长度: {length * 1000:.3f} mm")
    print(f"初始候选点(中点): {np.round(midpoint, 9)} m")
    print("按键: A/D = -/+1 mm, Q/E = -/+5 mm, R = 中点, S = 保存")
    if args.validate_only:
        return

    state = {
        "distance_m": 0.5 * length,
        "saved_point": None,
    }

    def live_candidate() -> tuple[np.ndarray, np.ndarray, float, float]:
        current_bottom, _, current_axis, current_length = shaft_geometry(
            model, data, config
        )
        distance = float(np.clip(state["distance_m"], 0.0, current_length))
        state["distance_m"] = distance
        point = current_bottom + distance * current_axis
        return point, current_axis, current_length, distance

    def move_candidate(delta_m: float) -> None:
        _, _, current_length, _ = live_candidate()
        state["distance_m"] = float(np.clip(
            state["distance_m"] + delta_m, 0.0, current_length
        ))
        state["saved_point"] = None
        point, _, _, distance = live_candidate()
        print(
            f"候选点: {np.round(point, 6)} m, "
            f"轴向位置={distance * 1000:.1f} mm"
        )

    def key_callback(keycode: int) -> None:
        if keycode in (ord("A"), ord("a")):
            move_candidate(-0.001)
        elif keycode in (ord("D"), ord("d")):
            move_candidate(0.001)
        elif keycode in (ord("Q"), ord("q")):
            move_candidate(-0.005)
        elif keycode in (ord("E"), ord("e")):
            move_candidate(0.005)
        elif keycode in (ord("R"), ord("r")):
            _, _, current_length, _ = live_candidate()
            state["distance_m"] = 0.5 * current_length
            state["saved_point"] = None
            point, _, _, _ = live_candidate()
            print(f"候选点已回到中点: {np.round(point, 6)} m")
        elif keycode in (ord("S"), ord("s")):
            point, current_axis, current_length, distance = live_candidate()
            mu = distance / current_length
            save_selection(
                model, data, config, point, mu, current_axis
            )
            state["saved_point"] = point.copy()
            print(f"已保存固定RCM点: {np.round(point, 9)} m, mu={mu:.6f}")

    # Hide the old moving reference point so the selector sphere is unique.
    moving_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "left_ee_rcm_site")
    if moving_site_id >= 0:
        model.site_rgba[moving_site_id, 3] = 0.0

    with viewer.launch_passive(
        model, data, key_callback=key_callback
    ) as handle:
        handle.cam.lookat[:] = midpoint
        handle.cam.distance = 1.35
        handle.cam.azimuth = 135.0
        handle.cam.elevation = -18.0
        init_candidate_marker(handle.user_scn, midpoint)
        marker = handle.user_scn.geoms[0]
        while handle.is_running():
            step_start = time.perf_counter()
            data.qfrc_applied[:] = data.qfrc_bias
            mujoco.mj_step(model, data)

            if state["saved_point"] is None:
                point, _, _, _ = live_candidate()
                marker.pos[:] = point
                marker.rgba[:] = (1.0, 0.82, 0.05, 1.0)
            else:
                marker.pos[:] = state["saved_point"]
                marker.rgba[:] = (1.0, 0.02, 0.02, 1.0)
            handle.sync()
            remaining = model.opt.timestep - (time.perf_counter() - step_start)
            if remaining > 0:
                time.sleep(remaining)


if __name__ == "__main__":
    main()
