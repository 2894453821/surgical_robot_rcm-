#!/usr/bin/env python3
"""Run and validate left-arm programmable RCM control in MuJoCo."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import mujoco
from mujoco import viewer
import numpy as np
from scipy.spatial.transform import Rotation
from continuum_state import BENDING_GROUPS

from left_rcm_controller import (
    CONTROLLER_MODES,
    LeftRCMController,
    object_id,
)


RCM_ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = RCM_ROOT / "models" / "dual_i5h_with_surgical_end_effectors.xml"
CONFIG_PATH = RCM_ROOT / "config" / "rcm_points.json"
CONTROL_SUBSTEPS = 5  # 500 Hz simulation / 5 = 100 Hz RCM controller
CONTROL_DAMPING = 50.0
TARGET_FILTER_STEP_M = 0.00015
MAX_TARGET_OFFSET_M = 0.020

# These six letters are also bound to MuJoCo visualization shortcuts.  Keep
# their initial viewer states fixed so the letters remain available solely for
# Cartesian target jogging.
LOCKED_VISUAL_FLAGS = np.array([
    int(mujoco.mjtVisFlag.mjVIS_AUTOCONNECT),   # A
    int(mujoco.mjtVisFlag.mjVIS_STATIC),        # D
    int(mujoco.mjtVisFlag.mjVIS_CONTACTFORCE),  # F
])
LOCKED_RENDER_FLAGS = np.array([
    int(mujoco.mjtRndFlag.mjRND_WIREFRAME),   # W
    int(mujoco.mjtRndFlag.mjRND_SHADOW),      # S
    int(mujoco.mjtRndFlag.mjRND_REFLECTION),  # R
])


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="左臂固定空间点RCM控制")
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="运行确定性闭环测试，不打开图形窗口",
    )
    parser.add_argument(
        "--target-delta-mm", type=float, nargs=3, default=(3.0, -2.0, 2.0),
        metavar=("DX", "DY", "DZ"),
        help=f"无界面验证的末端目标位移，单位mm，模长不超过{MAX_TARGET_OFFSET_M * 1000:g} mm",
    )
    parser.add_argument(
        "--controller",
        choices=CONTROLLER_MODES,
        default="coordinated",
        help="控制器版本：baseline=原始单层版本，coordinated=三级冗余协调版本",
    )
    return parser.parse_args()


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


def apply_recorded_pose(
    model: mujoco.MjModel, data: mujoco.MjData, left: dict
) -> None:
    pose = left["reference_pose"]
    for joint_name, value in zip(
        pose["aubo_joint_names"], pose["aubo_joint_positions_rad"]
    ):
        set_joint_position(model, data, joint_name, value)
        set_actuator_target(
            model,
            data,
            joint_name.replace("left_j", "left_act_j"),
            value,
        )

    from continuum_state import apply_endpoint_pose
    apply_endpoint_pose(model, data, pose["end_effector_positions"])
    mujoco.mj_forward(model, data)


def load_scene() -> tuple[mujoco.MjModel, mujoco.MjData, dict]:
    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    left = config["left"]
    if left.get("status") != "recorded":
        raise RuntimeError("请先记录左臂RCM点")
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    apply_recorded_pose(model, data, left)
    bottom = data.site(left["shaft_bottom_site"]).xpos
    top = data.site(left["shaft_top_site"]).xpos
    expected = bottom + float(left["shaft_interpolation_mu"]) * (top - bottom)
    if np.linalg.norm(expected - np.asarray(left["point_world_m"])) > config["tolerance_m"]:
        raise RuntimeError(
            "RCM参考记录与新末端的杆长/轴线标记不一致。请运行 "
            "dual_arm_rcm/scripts/select_left_rcm_point.py 重新选点并保存；原记录未修改。"
        )
    return model, data, config


def add_marker(scene, point, radius, rgba) -> int:
    if scene.ngeom >= scene.maxgeom:
        raise RuntimeError("MuJoCo用户场景几何空间不足")
    index = scene.ngeom
    mujoco.mjv_initGeom(
        scene.geoms[index],
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=np.array([radius, 0.0, 0.0]),
        pos=np.asarray(point, dtype=float),
        mat=np.eye(3).reshape(9),
        rgba=np.asarray(rgba, dtype=np.float32),
    )
    scene.ngeom += 1
    return index


def simulate_substeps(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    count: int,
    controlled_dofs: np.ndarray,
    damping=CONTROL_DAMPING,
) -> int:
    maximum_contacts = 0
    for _ in range(count):
        data.qfrc_applied[:] = data.qfrc_bias
        data.qfrc_applied[controlled_dofs] -= (
            damping * data.qvel[controlled_dofs]
        )
        mujoco.mj_step(model, data)
        maximum_contacts = max(maximum_contacts, data.ncon)
    return maximum_contacts


def run_validation(controller_mode: str = "coordinated", target_delta_mm=(3.0, -2.0, 2.0)) -> None:
    target_delta = np.asarray(target_delta_mm, dtype=float) / 1000.0
    if target_delta.shape != (3,) or not np.isfinite(target_delta).all() or np.linalg.norm(target_delta) > MAX_TARGET_OFFSET_M + 1e-12:
        raise ValueError(f"测试位移必须为三个有限数值，且模长不超过{MAX_TARGET_OFFSET_M * 1000:g} mm")
    model, data, config = load_scene()
    controller = LeftRCMController(
        model, data, config["left"], controller_mode=controller_mode
    )
    print(f"控制器版本: {controller_mode}")
    initial_position, target_rotation = controller.current_tip_pose()
    target_position = initial_position + target_delta
    right_joint_ids = np.array([i for i in range(model.njnt) if model.joint(i).name.startswith("right_")])
    right_qpos_addresses = model.jnt_qposadr[right_joint_ids]
    initial_right_q = data.qpos[right_qpos_addresses].copy()

    maximum_axis_error = 0.0
    maximum_contacts = 0
    maximum_coupling_error = 0.0
    minimum_mu, maximum_mu = 1.0, 0.0
    failures = 0
    result = None
    for iteration in range(700):
        interpolation = min(1.0, (iteration + 1) / 150.0)
        filtered_target = initial_position + interpolation * target_delta
        result = controller.solve(filtered_target, target_rotation)
        if not result.success:
            failures += 1
        controller.write_actuator_targets(result.q_target)
        maximum_contacts = max(
            maximum_contacts,
            simulate_substeps(
                model,
                data,
                CONTROL_SUBSTEPS,
                controller.dof_addresses,
            ),
        )
        maximum_axis_error = max(
            maximum_axis_error,
            float(np.linalg.norm(controller.axis_error_vector())),
        )
        bottom, _, segment = controller.shaft_state()
        actual_mu = float(np.dot(controller.rcm_point - bottom, segment) / np.dot(segment, segment))
        minimum_mu, maximum_mu = min(minimum_mu, actual_mu), max(maximum_mu, actual_mu)
        for _, indices in BENDING_GROUPS:
            angles = [data.qpos[model.joint(f"left_ee_sg{i}").qposadr[0]] for i in indices]
            maximum_coupling_error = max(maximum_coupling_error, float(np.ptp(angles)))

    final_position, final_rotation = controller.current_tip_pose()
    final_orientation_error = float(np.linalg.norm(Rotation.from_matrix(target_rotation @ final_rotation.T).as_rotvec()))
    final_position_error = float(np.linalg.norm(target_position - final_position))
    final_axis_error = float(np.linalg.norm(controller.axis_error_vector()))
    right_motion = float(np.max(np.abs(
        data.qpos[right_qpos_addresses] - initial_right_q
    )))
    finite = bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all())

    print(f"目标位移: {np.round((target_position - initial_position) * 1000, 3)} mm")
    print(f"最终末端位置误差: {final_position_error * 1000:.6f} mm")
    print(f"最终RCM轴线误差: {final_axis_error * 1000:.6f} mm")
    print(f"最大RCM轴线误差: {maximum_axis_error * 1000:.6f} mm")
    print(f"最终姿态误差: {np.rad2deg(final_orientation_error):.6f} deg")
    print(f"最大段内耦合误差: {maximum_coupling_error:.3e} rad, mu范围: [{minimum_mu:.6f}, {maximum_mu:.6f}]")
    print(f"求解失败次数: {failures}")
    print(f"最大接触数: {maximum_contacts}, 右臂最大运动: {right_motion:.3e} rad")

    if not finite:
        raise RuntimeError("仿真出现非有限数值")
    if any(warning.number for warning in data.warning):
        raise RuntimeError("MuJoCo仿真出现数值警告")
    if final_orientation_error > np.deg2rad(0.5):
        raise RuntimeError("最终末端姿态误差超过0.5度")
    if maximum_coupling_error > 1e-3:
        raise RuntimeError("段内耦合误差超过0.001 rad")
    if minimum_mu < 0.0 or maximum_mu > 1.0:
        raise RuntimeError("RCM点投影移出杆轴标记段")
    if failures:
        raise RuntimeError(f"RCM优化器失败{failures}次")
    if final_position_error > 0.0005:
        raise RuntimeError("末端位置误差超过0.5 mm")
    if final_axis_error > float(config["tolerance_m"]):
        raise RuntimeError("最终RCM误差超过配置容差")
    if maximum_axis_error > 0.00035:
        raise RuntimeError("RCM瞬态误差超过0.35 mm")
    if maximum_contacts:
        raise RuntimeError("RCM运动过程中发生碰撞")
    if right_motion > 1e-10:
        raise RuntimeError("右臂在左臂RCM测试中发生运动")
    print("PASS: 左臂RCM闭环验证通过")


def run_interactive(controller_mode: str = "coordinated") -> None:
    model, data, config = load_scene()
    controller = LeftRCMController(
        model, data, config["left"], controller_mode=controller_mode
    )
    initial_position, target_rotation = controller.current_tip_pose()
    state = {
        "requested_position": initial_position.copy(),
        "filtered_position": initial_position.copy(),
        "paused": False,
    }

    def change_target(axis: int, delta: float) -> None:
        candidate = state["requested_position"].copy()
        candidate[axis] += delta
        offset = candidate - initial_position
        distance = float(np.linalg.norm(offset))
        if distance > MAX_TARGET_OFFSET_M:
            candidate = initial_position + offset * (
                MAX_TARGET_OFFSET_M / distance
            )
            print(f"目标已限制在初始末端{MAX_TARGET_OFFSET_M * 1000:g} mm半径内")
        state["requested_position"] = candidate
        print(f"末端目标: {np.round(state['requested_position'], 6)} m")

    def key_callback(keycode: int) -> None:
        if keycode in (ord("A"), ord("a")):
            change_target(0, -0.001)
        elif keycode in (ord("D"), ord("d")):
            change_target(0, 0.001)
        elif keycode in (ord("W"), ord("w")):
            change_target(1, 0.001)
        elif keycode in (ord("S"), ord("s")):
            change_target(1, -0.001)
        elif keycode in (ord("R"), ord("r")):
            change_target(2, 0.001)
        elif keycode in (ord("F"), ord("f")):
            change_target(2, -0.001)
        elif keycode in (ord("H"), ord("h")):
            current, _ = controller.current_tip_pose()
            state["requested_position"] = current.copy()
            state["filtered_position"] = current.copy()
            print("目标已重置到当前末端位置")
        elif keycode == 32:
            state["paused"] = not state["paused"]
            print("控制暂停" if state["paused"] else "控制继续")

    moving_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "left_ee_rcm_site")
    if moving_site_id >= 0:
        model.site_rgba[moving_site_id, 3] = 0.0
    rcm_point = np.asarray(config["left"]["point_world_m"], dtype=float)
    print(f"控制器版本: {controller_mode}")
    print(f"固定RCM点: {np.round(rcm_point, 9)} m")
    print(f"黄球目标范围: 初始末端位置周围{MAX_TARGET_OFFSET_M * 1000:g} mm半径")
    print("按键: A/D=X-/X+, W/S=Y+/Y-, R/F=Z+/Z-, H=重置目标, 空格=暂停")
    print("MuJoCo同名可视化快捷功能已锁定，不会再改变机械结构画面")

    with viewer.launch_passive(
        model,
        data,
        key_callback=key_callback,
        show_left_ui=False,
        show_right_ui=False,
    ) as handle:
        handle.cam.lookat[:] = rcm_point
        handle.cam.distance = 1.35
        handle.cam.azimuth = 135.0
        handle.cam.elevation = -18.0
        add_marker(handle.user_scn, rcm_point, 0.012, [1.0, 0.02, 0.02, 1.0])
        target_marker = add_marker(
            handle.user_scn,
            state["requested_position"],
            0.006,
            [1.0, 0.85, 0.05, 0.95],
        )
        locked_visual_values = handle.opt.flags[LOCKED_VISUAL_FLAGS].copy()
        locked_render_values = handle.user_scn.flags[
            LOCKED_RENDER_FLAGS
        ].copy()
        substep = 0
        last_report = time.monotonic()
        last_result = None
        while handle.is_running():
            step_start = time.perf_counter()
            if not state["paused"] and substep % CONTROL_SUBSTEPS == 0:
                target_delta = (
                    state["requested_position"] - state["filtered_position"]
                )
                target_distance = float(np.linalg.norm(target_delta))
                if target_distance > TARGET_FILTER_STEP_M:
                    target_delta *= TARGET_FILTER_STEP_M / target_distance
                state["filtered_position"] += target_delta
                last_result = controller.solve(
                    state["filtered_position"], target_rotation
                )
                controller.write_actuator_targets(last_result.q_target)
                if not last_result.success:
                    print(f"RCM求解保持当前姿态: {last_result.message}")

            data.qfrc_applied[:] = data.qfrc_bias
            data.qfrc_applied[controller.dof_addresses] -= (
                CONTROL_DAMPING * data.qvel[controller.dof_addresses]
            )
            mujoco.mj_step(model, data)
            substep += 1
            handle.user_scn.geoms[target_marker].pos[:] = state[
                "requested_position"
            ]
            # MuJoCo's passive viewer processes its built-in shortcut before
            # or alongside the Python callback.  Reassert only the six
            # conflicting visualization flags; all other viewer shortcuts and
            # mouse camera controls remain available.
            handle.opt.flags[LOCKED_VISUAL_FLAGS] = locked_visual_values
            handle.user_scn.flags[LOCKED_RENDER_FLAGS] = locked_render_values
            handle.sync()
            handle.opt.flags[LOCKED_VISUAL_FLAGS] = locked_visual_values
            handle.user_scn.flags[LOCKED_RENDER_FLAGS] = locked_render_values

            now = time.monotonic()
            if last_result is not None and now - last_report >= 1.0:
                print(
                    f"RCM误差={np.linalg.norm(controller.axis_error_vector()) * 1000:.4f} mm, "
                    f"末端误差={last_result.position_error_m * 1000:.4f} mm, "
                    f"mu={controller.mu:.4f}"
                )
                last_report = now
            remaining = model.opt.timestep - (time.perf_counter() - step_start)
            if remaining > 0:
                time.sleep(remaining)


def main() -> None:
    args = parse_args()
    if args.validate_only:
        run_validation(args.controller, args.target_delta_mm)
    else:
        run_interactive(args.controller)


if __name__ == "__main__":
    main()
