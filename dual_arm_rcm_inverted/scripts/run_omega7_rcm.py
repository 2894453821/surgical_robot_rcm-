#!/usr/bin/env python3
"""One OMEGA7 controls the left surgical tool in MuJoCo, with gravity compensation."""

import argparse
import json
from pathlib import Path
import time

import mujoco
from mujoco import viewer
import numpy as np
from scipy.spatial.transform import Rotation

from left_rcm_controller import LeftRCMController
from run_left_rcm_control import load_scene, add_marker, CONTROL_DAMPING, CONTROL_SUBSTEPS
from omega7_teleop import SingleOmegaWorker, OmegaTargets, Omega7Error, DEFAULT_SDK_ROOT
from rcm_diagnostics import RCMDiagnostics

CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "omega7_decoupled.json"


def hold_joints(model, data, controller):
    mujoco.mj_forward(model, data)
    data.ctrl[:] = data.actuator_length
    controller.previous_step.fill(0)


class ControlTargetRamp:
    """Spread each 100 Hz position command across the physics substeps."""

    def __init__(self, data, actuator_ids, substeps=CONTROL_SUBSTEPS):
        self.data, self.ids, self.substeps = data, actuator_ids, substeps
        self.cancel()

    def cancel(self):
        self.start = self.target = self.data.ctrl[self.ids].copy()
        self.progress = self.substeps

    def set_target(self, target):
        self.start = self.data.ctrl[self.ids].copy()
        self.target = np.asarray(target).copy()
        self.progress = 0

    def advance(self):
        self.progress = min(self.progress + 1, self.substeps)
        self.data.ctrl[self.ids] = self.start + (self.target - self.start) * (self.progress / self.substeps)


def main(default_control_mode="decoupled", default_config=CONFIG_PATH):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=default_config)
    parser.add_argument("--sdk-root", type=Path, default=DEFAULT_SDK_ROOT)
    parser.add_argument("--no-gravity-compensation", action="store_true")
    parser.add_argument("--control-mode", choices=("coordinated", "decoupled"), default=default_control_mode)
    parser.add_argument("--rcm-debug", action="store_true", help="解耦限速诊断：逐周期采集，每秒汇总打印")
    parser.add_argument("--rcm-debug-log", type=Path, help="逐控制周期JSONL日志路径，同时启用解耦诊断")
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    print(f"版本：{config.get('version_name', '自定义')}；配置：{args.config.resolve()}")
    if args.no_gravity_compensation:
        config["gravity_compensation"] = False
    model, data, rcm_config = load_scene()
    decoupled = args.control_mode == "decoupled"
    debug = args.rcm_debug or args.rcm_debug_log is not None
    if debug and not decoupled:
        parser.error("RCM限速诊断仅支持 --control-mode decoupled")
    if decoupled:
        from decoupled_rcm_controller import DecoupledRCMController, DecoupledOmegaTargets
        controller = DecoupledRCMController(model, data, rcm_config["left"], config.get("decoupled_reference_extension_m", 0.1), response_config=config)
        controller.set_wrist_speed(config.get("decoupled_wrist_speed_deg_s", 120.))
    else:
        controller = LeftRCMController(model, data, rcm_config["left"])
    controller.orientation_tracking_gain = config.get("orientation_tracking_gain", 0.16)
    controller.allocation_smoothing = config.get("allocation_smoothing", 0.0)
    ramp_substeps = config.get("decoupled_command_ramp_substeps", CONTROL_SUBSTEPS) if decoupled else CONTROL_SUBSTEPS
    if decoupled and controller.unlimited_commands:
        ramp_substeps = 1
    if type(ramp_substeps) is not int or not 1 <= ramp_substeps <= CONTROL_SUBSTEPS:
        parser.error(f"decoupled_command_ramp_substeps must be an integer in [1, {CONTROL_SUBSTEPS}]")
    command_ramp = ControlTargetRamp(data, controller.actuator_ids, substeps=ramp_substeps)
    targets = DecoupledOmegaTargets(config, controller) if decoupled else OmegaTargets(config, *controller.current_tip_pose())
    if decoupled and controller.unlimited_commands:
        config = targets.config
    if debug:
        controller.diagnostics_enabled = targets.diagnostics_enabled = True
    state = {"paused": False, "quit": False,
             "rotation_only": targets.rotation_only, "mode_changed": False}

    def key_callback(key):
        if key == 32:
            state["paused"] = not state["paused"]
            print("暂停；张开夹爪后再接合" if state["paused"] else "继续；请张开夹爪再合拢")
        elif key in (ord("Q"), ord("q")):
            state["quit"] = True
        elif key in (ord("T"), ord("t")):
            state["rotation_only"] = not state["rotation_only"]
            state["mode_changed"] = True
            print(("只转腕模式：固定刚性杆目标" if decoupled and state["rotation_only"] else
                   "解耦模式：XYZ控制刚性杆，腕部直映末端" if decoupled else
                   "只转腕模式：固定尖端位置目标" if state["rotation_only"] else "六维模式：XYZ与姿态同时控制") + "；请张开夹爪再合拢")

    # Open the viewer before starting the force thread, so a slow GUI startup
    # cannot trigger its consumer heartbeat timeout.
    with viewer.launch_passive(model, data, key_callback=key_callback,
                               show_left_ui=False, show_right_ui=False) as handle, RCMDiagnostics(debug, args.rcm_debug_log) as diagnostics:
        handle.cam.lookat[:] = controller.rcm_point
        handle.cam.distance, handle.cam.azimuth, handle.cam.elevation = 1.0, 135, -18
        transparency_flag = mujoco.mjtVisFlag.mjVIS_TRANSPARENT
        original_transparency = handle.opt.flags[transparency_flag]
        add_marker(handle.user_scn, controller.rcm_point, 0.009, [1, 0.02, 0.02, 1])
        target_marker = add_marker(handle.user_scn, targets.position, 0.003, [1, 0.85, 0.05, 1])
        # ===== RCM关键点可视化 =====
        # bottom_id = mujoco.mj_name2id(
        #     model, mujoco.mjtObj.mjOBJ_SITE, "left_ee_cyl_bottom"
        # )
        # top_id = mujoco.mj_name2id(		
        #     model, mujoco.mjtObj.mjOBJ_SITE, "left_ee_cyl_top"
        # )
        # tip_id = mujoco.mj_name2id(
        #     model, mujoco.mjtObj.mjOBJ_SITE, "left_ee_ee_site"
        # )

        # bottom_pos = data.site_xpos[bottom_id].copy()
        # top_pos = data.site_xpos[top_id].copy()
        # tip_pos = data.site_xpos[tip_id].copy()

        # shaft_dir = top_pos - bottom_pos
        # shaft_dir /= np.linalg.norm(shaft_dir)

        # virtual_ref = (
        #     top_pos
        #     + controller.reference_extension_m * shaft_dir
        # )

        # # 绿色：shaft bottom
        # shaft_bottom_marker = add_marker(
        #     handle.user_scn, bottom_pos, 0.006,
        #     [0.0, 1.0, 0.0, 1.0]
        # )

        # # 红色：shaft top
        # shaft_top_marker = add_marker(
        #     handle.user_scn, top_pos, 0.006,
        #     [1.0, 0.0, 0.0, 1.0]
        # )

        # # 黄色：虚拟参考点
        # virtual_ref_marker = add_marker(
        #     handle.user_scn, virtual_ref, 0.006,
        #     [1.0, 1.0, 0.0, 1.0]
        # )

        # # 橙色：真实末端 tip
        # physical_tip_marker = add_marker(
        #     handle.user_scn, tip_pos, 0.006,
        #     [1.0, 0.45, 0.0, 1.0]
        # )


                
        axis_markers = [add_marker(handle.user_scn, targets.position, 0.001, color)
                        for color in ([] if decoupled else ([1, 0, 0, 1], [0, 1, 0, 1], [0, 0.3, 1, 1]))]
        try:
            with SingleOmegaWorker(config, args.sdk_root) as worker:
                print(f"已接入 {worker.info['name']}，序列号 {worker.info['serial']} -> 左臂RCM")
                if decoupled:
                    if controller.unlimited_commands:
                        print("无软件运动限幅仿真：限速、目标范围、RCM误差停止、joint/line/mu指令边界均关闭；机械限位、力限值、离合与故障退出仍有效。")
                    print(f"解耦：XYZ控制杆轴虚拟参考点（top前方{controller.reference_extension_m * 1000:g} mm）；主手局部x/y/z转动→xz/第二段odd/even。第一段保持；不控制尖端位姿。")
                    print(f"末端转角比例={targets.rotation_scale.tolist()}；转腕指令限速={config.get('decoupled_wrist_speed_deg_s', 120.):g}°/s（弯曲按整段计算）。")
                    print(f"杆目标限速={config['translation_step_m'] / (model.opt.timestep * CONTROL_SUBSTEPS) * 1000:g} mm/s；位置增益={controller.position_gain:g}，参考点单步修正上限={controller.maximum_reference_step_m * 1000:g} mm。")
                    print(f"RCM渐进降速已关闭；恢复阈值={controller.rcm_recovery_m * 1000:g} mm，超出后停止平移任务并优先纠偏。")
                    print(f"关节指令在{ramp_substeps}个物理步内送达；控制周期仍为{model.opt.timestep * CONTROL_SUBSTEPS * 1000:g} ms。")
                    if not controller.unlimited_commands:
                        print(f"AUBO/line指令增量倍率={controller.rigid_step_scale:g}；mu增量及关节位置范围保持原值。")
                print(f"平移比例={config['position_scale']}，目标半径={config['max_target_translation_m'] * 1000:g} mm")
                if not decoupled:
                    print(f"旋转比例={config['orientation_scale']}")
                    print(f"目标转角上限={config['max_target_rotation_deg']:g}°，目标转动限速={config['rotation_step_deg'] / (model.opt.timestep * CONTROL_SUBSTEPS):g}°/s")
                print("先张开夹爪再合拢控制；张开保持。T切换只转腕/六维模式，空格暂停，Q退出关闭力输出。")
                print("主手重力补偿已请求开启；终端持续显示设备 FORCE/GRAVITY 实际状态。" if config["gravity_compensation"] else "主手只读模式")
                last_report = last_render = time.perf_counter()
                substep, was_active = 0, False
                next_step = time.perf_counter()
                control_count, overruns = 0, 0
                simulation_at_report = data.time
                solve_times = []
                while handle.is_running() and not state["quit"]:
                    time.sleep(max(0, next_step - time.perf_counter()))
                    begin = time.perf_counter()
                    snapshot = worker.latest()
                    if worker.error:
                        raise Omega7Error(str(worker.error))
                    if snapshot is not None and begin - snapshot[0].timestamp_s > config["input_timeout_s"]:
                        raise Omega7Error("主手样本超时，保持机器人并关闭主手力输出")
                    if substep % CONTROL_SUBSTEPS == 0:
                        control_count += 1
                        if debug:
                            diagnostics.tick(begin)
                        if state["mode_changed"]:
                            targets.rotation_only = state["rotation_only"]
                            targets.need_release = True
                            targets.hold(*controller.current_tip_pose())
                            hold_joints(model, data, controller)
                            command_ramp.cancel()
                            state["mode_changed"] = False
                        active = False
                        mapping_start = time.perf_counter() if debug else 0.
                        if snapshot is not None:
                            active = targets.update(snapshot[0], *controller.current_tip_pose(), paused=state["paused"])
                        if debug:
                            mapping_ms = (time.perf_counter() - mapping_start) * 1000
                            if not active:
                                diagnostics.inactive()
                        if active:
                            controller.prefer_master_motion(targets.translation_input, targets.rotation_input)
                            solve_start = time.perf_counter()
                            result = controller.solve(targets.position, targets.rotation)
                            solve_times.append(time.perf_counter() - solve_start)
                            if debug:
                                diagnostics.begin(controller, targets, result, solve_times[-1] * 1000,
                                                  mapping_ms, (begin - snapshot[0].timestamp_s) * 1000)
                            if not result.success:
                                targets.need_release = True
                                targets.hold(*controller.current_tip_pose())
                                active = False
                                print(f"RCM求解暂停，请张开夹爪再接合: {result.message}")
                            else:
                                command_ramp.set_target(result.q_target)
                        if was_active and not active:
                            hold_joints(model, data, controller)
                            command_ramp.cancel()
                        was_active = active
                    command_ramp.advance()
                    data.qfrc_applied[:] = data.qfrc_bias
                    data.qfrc_applied[controller.dof_addresses] -= getattr(controller, "damping", CONTROL_DAMPING) * data.qvel[controller.dof_addresses]
                    physics_start = time.perf_counter() if debug else 0.
                    mujoco.mj_step(model, data)
                    if debug and diagnostics.pending is not None:
                        diagnostics.pending['physics_ms'] += (time.perf_counter() - physics_start) * 1000
                    substep += 1
                    if debug and substep % CONTROL_SUBSTEPS == 0:
                        diagnostics.finish(controller, command_ramp)
                    if not np.isfinite(data.qpos).all() or any(w.number for w in data.warning):
                        raise RuntimeError("仿真出现数值异常，停止主从控制")
                    if data.ncon:
                        raise RuntimeError("仿真出现接触，停止主从控制")
                    now = time.perf_counter()
                    if now - last_render >= 1 / 60:
                        # # ===== 更新RCM关键点 =====
                        # bottom_pos = data.site_xpos[bottom_id].copy()
                        # top_pos = data.site_xpos[top_id].copy()
                        # tip_pos = data.site_xpos[tip_id].copy()

                        # shaft_dir = top_pos - bottom_pos
                        # shaft_dir /= np.linalg.norm(shaft_dir)

                        # virtual_ref = (
                        #     top_pos
                        #     + controller.reference_extension_m * shaft_dir
                        # )

                        # handle.user_scn.geoms[shaft_bottom_marker].pos[:] = bottom_pos
                        # handle.user_scn.geoms[shaft_top_marker].pos[:] = top_pos
                        # handle.user_scn.geoms[virtual_ref_marker].pos[:] = virtual_ref
                        # handle.user_scn.geoms[physical_tip_marker].pos[:] = tip_pos
                        
                        handle.user_scn.geoms[target_marker].pos[:] = targets.requested_position
                        for axis, marker in enumerate(axis_markers):
                            handle.user_scn.geoms[marker].pos[:] = targets.requested_position + 0.008 * targets.requested_rotation[:, axis]
                        handle.opt.flags[transparency_flag] = original_transparency
                        handle.sync()
                        handle.opt.flags[transparency_flag] = original_transparency
                        last_render = now
                    if now - last_report >= 1 and snapshot is not None:
                        sample, arrival, rate, status = snapshot
                        position, rotation = controller.current_tip_pose()
                        orientation_error = np.linalg.norm(Rotation.from_matrix(targets.requested_rotation @ rotation.T).as_rotvec())
                        filtered_error = np.linalg.norm(Rotation.from_matrix(targets.rotation @ rotation.T).as_rotvec())
                        elapsed = now - last_report
                        solve_ms = 1000 * np.mean(solve_times) if solve_times else 0.0
                        tracking = (f"杆参考点误差={np.linalg.norm(targets.requested_position - position) * 1000:.3f} mm "
                                    f"目标限速积压={np.linalg.norm(targets.requested_position - targets.position) * 1000:.3f} mm "
                                    f"末端关节误差={np.rad2deg(np.max(np.abs(controller.endpoint_target - controller.read_q()[7:]))):.2f} deg "
                                    f"腕输入xyz(deg)={np.round(np.rad2deg(targets.wrist_relative), 1).tolist()} "
                                    f"腕目标roll/pitch/yaw(deg)={np.round(np.rad2deg(controller.endpoint_target[[0, 3, 4]] * [1, 5, 5]), 1).tolist()} "
                                    f"腕实际roll/pitch/yaw(deg)={np.round(np.rad2deg(controller.read_q()[[7, 10, 11]] * [1, 5, 5]), 1).tolist()} "
                                    if decoupled else
                                    f"尖端误差={np.linalg.norm(targets.requested_position - position) * 1000:.3f} mm "
                                    f"姿态误差={np.rad2deg(orientation_error):.2f} deg "
                                    f"滤波后姿态误差={np.rad2deg(filtered_error):.2f} deg ")
                        print(f"离合={'接合' if targets.engaged else '保持'} "
                              f"模式={'解耦-' if decoupled else ''}{'只转腕' if targets.rotation_only else '六维'} "
                              f"RCM={np.linalg.norm(controller.axis_error_vector()) * 1000:.4f} mm "
                              f"{tracking}"
                              f"控制={control_count / elapsed:.0f} Hz 仿真实时率={(data.time - simulation_at_report) / elapsed:.2f} "
                              f"求解={solve_ms:.2f} ms 超时重同步={overruns} "
                              f"样本年龄={(now - sample.timestamp_s) * 1000:.1f} ms "
                              f"主手={rate:.0f} Hz FORCE={status[5]} GRAVITY={status[10]}")
                        last_report = now
                        simulation_at_report = data.time
                        control_count, overruns = 0, 0
                        solve_times.clear()
                    next_step += model.opt.timestep
                    finish = time.perf_counter()
                    if finish - next_step > model.opt.timestep * CONTROL_SUBSTEPS:
                        next_step = finish
                        overruns += 1
        finally:
            hold_joints(model, data, controller)
            print("主从控制已退出；主手线程已执行清理，若关闭失败会显示具体错误。")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
