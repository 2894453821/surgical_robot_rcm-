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


def main(default_control_mode="decoupled", default_config=CONFIG_PATH,
         control_side="left", hardware_adapter=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=default_config)
    parser.add_argument("--sdk-root", type=Path, default=DEFAULT_SDK_ROOT)
    parser.add_argument("--no-gravity-compensation", action="store_true")
    parser.add_argument("--control-mode", choices=("coordinated", "decoupled"), default=default_control_mode)
    parser.add_argument("--rcm-debug", action="store_true", help="解耦限速诊断：逐周期采集，每秒汇总打印")
    parser.add_argument("--rcm-debug-log", type=Path, help="逐控制周期JSONL日志路径，同时启用解耦诊断")
    parser.add_argument("--reference-extension-m", type=float, default=None,
                        help="杆轴虚拟参考点相对 shaft top 的延伸长度（米，仅启动时设置）")
    parser.add_argument("--hardware-target-lead-scale", type=float, default=1.0,
                        help="真机目标领先范围倍率 [1, 2]，不改变驱动命令速度限制")
    parser.add_argument("--no-hardware-target-ramp", action="store_true",
                        help="真机取消主手平移目标斜坡，保留工作范围、RCM协调求解和关节领先边界")
    args = parser.parse_args()
    if not np.isfinite(args.hardware_target_lead_scale) or not 1 <= args.hardware_target_lead_scale <= 2:
        parser.error("hardware-target-lead-scale must be in [1, 2]")
    if (args.hardware_target_lead_scale != 1 or args.no_hardware_target_ramp) and (hardware_adapter is None or args.control_mode != "decoupled"):
        parser.error("hardware-target-lead-scale requires the measured-feedback hardware RCM path")
    config = json.loads(args.config.read_text())
    if args.reference_extension_m is not None:
        if not np.isfinite(args.reference_extension_m) or args.reference_extension_m < 0:
            parser.error("reference-extension-m must be finite and nonnegative")
        config["decoupled_reference_extension_m"] = args.reference_extension_m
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
        controller = DecoupledRCMController(
            model, data, rcm_config[control_side],
            config.get("decoupled_reference_extension_m", 0.1),
            response_config=config, side=control_side)
        controller.set_wrist_speed(config.get("decoupled_wrist_speed_deg_s", 120.))
    else:
        controller = LeftRCMController(
            model, data, rcm_config[control_side], side=control_side)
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
    if hardware_adapter is not None:
        from hardware_rcm_runtime import run_hardware_loop, configure_hardware_response
        # Hardware traces must include stop-latch diagnostics even when the
        # console debug flag is not explicitly supplied.
        targets.diagnostics_enabled = True
        if decoupled:
            configure_hardware_response(controller, targets, args.hardware_target_lead_scale,
                                        not args.no_hardware_target_ramp)
            print(f"真机响应：平移目标斜坡={'关闭' if args.no_hardware_target_ramp else '开启'}；"
                  f"笛卡尔修正上限={controller.maximum_reference_step_m * 1000:g} mm；"
                  f"关节领先倍率={controller.hardware_target_lead_scale:g}", flush=True)
        run_hardware_loop(model, data, controller, targets, config,
                          args.sdk_root, hardware_adapter, debug=debug)
        return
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
            print(("只转腕模式：固定平移目标" if decoupled and state["rotation_only"] else
                   "解耦模式：XYZ控制所选参考点，腕部直映末端" if decoupled else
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
                if hardware_adapter is not None:
                    hardware_adapter.start(model, data, controller)
                print(f"已接入 {worker.info['name']}，序列号 {worker.info['serial']} -> {control_side}臂RCM")
                if decoupled:
                    if controller.unlimited_commands:
                        active_outer_limits = []
                        if controller.limit_master_targets:
                            active_outer_limits.append("主手目标范围/变化速度")
                        if controller.limit_wrist_commands:
                            active_outer_limits.append("腕部目标速度")
                        outer_text = ("、".join(active_outer_limits)
                                      if active_outer_limits else "无")
                        print(
                            "RCM求解保持无限制迁移版本；外围限制="
                            f"{outer_text}。RCM误差停止及joint/line/mu求解边界仍关闭；"
                            "机械限位、力限值、离合与故障退出有效。")
                    reference_label = ("模型柔性尖端（随当前弯曲状态计算）"
                                       if controller.reference_mode == "continuum_tip" else
                                       f"杆轴虚拟参考点（top前方{controller.reference_extension_m * 1000:g} mm）")
                    print(f"解耦：XYZ参考点为{reference_label}；主手局部x/y/z转动→xz/第二段odd/even。第一段保持；转腕独立映射，不求解尖端姿态。")
                    print(f"末端转角比例={targets.rotation_scale.tolist()}；转腕指令限速={config.get('decoupled_wrist_speed_deg_s', 120.):g}°/s（弯曲按整段计算）。")
                    print(f"杆目标限速={config['translation_step_m'] / (model.opt.timestep * CONTROL_SUBSTEPS) * 1000:g} mm/s；位置增益={controller.position_gain:g}，参考点单步修正上限={controller.maximum_reference_step_m * 1000:g} mm。")
                    print(f"RCM渐进降速已关闭；恢复阈值={controller.rcm_recovery_m * 1000:g} mm，超出后停止平移任务并优先纠偏。")
                    print(f"关节指令在{ramp_substeps}个物理步内送达；控制周期仍为{model.opt.timestep * CONTROL_SUBSTEPS * 1000:g} ms。")
                    if not controller.unlimited_commands:
                        print(f"AUBO/line指令增量倍率={controller.rigid_step_scale:g}；mu增量及关节位置范围保持原值。")
                if "forward_position_scale" in config:
                    print(f"主手X前后比例={config['forward_position_scale']:g}，范围±{config['max_forward_translation_m'] * 1000:g} mm；"
                          f"横向比例={config['position_scale']:g}，横向范围半径={config['max_target_translation_m'] * 1000:g} mm")
                else:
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

                                # ===== timing diagnostics =====
                timing_rows = []
                timing_cycle = dict(
                    sleep_ms=0.0,
                    feedback_ms=0.0,
                    mapping_ms=0.0,
                    solve_ms=0.0,
                    publish_ms=0.0,
                    physics_ms=0.0,
                    render_ms=0.0,
                )
                timing_control_begin = None

                print(
                    f"时序目标：MuJoCo timestep={model.opt.timestep * 1000:.3f} ms "
                    f"({1.0 / model.opt.timestep:.1f} Hz)，"
                    f"RCM周期={model.opt.timestep * CONTROL_SUBSTEPS * 1000:.3f} ms "
                    f"({1.0 / (model.opt.timestep * CONTROL_SUBSTEPS):.1f} Hz)。"
                )
                while handle.is_running() and not state["quit"]:


                    sleep_start = time.perf_counter()
                    time.sleep(max(0, next_step - sleep_start))
                    begin = time.perf_counter()
                    timing_cycle["sleep_ms"] += (begin - sleep_start) * 1000


                    snapshot = worker.latest()
                    if worker.error:
                        raise Omega7Error(str(worker.error))
                    if snapshot is not None and begin - snapshot[0].timestamp_s > config["input_timeout_s"]:
                        raise Omega7Error("主手样本超时，保持机器人并关闭主手力输出")




                    if substep % CONTROL_SUBSTEPS == 0:
                        if timing_control_begin is not None:
                            row = dict(timing_cycle)
                            row["period_ms"] = (begin - timing_control_begin) * 1000
                            timing_rows.append(row)
                            timing_cycle = dict(
                                sleep_ms=0.0,
                                feedback_ms=0.0,
                                mapping_ms=0.0,
                                solve_ms=0.0,
                                publish_ms=0.0,
                                physics_ms=0.0,
                                render_ms=0.0,
                            )
                        timing_control_begin = begin

                        control_count += 1

                        feedback_start = time.perf_counter()
                        if hardware_adapter is not None:
                            hardware_adapter.sync_feedback(model, data, controller)
                        timing_cycle["feedback_ms"] += (
                            time.perf_counter() - feedback_start
                        ) * 1000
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
                        mapping_start = time.perf_counter()
                        if snapshot is not None:
                            active = targets.update(
                                snapshot[0], *controller.current_tip_pose(),
                                paused=state["paused"])
                        mapping_ms = (time.perf_counter() - mapping_start) * 1000
                        timing_cycle["mapping_ms"] += mapping_ms
                        if debug and not active:
                            diagnostics.inactive()
                        if active:
                            controller.prefer_master_motion(targets.translation_input, targets.rotation_input)
                            solve_start = time.perf_counter()
                            result = controller.solve(targets.position, targets.rotation)
                            solve_elapsed = time.perf_counter() - solve_start
                            solve_times.append(solve_elapsed)
                            timing_cycle["solve_ms"] += solve_elapsed * 1000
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
                        publish_start = time.perf_counter()
                        if hardware_adapter is not None:
                            if active:
                                hardware_adapter.publish_target(result.q_target[:6])
                            else:
                                hardware_adapter.publish_target(
                                    controller.read_q()[:6])
                        timing_cycle["publish_ms"] += (
                            time.perf_counter() - publish_start
                        ) * 1000
                        was_active = active
                    command_ramp.advance()
                    data.qfrc_applied[:] = data.qfrc_bias
                    data.qfrc_applied[controller.dof_addresses] -= getattr(controller, "damping", CONTROL_DAMPING) * data.qvel[controller.dof_addresses]
                    physics_start = time.perf_counter()
                    mujoco.mj_step(model, data)
                    physics_elapsed_ms = (
                        time.perf_counter() - physics_start
                    ) * 1000
                    timing_cycle["physics_ms"] += physics_elapsed_ms
                    if debug and diagnostics.pending is not None:
                        diagnostics.pending['physics_ms'] += physics_elapsed_ms
                    substep += 1
                    if debug and substep % CONTROL_SUBSTEPS == 0:
                        diagnostics.finish(controller, command_ramp)
                    if not np.isfinite(data.qpos).all() or any(w.number for w in data.warning):
                        raise RuntimeError("仿真出现数值异常，停止主从控制")
                    if data.ncon:
                        raise RuntimeError("仿真出现接触，停止主从控制")
                    now = time.perf_counter()
                    # if now - last_render >= 1 / 60:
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



# 真机模式下暂时完全关闭 MuJoCo viewer 同步，
# 避免 handle.sync() 阻塞 AUBO 实时控制循环。
                    if hardware_adapter is None and now - last_render >= 1 / 60:
                        handle.user_scn.geoms[target_marker].pos[:] = targets.requested_position

                        for axis, marker in enumerate(axis_markers):
                            handle.user_scn.geoms[marker].pos[:] = (
                                targets.requested_position
                                + 0.008 * targets.requested_rotation[:, axis]
                            )

                        handle.opt.flags[transparency_flag] = original_transparency

                        render_start = time.perf_counter()
                        handle.sync()
                        timing_cycle["render_ms"] += (
                            time.perf_counter() - render_start
                        ) * 1000

                        handle.opt.flags[transparency_flag] = original_transparency
                        last_render = now


                    if now - last_report >= 1 and snapshot is not None:
                        sample, arrival, rate, status = snapshot
                        position, rotation = controller.current_tip_pose()
                        orientation_error = np.linalg.norm(Rotation.from_matrix(targets.requested_rotation @ rotation.T).as_rotvec())
                        filtered_error = np.linalg.norm(Rotation.from_matrix(targets.rotation @ rotation.T).as_rotvec())
                        elapsed = now - last_report
                        solve_ms = 1000 * np.mean(solve_times) if solve_times else 0.0
                        tracking = (f"平移参考点误差={np.linalg.norm(targets.requested_position - position) * 1000:.3f} mm "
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
                        if timing_rows:
                            keys = (
                                "period_ms",
                                "sleep_ms",
                                "feedback_ms",
                                "mapping_ms",
                                "solve_ms",
                                "publish_ms",
                                "physics_ms",
                                "render_ms",
                            )
                            arrays = {
                                key: np.asarray(
                                    [row[key] for row in timing_rows],
                                    dtype=float,
                                )
                                for key in keys
                            }

                            accounted = sum(
                                arrays[key]
                                for key in keys
                                if key != "period_ms"
                            )
                            other = np.maximum(
                                0.0,
                                arrays["period_ms"] - accounted,
                            )

                            def timing_text(values):
                                return (
                                    f"{np.mean(values):.2f}/"
                                    f"{np.percentile(values, 95):.2f}/"
                                    f"{np.max(values):.2f}"
                                )

                            print(
                                "[时序 mean/P95/max ms] "
                                f"周期={timing_text(arrays['period_ms'])} "
                                f"sleep={timing_text(arrays['sleep_ms'])} "
                                f"feedback={timing_text(arrays['feedback_ms'])} "
                                f"mapping={timing_text(arrays['mapping_ms'])} "
                                f"solve={timing_text(arrays['solve_ms'])} "
                                f"publish={timing_text(arrays['publish_ms'])} "
                                f"physics(5step)={timing_text(arrays['physics_ms'])} "
                                f"render={timing_text(arrays['render_ms'])} "
                                f"other={timing_text(other)}"
                            )
                        last_report = now
                        simulation_at_report = data.time
                        control_count, overruns = 0, 0
                        solve_times.clear()
                        timing_rows.clear()
                    next_step += model.opt.timestep
                    finish = time.perf_counter()
                    if finish - next_step > model.opt.timestep * CONTROL_SUBSTEPS:
                        next_step = finish
                        overruns += 1
        finally:
            if hardware_adapter is not None:
                hardware_adapter.close()
            hold_joints(model, data, controller)
            print("主从控制已退出；主手线程已执行清理，若关闭失败会显示具体错误。")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
