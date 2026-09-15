"""
文件作用：
    将一台 OMEGA7 和一台 OMEGA6 接入双 AUBO MuJoCo 仿真。程序读取双主手
    位姿，通过离合增量映射更新左右 TCP 目标，再由现有阻尼最小二乘控制器
    生成 12 个仿真关节位置目标。

输入：
    - Force Dimension SDK 3.17.7 与两台主手；
    - ``config/scene.json`` 中的主手分配、比例、坐标对齐和安全限幅；
    - 默认 OMEGA7 控制左臂、OMEGA6 控制右臂，按住各自主手按钮才移动。

输出：
    只更新 MuJoCo 中左右 AUBO 的 TCP 和关节状态，并在终端/控制面板显示
    离合、读取及仿真安全状态。

运行方式：
    ``python run_omega_mujoco.py``（默认开启双主手重力补偿）
    只读排查模式：``python run_omega_mujoco.py --no-gravity-compensation``

安全边界：
    本程序不包含 AUBO SDK、ADS 或真实机械臂命令。普通启动会开启两台主手
    真实电机的重力补偿；``--no-gravity-compensation`` 可禁用。关闭窗口、
    读取异常或 Ctrl+C 时会退出上下文并关闭主手力输出。
"""

from __future__ import annotations

import argparse
import json
import math
import time
from contextlib import ExitStack
from pathlib import Path

import mujoco
import numpy as np

from input_devices.omega7_reader import DEFAULT_SDK_ROOT
from picture_in_picture_viewer import PictureInPictureViewer
from run_mujoco import (
    JointPositionPanel,
    MODEL_PATH,
    SAFETY_CONFIG_PATH,
    configure_free_camera,
    configure_front_camera,
)
from simulation_safety import SimulationSafetySupervisor
from task_space_controller import TaskSpaceServo
from teleoperation.pose_mapper import GripperClutch, IncrementalPoseMapper
from teleoperation.realtime_pipeline import (
    DualMasterHapticWorker,
    HapticWorkerError,
    LoopRateMeter,
)


def _argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="双 OMEGA 主手控制双 AUBO MuJoCo 仿真")
    parser.add_argument("--sdk-root", type=Path, default=DEFAULT_SDK_ROOT, help="Force Dimension SDK 根目录")
    parser.add_argument("--indices", type=int, nargs=2, default=(0, 1), metavar=("INDEX_A", "INDEX_B"))
    gravity_group = parser.add_mutually_exclusive_group()
    gravity_group.add_argument(
        "--gravity-compensation",
        dest="gravity_compensation",
        action="store_true",
        help="开启两台真实主手电机的重力补偿（默认）",
    )
    gravity_group.add_argument(
        "--no-gravity-compensation",
        dest="gravity_compensation",
        action="store_false",
        help="只读打开主手，不输出重力补偿力",
    )
    parser.set_defaults(gravity_compensation=True)
    parser.add_argument(
        "--always-engaged",
        action="store_true",
        help="不使用按键离合；启动后主手始终控制仿真（仅用于确认按钮不可用的情况）",
    )
    return parser


def _build_mappers(config: dict) -> dict[str, IncrementalPoseMapper]:
    return {
        side: IncrementalPoseMapper(
            position_scale=config["position_scale"],
            orientation_scale=config["orientation_scale"],
            axis_alignment=np.asarray(config["axis_alignment"][side], dtype=float),
            max_translation_m=config["max_translation_per_clutch_m"],
            max_rotation_rad=math.radians(config["max_rotation_per_clutch_deg"]),
        )
        for side in ("left", "right")
    }


def main() -> int:
    args = _argument_parser().parse_args()
    complete_config = json.loads(SAFETY_CONFIG_PATH.read_text(encoding="utf-8"))
    task_config = complete_config["task_space_control"]
    teleop_config = complete_config["omega_teleoperation"]
    realtime_config = teleop_config["realtime"]
    master_for_side = {
        "left": teleop_config["left_master"],
        "right": teleop_config["right_master"],
    }
    if set(master_for_side.values()) != {"omega7", "omega6"}:
        raise SystemExit("left_master 和 right_master 必须分别使用 omega7 与 omega6，不能重复")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    safety = SimulationSafetySupervisor(model, data, complete_config["simulation_safety"])
    task_servo = TaskSpaceServo(model, data, task_config)
    mappers = _build_mappers(teleop_config)
    gripper_config = teleop_config["gripper_clutch"]
    gripper_clutches = {
        label: GripperClutch(
            engage_travel_m=gripper_config["engage_travel_m"],
            release_travel_m=gripper_config["release_travel_m"],
        )
        for label, source in teleop_config["clutch_source"].items()
        if source == "gripper"
    }
    panel = JointPositionPanel(model, data)
    panel.task_space_enabled.set(True)

    def capture_targets() -> None:
        task_servo.capture_targets()
        for mapper in mappers.values():
            mapper.release()
        panel.sync_task_target_pose(
            task_servo.target_positions(), task_servo.target_orientations_deg()
        )

    def reset_to_safe_home() -> None:
        mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)
        task_servo.capture_targets()
        safety.reset()
        for mapper in mappers.values():
            mapper.release()

    def set_task_ready_pose() -> None:
        """暂时退出末端控制，并通过关节位置控制移动到任务准备位。"""
        panel.task_space_enabled.set(False)
        panel.set_joint_targets(np.deg2rad(task_config["task_ready_joint_deg"]))
        for mapper in mappers.values():
            mapper.release()

    panel.set_safety_reset_handler(safety.reset)
    panel.set_safe_home_handler(reset_to_safe_home)
    panel.set_capture_targets_handler(capture_targets)
    panel.set_target_component_handler(task_servo.set_target_component)
    panel.set_target_orientation_handler(task_servo.set_target_orientation_component)
    panel.set_task_ready_handler(set_task_ready_pose)
    panel.sync_task_target_pose(task_servo.target_positions(), task_servo.target_orientations_deg())

    worker = DualMasterHapticWorker(
        sdk_root=args.sdk_root,
        device_indices=tuple(args.indices),
        sample_rate_hz=realtime_config["haptic_rate_hz"],
        gravity_compensation=args.gravity_compensation,
    )
    input_fault_active = False
    try:
        with ExitStack() as stack:
            stack.enter_context(worker)
            for side, master_label in master_for_side.items():
                info = worker.device_info[master_label]
                print(
                    f"{'左臂' if side == 'left' else '右臂'} <- {master_label} "
                    f"(枚举索引 {info.enumeration_index}, {info.system_name})"
                )
            if args.gravity_compensation:
                print("双主手重力补偿已在独立主手线程中启用。")
            else:
                print("主手为只读模式，不输出力。")
            print(
                f"目标频率：主手 {realtime_config['haptic_rate_hz']:.0f} Hz，"
                f"MuJoCo {1.0 / model.opt.timestep:.0f} Hz，"
                f"画面 {realtime_config['render_rate_hz']:.0f} Hz。"
            )
            print("OMEGA7：先完全张开夹爪；合拢夹爪控制左臂，重新张开后保持。")
            print("OMEGA6：按住按钮控制右臂；松开按钮后保持。")

            viewer = stack.enter_context(PictureInPictureViewer(model, data))
            panel.set_camera_handlers(
                lambda: configure_front_camera(model, viewer),
                lambda: configure_free_camera(model, viewer),
            )
            configure_free_camera(model, viewer)

            simulation_rate = LoopRateMeter()
            render_rate = LoopRateMeter()
            simulation_period = float(model.opt.timestep)
            render_period = 1.0 / float(realtime_config["render_rate_hz"])
            input_timeout = float(realtime_config["input_timeout_s"])
            max_catchup = int(realtime_config["max_simulation_catchup_steps"])
            next_simulation = time.perf_counter()
            next_render = next_simulation
            status_detail = "等待第一帧主手数据"
            input_age_s = float("inf")

            while viewer.is_running():
                if worker.error is not None:
                    raise HapticWorkerError(f"双主手后台线程异常：{worker.error}") from worker.error

                now = time.perf_counter()
                catchup_steps = 0
                while now >= next_simulation and catchup_steps < max_catchup:
                    snapshot = worker.latest()
                    group = snapshot.sample if snapshot is not None else None
                    input_age_s = (
                        now - snapshot.arrival_time_s if snapshot is not None else float("inf")
                    )
                    input_fresh = snapshot is not None and input_age_s <= input_timeout
                    input_valid = input_fresh and group is not None and group.valid
                    task_control_enabled = bool(panel.task_space_enabled.get())
                    input_fault = not input_valid or bool(safety.latched_reason)
                    status_parts: list[str] = []

                    if input_fault and not input_fault_active:
                        # 将目标冻结到故障发生时的实际 TCP，通信恢复后必须
                        # 重新接合离合，不能继续追赶故障前的旧目标。
                        task_servo.capture_targets()
                        for gripper_clutch in gripper_clutches.values():
                            gripper_clutch.reset()
                    input_fault_active = input_fault

                    if task_control_enabled and not input_fault and group is not None:
                        positions = task_servo.target_positions()
                        rotations = task_servo.target_rotation_matrices()
                        for side, mapper in mappers.items():
                            master_label = master_for_side[side]
                            sample = group.samples[master_label]
                            clutch_source = teleop_config["clutch_source"][master_label]
                            if args.always_engaged:
                                clutch = True
                            elif clutch_source == "gripper":
                                clutch = gripper_clutches[master_label].update(sample.gripper_gap_m)
                            elif clutch_source == "button":
                                clutch = sample.button_pressed
                            else:
                                raise RuntimeError(f"未知离合来源：{clutch_source}")
                            mapped = mapper.update(sample, positions[side], rotations[side], clutch)
                            if mapped is not None:
                                task_servo.set_target_pose_matrix(
                                    side, mapped.position_m, mapped.rotation_matrix
                                )
                            limit_text = ""
                            if mapped is not None and mapped.translation_limited:
                                limit_text += "-位移限幅"
                            if mapped is not None and mapped.rotation_limited:
                                limit_text += "-姿态限幅"
                            status_parts.append(
                                f"{'左' if side == 'left' else '右'}:"
                                f"{'控制' if mapper.engaged else '保持'}{limit_text}"
                            )
                    else:
                        for mapper in mappers.values():
                            mapper.release()
                        if not task_control_enabled:
                            for gripper_clutch in gripper_clutches.values():
                                gripper_clutch.reset()
                        if snapshot is None:
                            status_parts.append("等待主手数据，TCP目标已冻结")
                        elif not input_fresh:
                            status_parts.append(
                                f"主手数据超时 {input_age_s * 1000.0:.1f} ms，TCP目标已冻结"
                            )
                        elif group is not None and not group.valid:
                            status_parts.append(f"主手数据无效：{group.error_message}")
                        elif safety.latched_reason:
                            status_parts.append("仿真安全锁存，TCP目标已冻结")
                        else:
                            status_parts.append("末端控制未勾选，使用关节滑块")

                    if task_control_enabled:
                        if safety.latched_reason:
                            task_servo.sync_to_current()
                        requested_targets = task_servo.joint_targets(simulation_period)
                    else:
                        requested_targets = panel.targets
                    data.ctrl[:] = safety.limit_targets(requested_targets, simulation_period)
                    data.qfrc_applied[:] = data.qfrc_bias
                    mujoco.mj_step(model, data)
                    safety.observe()
                    simulation_rate.tick()
                    status_detail = " ".join(status_parts)
                    next_simulation += simulation_period
                    catchup_steps += 1
                    now = time.perf_counter()

                if catchup_steps >= max_catchup and now >= next_simulation:
                    # 渲染或系统调度阻塞较久时丢弃过期追赶步，避免失控式补算。
                    next_simulation = now + simulation_period

                if now >= next_render:
                    if not panel.process_events():
                        break
                    panel.sync_task_target_pose(
                        task_servo.target_positions(), task_servo.target_orientations_deg()
                    )
                    latest = worker.latest()
                    haptic_hz = latest.loop_frequency_hz if latest is not None else 0.0
                    age_text = "--" if not math.isfinite(input_age_s) else f"{input_age_s * 1000.0:.1f}"
                    panel.update_safety_status(
                        f"{safety.status_text}｜主手：{status_detail}｜"
                        f"频率 H/S/V={haptic_hz:.0f}/{simulation_rate.hz:.0f}/{render_rate.hz:.0f} Hz，"
                        f"数据龄期={age_text} ms"
                    )
                    viewer.sync()
                    render_rate.tick()
                    next_render += render_period
                    if now - next_render > 2.0 * render_period:
                        next_render = now + render_period

                sleep_until = min(next_simulation, next_render)
                remaining = sleep_until - time.perf_counter()
                if remaining > 0.0:
                    time.sleep(min(remaining, 0.001))
    except KeyboardInterrupt:
        print("\n用户结束双主手 MuJoCo 仿真。")
    except HapticWorkerError as error:
        print(f"双主手错误：{error}")
        return 1
    finally:
        try:
            panel.close()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
