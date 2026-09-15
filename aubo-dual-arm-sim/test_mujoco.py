import json
from pathlib import Path

import mujoco
import numpy as np

from simulation_safety import SimulationSafetySupervisor
from task_space_controller import TaskSpaceServo


root = Path(__file__).resolve().parent
model = mujoco.MjModel.from_xml_path(str(root / "models" / "mujoco" / "dual_i5h_side_mount.xml"))
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
safety_config = json.loads((root / "config" / "scene.json").read_text(encoding="utf-8"))["simulation_safety"]
task_space_config = json.loads((root / "config" / "scene.json").read_text(encoding="utf-8"))["task_space_control"]
assert model.nq == 12, model.nq
assert model.nu == 12, model.nu
assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "left_tcp") >= 0
assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "right_tcp") >= 0
assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "front_view") >= 0
for frame_name in ("left_tcp", "right_tcp", "left_target", "right_target"):
    for axis_name in ("x", "y", "z"):
        assert mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_SITE, f"{frame_name}_axis_{axis_name}"
        ) >= 0, f"Missing visual coordinate axis: {frame_name} {axis_name}"
floor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
assert model.geom_matid[floor_id] >= 0, "Floor must use the checkerboard material"
assert model.actuator_ctrlrange.shape == (12, 2)
assert all(low < 0 < high for low, high in model.actuator_ctrlrange)
keepout_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "keepout_central_column_clearance")
assert keepout_id >= 0, "Keep-out volume is missing from the scene"
assert model.geom_contype[keepout_id] == 0, "Keep-out volume must not create physical contacts"
left_mass = sum(
    model.body_mass[body_id]
    for body_id in range(model.nbody)
    if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or "").startswith("left_")
)
right_mass = sum(
    model.body_mass[body_id]
    for body_id in range(model.nbody)
    if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or "").startswith("right_")
)
assert 23.5 < left_mass < 24.5, left_mass
assert 23.5 < right_mass < 24.5, right_mass
for _ in range(100):
    data.ctrl[:] = 0.0
    mujoco.mj_step(model, data)
assert all(abs(value) < 1e6 for value in data.qpos)
for _ in range(2_000):
    data.ctrl[:] = 0.0
    mujoco.mj_step(model, data)
assert max(abs(value) for value in data.qvel) < 1e-3, "Home pose did not settle"
assert data.ncon == 0, "Adjacent robot links must not collide at their joint interfaces"
data.ctrl[:] = 0.0
data.ctrl[0] = 0.10
for _ in range(250):
    mujoco.mj_step(model, data)
assert data.qpos[0] > 0.001, "Joint position actuator did not move J1"
gravity_held = mujoco.MjData(model)
for _ in range(2_000):
    gravity_held.ctrl[:] = 0.0
    gravity_held.qfrc_applied[:] = gravity_held.qfrc_bias
    mujoco.mj_step(model, gravity_held)
assert max(abs(value) for value in gravity_held.qpos) < 1e-5, "Gravity compensation did not hold home pose"
safety = SimulationSafetySupervisor(model, data, safety_config)
limited = safety.limit_targets(np.full(model.nu, 1.0), model.opt.timestep)
first_step_bound = safety.max_acceleration * model.opt.timestep**2
assert np.all(np.abs(limited - data.qpos[safety.qpos_addresses]) <= first_step_bound + 1e-12)
left_tcp = safety.tcp_sites["left"]
data.site_xpos[left_tcp] = safety_config["tcp_keepout_boxes"][0]["center_xyz"]
safety.observe()
assert safety.latched_reason and "禁区" in safety.latched_reason, safety.latched_reason
assert np.allclose(safety.limit_targets(np.full(model.nu, -1.0), model.opt.timestep), safety.commanded)
task_data = mujoco.MjData(model)
mujoco.mj_forward(model, task_data)
task_servo = TaskSpaceServo(model, task_data, task_space_config)
mujoco.mj_forward(model, task_data)
at_current_tcp = task_servo.joint_targets(model.opt.timestep)
assert np.allclose(at_current_tcp, task_data.qpos[task_servo.qpos_addresses])
task_data.mocap_pos[task_servo.target_mocap_ids["left"]][2] += 0.05
task_target = task_servo.joint_targets(model.opt.timestep)
assert np.linalg.norm(task_target[:6] - task_data.qpos[task_servo.qpos_addresses][:6]) > 1e-6
ready_data = mujoco.MjData(model)
mujoco.mj_forward(model, ready_data)
ready_safety = SimulationSafetySupervisor(model, ready_data, safety_config)
ready_targets = np.deg2rad(task_space_config["task_ready_joint_deg"])
for _ in range(3_000):
    ready_data.ctrl[:] = ready_safety.limit_targets(ready_targets, model.opt.timestep)
    ready_data.qfrc_applied[:] = ready_data.qfrc_bias
    mujoco.mj_step(model, ready_data)
    ready_safety.observe()
assert ready_safety.latched_reason is None, ready_safety.latched_reason
ready_servo = TaskSpaceServo(model, ready_data, task_space_config)
mujoco.mj_forward(model, ready_data)
ready_servo.data.mocap_pos[ready_servo.target_mocap_ids["left"]][0] += 0.03
assert np.linalg.norm(ready_servo.joint_targets(model.opt.timestep)[:6] - ready_data.qpos[ready_servo.qpos_addresses][:6]) > 1e-6
orientation_servo = TaskSpaceServo(model, ready_data, task_space_config)
mujoco.mj_forward(model, ready_data)
original_position = orientation_servo.target_positions()["left"]
original_rotation = orientation_servo.target_rotation_matrices()["left"]
matrix_target_position = original_position + np.array([0.001, -0.002, 0.003])
orientation_servo.set_target_pose_matrix("left", matrix_target_position, original_rotation)
np.testing.assert_allclose(orientation_servo.target_positions()["left"], matrix_target_position)
np.testing.assert_allclose(orientation_servo.target_rotation_matrices()["left"], original_rotation, atol=1e-7)
left_rpy = orientation_servo.target_orientations_deg()["left"]
orientation_servo.set_target_orientation_component("left", 0, left_rpy[0] + 5.0)
assert np.linalg.norm(
    orientation_servo.joint_targets(model.opt.timestep)[:6] - ready_data.qpos[orientation_servo.qpos_addresses][:6]
) > 1e-6, "A Roll target change must generate a left-arm command"
orientation_data = mujoco.MjData(model)
orientation_data.qpos[:] = ready_targets
mujoco.mj_forward(model, orientation_data)
orientation_safety = SimulationSafetySupervisor(model, orientation_data, safety_config)
orientation_tracking = TaskSpaceServo(model, orientation_data, task_space_config)
orientation_tracking.capture_targets()
roll_deg = orientation_tracking.target_orientations_deg()["left"][0]
orientation_tracking.set_target_orientation_component("left", 0, roll_deg + 5.0)
for _ in range(4_000):
    orientation_data.ctrl[:] = orientation_safety.limit_targets(
        orientation_tracking.joint_targets(model.opt.timestep), model.opt.timestep
    )
    orientation_data.qfrc_applied[:] = orientation_data.qfrc_bias
    mujoco.mj_step(model, orientation_data)
    orientation_safety.observe()
assert orientation_safety.latched_reason is None, orientation_safety.latched_reason
target_quat = orientation_data.mocap_quat[orientation_tracking.target_mocap_ids["left"]]
actual_quat = orientation_tracking._site_quat(orientation_tracking.tcp_sites["left"])
orientation_error = orientation_tracking._orientation_error_world(target_quat, actual_quat)
assert np.linalg.norm(orientation_error) < np.deg2rad(0.1), "5 degree Roll target did not converge"
motion_data = mujoco.MjData(model)
motion_data.qpos[:] = ready_targets
mujoco.mj_forward(model, motion_data)
motion_safety = SimulationSafetySupervisor(model, motion_data, safety_config)
motion_servo = TaskSpaceServo(model, motion_data, task_space_config)
mujoco.mj_forward(model, motion_data)
tcp_start = motion_data.site_xpos[motion_servo.tcp_sites["left"]].copy()
motion_servo.set_target_component("left", 0, tcp_start[0] + 0.05)
for _ in range(250):
    motion_data.ctrl[:] = motion_safety.limit_targets(motion_servo.joint_targets(model.opt.timestep), model.opt.timestep)
    motion_data.qfrc_applied[:] = motion_data.qfrc_bias
    mujoco.mj_step(model, motion_data)
    motion_safety.observe()
assert np.linalg.norm(motion_data.site_xpos[motion_servo.tcp_sites["left"]] - tcp_start) > 0.02
assert motion_safety.latched_reason is None, motion_safety.latched_reason
print(
    f"PASS: MuJoCo loaded {model.nq} joints, {model.nu} position actuators, "
    "checkerboard floor, front camera, and TCP/target coordinate axes"
)
