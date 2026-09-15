"""Rigid-shaft RCM differential IK and direct, clutch-relative wrist mapping.

No tip Jacobian or continuum shape enters the rigid solve. Wrist axes are
local to the master pose captured at engagement, not world Euler angles.
"""

import mujoco
import numpy as np
import time
from scipy.spatial.transform import Rotation

from left_rcm_controller import LeftRCMController, RCMControlResult, STEP_LIMITS
from omega7_teleop import OmegaTargets
from run_left_rcm_control import CONTROL_SUBSTEPS, CONTROL_DAMPING


class DecoupledRCMController(LeftRCMController):
    def __init__(self, model, data, config, reference_extension_m=0.1, response_config=None):
        super().__init__(model, data, config)
        if not np.isfinite(reference_extension_m) or reference_extension_m < 0:
            raise ValueError("Rigid reference extension must be finite and nonnegative")
        self.reference_extension_m = reference_extension_m
        self.endpoint_target = self.read_q()[7:].copy()
        self.rigid_map = self.velocity_map[:, :7]
        self.diagnostics_enabled = False
        self.last_diagnostics = {}
        self.set_wrist_speed(120.)
        # xz has a 5 Nm actuator torque limit. The shared external damping
        # of 50 Nm s/rad capped it near 5.6 deg/s regardless of target speed.
        # Use a local PD servo, retaining the model's existing torque limit.
        self.damping = np.full(len(self.dof_addresses), CONTROL_DAMPING)
        self.damping[7] = 0.
        actuator = self.actuator_ids[7]
        model.actuator_gainprm[actuator, 0] = 100.
        model.actuator_biasprm[actuator, 1:3] = [-100., -6.]
        # These are position-servo targets, not executed Cartesian steps.
        # The former 0.3 gain / 0.3 mm cap caused a second slow tracking stage
        # after the master target limiter. Keep bounded RCM-prioritized motion.
        self.position_gain = 1.0
        self.maximum_reference_step_m = 0.00045
        self.rcm_gain = 0.2
        self.rcm_recovery_m = 0.0003
        # Optional simulation response settings; the default behavior is kept.
        response = response_config or {}
        self.unlimited_commands = response.get("decoupled_unlimited_commands", False)
        if type(self.unlimited_commands) is not bool:
            raise ValueError("decoupled_unlimited_commands must be boolean")
        self.maximum_reference_step_m = float(response.get("decoupled_max_reference_step_m", self.maximum_reference_step_m))
        self.rcm_recovery_m = float(response.get("decoupled_rcm_recovery_m", self.rcm_recovery_m))
        self.rigid_step_scale = float(response.get("decoupled_rigid_step_scale", 1.0))
        values = [self.maximum_reference_step_m, self.rcm_recovery_m, self.rigid_step_scale]
        if not np.isfinite(values).all() or min(values) <= 0:
            raise ValueError("Response settings must be finite and positive")
        if self.unlimited_commands:
            self.maximum_reference_step_m = self.rcm_recovery_m = float('inf')
            # Command clipping only; model joint stops and force limits remain.
            model.actuator_ctrllimited[self.actuator_ids] = False
        self.reference_increment = np.zeros(3)
        self.feedforward_time_s = 0.04
        # Faster rigid-axis servo in this simulation instance only. Keep
        # actual-state RCM feedback and all joint/force/step limits.
        self.damping[:7] = 0.
        model.actuator_gainprm[self.actuator_ids[:7], 0] = 8000.
        model.actuator_biasprm[self.actuator_ids[:7], 1] = -8000.
        model.actuator_biasprm[self.actuator_ids[:7], 2] = -400.

    def set_wrist_speed(self, degrees_per_second):
        if not np.isfinite(degrees_per_second) or degrees_per_second <= 0:
            raise ValueError("Wrist speed must be finite and positive")
        # Total segment angle rate -> individual coupled hinge angle rate.
        self.endpoint_step_limits = (np.deg2rad(degrees_per_second) * self.model.opt.timestep * CONTROL_SUBSTEPS
                                     / np.array([1., 3., 3., 5., 5.]))

    def current_tip_pose(self):
        # Common runner interface: a virtual point on the extended rigid axis,
        # independent of the physical continuum tip.
        _, top, segment = self.shaft_state()
        return top + self.reference_extension_m * segment / np.linalg.norm(segment), np.eye(3)

    def prefer_master_motion(self, translation_m, rotation_rad):
        pass

    def solve(self, target_position, target_rotation=None):
        debug = self.diagnostics_enabled
        q = self.read_q()
        bottom, top, segment = self.shaft_state()
        length2 = segment @ segment
        reference_factor = 1 + self.reference_extension_m / np.sqrt(length2)
        point = bottom + reference_factor * segment
        mu = float((self.rcm_point - bottom) @ segment / length2)
        self.mu = mu
        error = bottom + mu * segment - self.rcm_point
        mujoco.mj_jacSite(self.model, self.data, self.jac_bottom, None, self.bottom_id)
        mujoco.mj_jacSite(self.model, self.data, self.jac_top, None, self.top_id)
        # Eight variables: six AUBO joints, insertion, geometric mu.
        scales = np.r_[STEP_LIMITS[:7] * self.rigid_step_scale, 0.035]
        rcm = np.column_stack(((1 - mu) * self.jac_bottom @ self.rigid_map
                               + mu * self.jac_top @ self.rigid_map, segment)) * scales
        jac_reference = ((1 - reference_factor) * self.jac_bottom + reference_factor * self.jac_top) @ self.rigid_map
        task = np.column_stack((jac_reference, np.zeros(3))) * scales
        if debug:
            svd_start = time.perf_counter()
        u, s, vt = np.linalg.svd(rcm, full_matrices=True)
        if debug:
            svd_ms = (time.perf_counter() - svd_start) * 1000
        rank = int(np.sum(s > max(s[0] * 1e-9, 1e-12)))
        particular = vt[:rank].T @ ((u[:, :rank].T @ (-self.rcm_gain * error)) / s[:rank])
        null = vt[rank:].T
        desired = self.position_gain * (np.asarray(target_position) - point)
        # Feed forward the rate-limited reference motion to offset servo lag.
        # Still solve at measured q and project into the RCM null space.
        desired += self.reference_increment * self.feedforward_time_s / (self.model.opt.timestep * CONTROL_SUBSTEPS)
        if debug:
            before_slowdown = desired.copy()
        # Progressive RCM slowdown is disabled. Retain the telemetry field for
        # existing log readers; the independent recovery stop below still applies.
        slowdown = 1.0
        norm = np.linalg.norm(desired)
        if norm > self.maximum_reference_step_m:
            desired *= self.maximum_reference_step_m / norm
        if np.linalg.norm(error) > self.rcm_recovery_m:
            desired.fill(0)
        reduced = task @ null
        # Small damped linear least squares; no iterative nonlinear optimizer.
        if debug:
            lstsq_start = time.perf_counter()
        free = np.linalg.lstsq(np.vstack((reduced, 1e-6 * np.eye(null.shape[1]))),
                              np.r_[desired - task @ particular, np.zeros(null.shape[1])], rcond=None)[0]
        if debug:
            lstsq_ms = (time.perf_counter() - lstsq_start) * 1000
        lower = np.maximum(-1., (np.r_[self.bounds[:7, 0], 0.05] - np.r_[q[:7], mu]) / scales)
        upper = np.minimum(1., (np.r_[self.bounds[:7, 1], 0.95] - np.r_[q[:7], mu]) / scales)
        if self.unlimited_commands:
            lower.fill(-np.inf)
            upper.fill(np.inf)
        success = bool(np.all(particular >= lower - 1e-8) and np.all(particular <= upper + 1e-8))
        motion = null @ free
        alpha = 1.0
        for i, value in enumerate(motion):
            if value > 1e-12:
                alpha = min(alpha, (upper[i] - particular[i]) / value)
            elif value < -1e-12:
                alpha = min(alpha, (lower[i] - particular[i]) / value)
        step = (particular + np.clip(alpha, 0, 1) * motion) * scales
        success = success and bool(np.isfinite(step).all())
        target = q.copy()
        if success:
            target[:7] += step[:7]
            # Wrist targets have no influence on the rigid solution.
            previous_command = self.data.ctrl[self.actuator_ids[7:]]
            if self.unlimited_commands:
                target[7:] = self.endpoint_target
            else:
                target[7:] = previous_command + np.clip(self.endpoint_target - previous_command,
                                                        -self.endpoint_step_limits, self.endpoint_step_limits)
                target[7:] = np.clip(target[7:], self.bounds[7:, 0], self.bounds[7:, 1])
        self.previous_step[:] = 0
        if debug:
            names = [self.model.joint(int(j)).name for j in self.joint_ids[:7]] + ["mu"]
            ratios, labels = [], []
            for i, value in enumerate(motion):
                if abs(value) <= 1e-12:
                    continue
                bound = upper[i] if value > 0 else lower[i]
                ratio = (bound - particular[i]) / value
                source = "step" if abs(abs(bound) - 1.) < 1e-10 else "position"
                labels.append(f"{names[i]}:{source}:{'upper' if value > 0 else 'lower'}")
                ratios.append(ratio)
            limiters = [label for label, ratio in zip(labels, ratios)
                        if alpha < 1. and np.isclose(ratio, alpha, rtol=1e-7, atol=1e-10)]
            self.last_diagnostics = {
                "rcm_mm": float(np.linalg.norm(error) * 1000), "mu": mu,
                "slowdown": float(slowdown),
                "cartesian_factor": float(min(1., self.maximum_reference_step_m / norm)) if norm else 1.,
                "recovery_stop": bool(np.linalg.norm(error) > self.rcm_recovery_m),
                "feedback_mm": float(np.linalg.norm(self.position_gain * (np.asarray(target_position) - point)) * 1000),
                "feedforward_mm": float(np.linalg.norm(self.reference_increment) * self.feedforward_time_s / (self.model.opt.timestep * CONTROL_SUBSTEPS) * 1000),
                "before_slowdown_mm": float(np.linalg.norm(before_slowdown) * 1000),
                "after_slowdown_mm": float(norm * 1000),
                "cartesian_step_mm": float(np.linalg.norm(desired) * 1000),
                "achieved_linear_step_mm": float(np.linalg.norm(task @ (step / scales)) * 1000),
                "alpha": float(np.clip(alpha, 0, 1)), "alpha_limiters": limiters,
                "recovery_bound_violations": [names[i] for i in range(8)
                    if particular[i] < lower[i] - 1e-8 or particular[i] > upper[i] + 1e-8],
                "svd_ms": svd_ms, "lstsq_ms": lstsq_ms,
                "q_actual_before": q.copy(), "q_target": target.copy(),
                "ctrl_before": self.data.ctrl[self.actuator_ids].copy(),
                "reference_before_m": point.copy(), "success": success,
            }
        return RCMControlResult(target, mu, np.linalg.norm(error),
                                np.linalg.norm(np.asarray(target_position) - point), 0., success,
                                "ok" if success else "刚性RCM恢复超出关节/进给/mu边界")


class DecoupledOmegaTargets(OmegaTargets):
    def __init__(self, config, controller):
        if controller.unlimited_commands:
            config = dict(config)
            for key in ("translation_step_m", "rotation_step_deg", "max_target_translation_m", "max_target_rotation_deg"):
                config[key] = float('inf')
            config["decoupled_wrist_speed_deg_s"] = float('inf')
            config["decoupled_command_ramp_substeps"] = 1
        super().__init__(config, *controller.current_tip_pose())
        self.controller = controller
        self.translation_frame = config.get("translation_frame", "world")
        if self.translation_frame not in ("world", "tip_local"):
            raise ValueError("translation_frame must be world or tip_local")
        self.master_to_tip = np.asarray(config.get("master_to_tip_translation", np.eye(3)), dtype=float)
        if (self.master_to_tip.shape != (3, 3)
                or not np.isfinite(self.master_to_tip).all()
                or not np.allclose(self.master_to_tip.T @ self.master_to_tip, np.eye(3))):
            raise ValueError("master_to_tip_translation must be a finite orthogonal 3x3 matrix")
        self.previous_master_position = None
        self.translation_anchor = self.position.copy()
        self.wrist_frame = None
        self.wrist_relative = np.zeros(3)
        self.wrist_anchor = controller.read_q()[7:].copy()
        # Public gain expresses total endpoint/segment angle, not hinge angle.
        self.rotation_scale = np.asarray(config.get("decoupled_rotation_scale", [1., 1., 1.]), dtype=float)
        if self.rotation_scale.shape != (3,) or not np.isfinite(self.rotation_scale).all():
            raise ValueError("decoupled_rotation_scale must contain three finite gains")
        self.wrist_gain = self.rotation_scale / np.array([1., 5., 5.])
        self.wrist_axis_mapping = np.asarray(
            config.get("decoupled_wrist_axis_mapping", np.eye(3)), dtype=float)
        if (self.wrist_axis_mapping.shape != (3, 3)
                or not np.isfinite(self.wrist_axis_mapping).all()
                or not np.allclose(self.wrist_axis_mapping.T @ self.wrist_axis_mapping, np.eye(3))):
            raise ValueError("decoupled_wrist_axis_mapping must be a signed axis permutation")

    def hold(self, position, rotation):
        super().hold(position, rotation)
        self.previous_master_position = None
        self.controller.reference_increment.fill(0)

    def translation_target(self, sample, mapped):
        if self.translation_frame == "world":
            return super().translation_target(sample, mapped)
        if mapped.just_engaged or self.previous_master_position is None:
            self.previous_master_position = sample.position_m.copy()
            self.translation_anchor = mapped.position_m.copy()
            return mapped.position_m.copy()
        increment = sample.position_m - self.previous_master_position
        self.previous_master_position = sample.position_m.copy()
        if self.rotation_only:
            return self.rotation_position.copy()
        # Physical flexible-tip frame, not current_tip_pose()'s virtual frame.
        tip_rotation = self.controller.data.site_xmat[self.controller.tip_id].reshape(3, 3)
        requested = self.requested_position + self.config["position_scale"] * (
            tip_rotation @ self.master_to_tip @ increment)
        offset = requested - self.translation_anchor
        length = np.linalg.norm(offset)
        limit = self.config["max_target_translation_m"]
        if length > limit:
            requested = self.translation_anchor + offset * (limit / length)
        return requested

    def update(self, sample, actual_position, actual_rotation, paused=False):
        was_engaged = self.engaged
        previous_position = self.position.copy()
        active = super().update(sample, actual_position, actual_rotation, paused)
        self.controller.reference_increment = (self.position - previous_position if active and was_engaged else np.zeros(3))
        if not active:
            return False
        if not was_engaged:
            self.wrist_frame = sample.rotation_matrix.copy()
            self.wrist_relative.fill(0)
            self.controller.endpoint_target = self.controller.read_q()[7:].copy()
            self.wrist_anchor = self.controller.endpoint_target.copy()
        # Signed orientation relative to engagement, rather than summing
        # components of noncommuting sample-to-sample rotations. A closed
        # unsaturated wrist path now returns to the same endpoint target.
        relative = Rotation.from_matrix(self.wrist_frame.T @ sample.rotation_matrix).as_rotvec()
        angle = np.linalg.norm(relative)
        if angle > 1e-9:
            axis = relative / angle
            turns = np.rint((np.dot(self.wrist_relative, axis) - angle) / (2 * np.pi))
            relative += turns * (2 * np.pi) * axis
        elif np.linalg.norm(self.wrist_relative) > 1e-9:
            previous_angle = np.linalg.norm(self.wrist_relative)
            relative = (self.wrist_relative / previous_angle
                        * (2 * np.pi) * np.rint(previous_angle / (2 * np.pi)))
        self.wrist_relative = relative
        # Endpoint vector: xz, seg1_odd, seg1_even, seg2_odd, seg2_even.
        indices = np.array([0, 3, 4])
        # Rows are xz / second-segment odd / second-segment even commands.
        wrist_offset = (self.wrist_axis_mapping @ relative) * self.wrist_gain
        self.controller.endpoint_target[indices] = self.wrist_anchor[indices] + wrist_offset
        if not self.controller.unlimited_commands:
            self.controller.endpoint_target = np.clip(self.controller.endpoint_target,
                                                      self.controller.bounds[7:, 0],
                                                      self.controller.bounds[7:, 1])
            # Avoid storing excess input beyond a physical joint limit.
            self.wrist_anchor[indices] = self.controller.endpoint_target[indices] - wrist_offset
        if self.diagnostics_enabled:
            self.last_diagnostics["wrist_input_deg"] = np.rad2deg(relative).copy()
            self.last_diagnostics["wrist_target_deg"] = np.rad2deg(
                self.controller.endpoint_target[indices] * np.array([1., 5., 5.]))
        return True
