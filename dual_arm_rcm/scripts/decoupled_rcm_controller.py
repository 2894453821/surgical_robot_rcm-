"""Rigid-shaft RCM differential IK and direct, clutch-relative wrist mapping.

The translation reference defaults to the extended shaft axis. continuum_axis
uses the model's straight continuum endpoint on that axis, independent of bend;
continuum_tip uses the current model shape and tip Jacobian.
Wrist axes remain local to the master pose captured at engagement.
"""

import mujoco
import numpy as np
import time
from collections import deque
from scipy.spatial.transform import Rotation

from left_rcm_controller import LeftRCMController, RCMControlResult, STEP_LIMITS
from omega7_teleop import OmegaTargets
from run_left_rcm_control import CONTROL_SUBSTEPS, CONTROL_DAMPING


class DecoupledRCMController(LeftRCMController):
    def __init__(self, model, data, config, reference_extension_m=0.1,
                 response_config=None, side="left"):
        super().__init__(model, data, config, side=side)
        if not np.isfinite(reference_extension_m) or reference_extension_m < 0:
            raise ValueError("Rigid reference extension must be finite and nonnegative")
        self.reference_extension_m = reference_extension_m
        self.endpoint_target = self.read_q()[7:].copy()
        self.rigid_map = self.velocity_map[:, :7]
        self.diagnostics_enabled = False
        self.last_diagnostics = {}
        self.hardware_target_lead_scale = 1.0
        self.hardware_virtual_reference = False
        self.hardware_limit_status = {}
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
        self.maximum_reference_step_m = 0.00045
        self.rcm_recovery_m = 0.0003
        # Optional simulation response settings; the default behavior is kept.
        response = response_config or {}
        # Larger preference lowers line's normalized motion cost. Physical
        # bounds are independent of this coordinate scaling (see solve).
        self.line_motion_weight = float(response.get("decoupled_line_motion_weight", 1.0))
        if not np.isfinite(self.line_motion_weight) or self.line_motion_weight <= 0:
            raise ValueError("decoupled_line_motion_weight must be finite and positive")
        self.limit_rcm_segment = response.get("decoupled_limit_rcm_segment", True)
        if type(self.limit_rcm_segment) is not bool:
            raise ValueError("decoupled_limit_rcm_segment must be boolean")
        self.reference_mode = response.get("decoupled_reference_mode", "shaft_extension")
        if self.reference_mode not in ("shaft_extension", "continuum_tip", "continuum_axis"):
            raise ValueError("decoupled_reference_mode must be shaft_extension, continuum_tip or continuum_axis")
        if self.reference_mode == "continuum_axis":
            # Derive the straight endpoint once in independent neutral-model
            # data. Do not use a bent startup pose or mutate live kinematics.
            straight = mujoco.MjData(model)
            mujoco.mj_forward(model, straight)
            segment = straight.site_xpos[self.top_id] - straight.site_xpos[self.bottom_id]
            unit = segment / np.linalg.norm(segment)
            offset = straight.site_xpos[self.tip_id] - straight.site_xpos[self.top_id]
            extension = float(offset @ unit)
            if (not np.isfinite(extension) or extension <= 0
                    or np.linalg.norm(offset - extension * unit) > 1e-6):
                raise ValueError("continuum_axis requires a neutral straight tip on the shaft axis")
            # Includes the fixed offset from cyl_top to the continuum root.
            # Explicit shaft-extension CLI/launch overrides do not apply here.
            self.reference_extension_m = extension
        # Zero disables position-error tracking, leaving velocity feedforward.
        self.position_gain = float(response.get("decoupled_position_tracking_gain", 1.0))
        if not np.isfinite(self.position_gain) or not 0 <= self.position_gain <= 1:
            raise ValueError("decoupled_position_tracking_gain must be finite and in [0, 1]")
        # Zero removes only position-error recovery; the RCM null-space
        # constraint and measured-state kinematics remain active.
        self.rcm_gain = float(response.get("decoupled_rcm_correction_gain", 0.2))
        if not np.isfinite(self.rcm_gain) or not 0 <= self.rcm_gain <= 1:
            raise ValueError("decoupled_rcm_correction_gain must be finite and in [0, 1]")
        # The IK consumes position lead (m): h * (v_target + Kp * e_soft),
        # with Kp = position_gain / h. Zero h preserves the original path.
        self.target_velocity_feedforward_s = float(response.get(
            "decoupled_target_velocity_feedforward_s", 0.0))
        self.target_velocity_window_s = float(response.get(
            "decoupled_target_velocity_window_s", 0.06))
        if (not np.isfinite([self.target_velocity_feedforward_s,
                             self.target_velocity_window_s]).all()
                or self.target_velocity_feedforward_s < 0
                or self.target_velocity_window_s <= 0):
            raise ValueError("Velocity horizon must be nonnegative and window positive, both finite")
        self.target_velocity_m_s = np.zeros(3)
        self.target_velocity_samples = deque()
        self.mapped_target_stamp = None
        self.position_softening_epsilon_m = float(response.get(
            "decoupled_position_softening_epsilon_m", 0.0))
        if (not np.isfinite(self.position_softening_epsilon_m)
                or self.position_softening_epsilon_m < 0):
            raise ValueError("Position softening epsilon must be finite and nonnegative")
        self.unlimited_commands = response.get("decoupled_unlimited_commands", False)
        if type(self.unlimited_commands) is not bool:
            raise ValueError("decoupled_unlimited_commands must be boolean")
        self.limit_master_targets = response.get(
            "decoupled_limit_master_targets", not self.unlimited_commands)
        self.limit_wrist_commands = response.get(
            "decoupled_limit_wrist_commands", not self.unlimited_commands)
        if (type(self.limit_master_targets) is not bool
                or type(self.limit_wrist_commands) is not bool):
            raise ValueError(
                "decoupled_limit_master_targets and "
                "decoupled_limit_wrist_commands must be boolean")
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
        self.feedforward_time_s = 0
        # Faster rigid-axis servo in this simulation instance only. Keep
        # actual-state RCM feedback and all joint/force/step limits.
        self.damping[:7] = 0.
        model.actuator_gainprm[self.actuator_ids[:7], 0] = 8000.
        model.actuator_biasprm[self.actuator_ids[:7], 1] = -8000.
        model.actuator_biasprm[self.actuator_ids[:7], 2] = -400.

    def reset_target_velocity(self):
        self.target_velocity_samples.clear()
        self.target_velocity_m_s.fill(0)
        self.mapped_target_stamp = None

    def update_target_velocity(self, position, stamp):
        """Causal time-window regression of mapped/limited targets, in m/s.

        Real mapping times, not nominal cycle dt or raw master differences.
        Smoothly build confidence over half a window, attenuating short-dt
        noise without switching a completed velocity estimate on abruptly.
        Reset on release, invalid/nonmonotonic time or a sampling gap.
        """
        if self.target_velocity_feedforward_s == 0:
            return
        position = np.asarray(position, dtype=float)
        samples = self.target_velocity_samples
        if not np.isfinite(stamp) or not np.isfinite(position).all():
            self.reset_target_velocity()
            return
        if samples and (stamp <= samples[-1][0]
                        or stamp - samples[-1][0] > self.target_velocity_window_s):
            self.reset_target_velocity()
        samples.append((float(stamp), position.copy()))
        self.mapped_target_stamp = float(stamp)
        while samples and stamp - samples[0][0] > self.target_velocity_window_s:
            samples.popleft()
        self.target_velocity_m_s.fill(0)
        if len(samples) < 2:
            return
        times = np.array([s[0] - stamp for s in samples])
        times -= times.mean()
        points = np.array([s[1] for s in samples])
        coverage = min(1., (stamp - samples[0][0]) / (self.target_velocity_window_s / 2))
        confidence = coverage * coverage * (3 - 2 * coverage)
        self.target_velocity_m_s[:] = confidence * (times @ (points - points.mean(axis=0))) / (times @ times)

    def set_hardware_target_lead(self, scale):
        """Bounded position lead, NOT a velocity or gain multiplier.

        Default hardware solves at measured q; virtual-reference mode bounds
        each reference increment here and checks total measured lead separately.
        The current driver checks
        command-to-measurement lead; it has no RCM command-to-command slew limiter.
        Widening these bounds requires a driver speed capability at the entry.
        Leave Jacobian weights, virtual axes and RCM correction unchanged.
        """
        scale = float(scale)
        if not np.isfinite(scale) or not 1.0 <= scale <= 2.0:
            raise ValueError("hardware_target_lead_scale must be in [1, 2]")
        if self.unlimited_commands and scale != 1.0:
            raise ValueError("hardware target lead requires bounded RCM commands")
        self.hardware_target_lead_scale = scale

    def set_wrist_speed(self, degrees_per_second):
        if not np.isfinite(degrees_per_second) or degrees_per_second <= 0:
            raise ValueError("Wrist speed must be finite and positive")
        # Total segment angle rate -> individual coupled hinge angle rate.
        self.endpoint_step_limits = (np.deg2rad(degrees_per_second) * self.model.opt.timestep * CONTROL_SUBSTEPS
                                     / np.array([1., 3., 3., 5., 5.]))

    def current_tip_pose(self):
        # Orientation is mapped separately to wrist joints, not solved here.
        if self.reference_mode == "continuum_tip":
            return self.data.site_xpos[self.tip_id].copy(), np.eye(3)
        _, top, segment = self.shaft_state()
        return top + self.reference_extension_m * segment / np.linalg.norm(segment), np.eye(3)

    def prefer_master_motion(self, translation_m, rotation_rad):
        pass

    def wrist_command_target(self):
        """Advance wrist commands independently of the rigid RCM/hold state."""
        previous = self.data.ctrl[self.actuator_ids[7:]]
        if self.unlimited_commands and not self.limit_wrist_commands:
            return self.endpoint_target.copy()
        target = previous + np.clip(self.endpoint_target - previous,
                                   -self.endpoint_step_limits, self.endpoint_step_limits)
        if not self.unlimited_commands:
            target = np.clip(target, self.bounds[7:, 0], self.bounds[7:, 1])
        return target

    def solve(self, target_position, target_rotation=None):
        debug = self.diagnostics_enabled
        q = self.read_q()
        bottom, top, segment = self.shaft_state()
        length2 = segment @ segment
        point = self.current_tip_pose()[0]
        mu = float((self.rcm_point - bottom) @ segment / length2)
        self.mu = mu
        error = bottom + mu * segment - self.rcm_point
        mujoco.mj_jacSite(self.model, self.data, self.jac_bottom, None, self.bottom_id)
        mujoco.mj_jacSite(self.model, self.data, self.jac_top, None, self.top_id)
        # Eight variables: six AUBO joints, insertion, geometric mu.
        scales = np.r_[STEP_LIMITS[:7] * self.rigid_step_scale, 0.035]
        line_preference = np.sqrt(self.line_motion_weight)
        scales[6] *= line_preference
        rcm = np.column_stack(((1 - mu) * self.jac_bottom @ self.rigid_map
                               + mu * self.jac_top @ self.rigid_map, segment)) * scales
        if self.reference_mode == "continuum_tip":
            mujoco.mj_jacSite(self.model, self.data, self.jac_tip_position, None, self.tip_id)
            # Solve arm + insertion with the instantaneous continuum shape.
            # Wrist commands remain independent, with no added bend compensation.
            jac_reference = self.jac_tip_position @ self.rigid_map
        else:
            reference_factor = 1 + self.reference_extension_m / np.sqrt(length2)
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
        if self.position_softening_epsilon_m > 0:
            position_error = np.asarray(target_position) - point
            error2 = float(position_error @ position_error)
            desired *= error2 / (error2 + self.position_softening_epsilon_m ** 2)
        if self.target_velocity_feedforward_s > 0:
            desired += self.target_velocity_m_s * self.target_velocity_feedforward_s
        # Feed forward the rate-limited reference motion to offset servo lag.
        # Default hardware solves at measured q; the optional virtual mode
        # consumes the runtime's bounded incremental/virtual-tracking step,
        # without accumulating servo lead.
        desired += self.reference_increment * self.feedforward_time_s / (self.model.opt.timestep * CONTROL_SUBSTEPS)
        if self.hardware_virtual_reference:
            desired = self.reference_increment.copy()
        if debug:
            before_slowdown = desired.copy()
        # Preserve measured-state RCM slowdown/recovery in hardware as well.
        rcm_error = np.linalg.norm(error)

        # 0.30 mm以内：正常平移
        #slowdown_start_m = 0.001

        #if rcm_error <= slowdown_start_m:
            #slowdown = 1.0
       # elif rcm_error >= self.rcm_recovery_m:
        slowdown = 1
        #else:
            # smoothstep: 从1平滑降到0，避免0.5 mm处突然开/关
           # x = (rcm_error - slowdown_start_m) / (
              #  self.rcm_recovery_m - slowdown_start_m
           # )
            #slowdown = 1.0 - (3.0 * x**2 - 2.0 * x**3)

        # Lead from solver state (measured by default, virtual when selected).
        reference_lead = self.maximum_reference_step_m * self.hardware_target_lead_scale
        norm = np.linalg.norm(desired)
        if norm > reference_lead:
            desired *= reference_lead / norm

        # 再根据 RCM 误差平滑降速
        desired *= slowdown







        reduced = task @ null
        # Small damped linear least squares; no iterative nonlinear optimizer.
        if debug:
            lstsq_start = time.perf_counter()
        free = np.linalg.lstsq(np.vstack((reduced, 1e-6 * np.eye(null.shape[1]))),
                              np.r_[desired - task @ particular, np.zeros(null.shape[1])], rcond=None)[0]
        if debug:
            lstsq_ms = (time.perf_counter() - lstsq_start) * 1000
        lead_bounds = np.ones(8)
        # Undo the preference in bounds: the allowed physical line step stays
        # STEP_LIMITS[6] * rigid_step_scale, regardless of solver preference.
        lead_bounds[6] /= line_preference
        lead_bounds[:6] = self.hardware_target_lead_scale
        # mu describes the pivot on the shaft line, not an actuator position.
        # Optional segment bounds must not change physical joint/insertion bounds.
        mu_lower, mu_upper = (.05, .95) if self.limit_rcm_segment else (-np.inf, np.inf)
        lower = np.maximum(-lead_bounds, (np.r_[self.bounds[:7, 0], mu_lower] - np.r_[q[:7], mu]) / scales)
        upper = np.minimum(lead_bounds, (np.r_[self.bounds[:7, 1], mu_upper] - np.r_[q[:7], mu]) / scales)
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
            # Wrist commands are still mapped independently; in tip mode the
            # current wrist configuration affects the position/Jacobian above.
            target[7:] = self.wrist_command_target()
        self.previous_step[:] = 0
        self.hardware_limit_status = dict(
            target_lead_scale=self.hardware_target_lead_scale,
            arm_lead_utilization=float(np.max(np.abs(step[:6]) / (scales[:6] * lead_bounds[:6]))),
            solver_alpha=float(np.clip(alpha, 0, 1)),
            cartesian_lead_factor=float(min(1., reference_lead / norm)) if norm else 1.,
            rcm_slowdown=float(slowdown))
        if debug:
            names = [self.model.joint(int(j)).name for j in self.joint_ids[:7]] + ["mu"]
            ratios, labels = [], []
            for i, value in enumerate(motion):
                if abs(value) <= 1e-12:
                    continue
                bound = upper[i] if value > 0 else lower[i]
                ratio = (bound - particular[i]) / value
                source = "step" if abs(abs(bound) - lead_bounds[i]) < 1e-10 else "position"
                labels.append(f"{names[i]}:{source}:{'upper' if value > 0 else 'lower'}")
                ratios.append(ratio)
            limiters = [label for label, ratio in zip(labels, ratios)
                        if alpha < 1. and np.isclose(ratio, alpha, rtol=1e-7, atol=1e-10)]
            self.last_diagnostics = {
                "rcm_mm": float(np.linalg.norm(error) * 1000), "mu": mu,
                "slowdown": float(slowdown),
                "cartesian_factor": float(min(1., reference_lead / norm)) if norm else 1.,
                "recovery_stop": bool(np.linalg.norm(error) > self.rcm_recovery_m),
                "feedback_mm": float(np.linalg.norm(self.position_gain * (np.asarray(target_position) - point)) * 1000),
                "feedforward_mm": float(np.linalg.norm(
                    self.reference_increment if self.hardware_virtual_reference else
                    self.target_velocity_m_s * self.target_velocity_feedforward_s
                    + self.reference_increment * self.feedforward_time_s
                    / (self.model.opt.timestep * CONTROL_SUBSTEPS)) * 1000),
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
        if controller.unlimited_commands and not controller.limit_master_targets:
            config = dict(config)
            for key in ("translation_step_m", "rotation_step_deg", "max_target_translation_m", "max_target_rotation_deg"):
                config[key] = float('inf')
            config["decoupled_command_ramp_substeps"] = 1
        if controller.unlimited_commands and not controller.limit_wrist_commands:
            config = dict(config)
            config["decoupled_wrist_speed_deg_s"] = float('inf')
        super().__init__(config, *controller.current_tip_pose())
        self.controller = controller
        self.wrist_frame = None
        self.wrist_relative = np.zeros(3)
        self.wrist_anchor = controller.read_q()[7:].copy()
        # Public gain expresses total endpoint/segment angle, not hinge angle.
        self.rotation_scale = np.asarray(config.get("decoupled_rotation_scale", [1., 1., 1.]), dtype=float)
        if self.rotation_scale.shape != (3,) or not np.isfinite(self.rotation_scale).all():
            raise ValueError("decoupled_rotation_scale must contain three finite gains")
        self.wrist_gain = self.rotation_scale / np.array([1., 5., 5.])

    def hold(self, position, rotation):
        super().hold(position, rotation)
        self.controller.reference_increment.fill(0)
        self.controller.reset_target_velocity()

    def update(self, sample, actual_position, actual_rotation, paused=False):
        was_engaged = self.engaged
        previous_position = self.position.copy()
        active = super().update(sample, actual_position, actual_rotation, paused)
        self.controller.reference_increment = (self.position - previous_position if active and was_engaged else np.zeros(3))
        if not active:
            self.controller.reset_target_velocity()
            return False
        if not was_engaged:
            self.controller.reset_target_velocity()
        self.controller.update_target_velocity(self.position, time.perf_counter())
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
        wrist_offset = relative * self.wrist_gain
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
