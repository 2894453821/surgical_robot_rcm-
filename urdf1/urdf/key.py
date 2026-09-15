# rcm_nasal_cavity_fixed.py
# 修复：不按按键时机械臂保持静止
import time
import numpy as np
import glfw
import mujoco

MODEL_PATH = "/home/lmy/urdf1/urdf/mjmodel.xml"

class SimpleRenderer:
    def __init__(self, model, data, width=1280, height=720, title="Nasal Cavity Constraint"):
        if not glfw.init():
            raise RuntimeError("GLFW init failed")
        self.window = glfw.create_window(width, height, title, None, None)
        if not self.window:
            glfw.terminate()
            raise RuntimeError("create_window failed")
        glfw.make_context_current(self.window)
        glfw.swap_interval(1)
        self.model, self.data = model, data
        self.cam = mujoco.MjvCamera(); self.opt = mujoco.MjvOption()
        self.scene = mujoco.MjvScene(model, maxgeom=10_000)
        self.ctx = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150.value)
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.cam.azimuth = 90; self.cam.elevation = -20; self.cam.distance = 2.0
        self.cam.lookat = self.data.xpos[0].copy()
        self.lx = self.ly = 0; self.left = self.right = self.mid = False
        glfw.set_cursor_pos_callback(self.window, self._on_move)
        glfw.set_mouse_button_callback(self.window, self._on_btn)
        glfw.set_scroll_callback(self.window, self._on_scroll)

    def _on_move(self, win, x, y):
        dx, dy = x-self.lx, y-self.ly; self.lx, self.ly = x, y
        if not (self.left or self.right or self.mid): return
        if self.left:
            mujoco.mjv_moveCamera(self.model, mujoco.mjtMouse.mjMOUSE_ROTATE_H, dx/2000, 0, self.scene, self.cam)
            mujoco.mjv_moveCamera(self.model, mujoco.mjtMouse.mjMOUSE_ROTATE_V, 0, -dy/2000, self.scene, self.cam)
        elif self.right:
            mujoco.mjv_moveCamera(self.model, mujoco.mjtMouse.mjMOUSE_MOVE_H, dx/2000, 0, self.scene, self.cam)
            mujoco.mjv_moveCamera(self.model, mujoco.mjtMouse.mjMOUSE_MOVE_V, 0, -dy/2000, self.scene, self.cam)
        elif self.mid:
            mujoco.mjv_moveCamera(self.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, -dy/2000, self.scene, self.cam)

    def _on_btn(self, win, b, act, mods):
        down = (act == glfw.PRESS)
        if b == glfw.MOUSE_BUTTON_LEFT: self.left = down
        if b == glfw.MOUSE_BUTTON_RIGHT: self.right = down
        if b == glfw.MOUSE_BUTTON_MIDDLE: self.mid = down
        self.lx, self.ly = glfw.get_cursor_pos(win)

    def _on_scroll(self, win, xoff, yoff):
        self.cam.distance = float(np.clip(self.cam.distance*(1.0-0.05*yoff), 0.1, 20.0))

    def should_close(self): return glfw.window_should_close(self.window)
    def poll(self): glfw.poll_events()
    def render(self):
        w, h = glfw.get_framebuffer_size(self.window)
        vp = mujoco.MjrRect(0,0,w,h)
        mujoco.mjv_updateScene(self.model, self.data, self.opt, None, self.cam,
                               mujoco.mjtCatBit.mjCAT_ALL, self.scene)
        mujoco.mjr_render(vp, self.scene, self.ctx)
        glfw.swap_buffers(self.window)
    def close(self):
        try: self.ctx.free(); self.scene.free()
        except: pass
        glfw.destroy_window(self.window); glfw.terminate()

class NasalCavityConstraint:
    def __init__(self, model_path, cavity_radius=0.020, eps=5e-4, 
                 n_check_points=15, debug=True):
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)

        self.joint_names = ["uR1","uR2","uR3","uR4","uR5","uR6","line","xz","sg1","sg2","sg3","sg4","sg5","sg6"]
        self.jids = {n: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in self.joint_names}
        self.main = ["uR1","uR2","uR3","uR4","uR5","uR6"]
        self.main_ids = [self.jids[n] for n in self.main if self.jids[n] != -1]
        self.jid_line = self.jids.get("line", -1)

        self.site_cavity_top = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rcm_site")
        self.site_cavity_bot = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rcm_a_site")
        self.body_tool_tip = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "sg6_Link")
        
        if self.site_cavity_top == -1 or self.site_cavity_bot == -1:
            raise RuntimeError("需要定义 site: rcm_site 与 rcm_a_site")
        if self.body_tool_tip == -1:
            raise RuntimeError("需要定义 body: sg6_Link")

        self.R = float(cavity_radius)
        self.eps = float(eps)
        self.n_check_points = n_check_points
        self.debug = debug

        self.angle_speed_deg = 60.0
        self.line_speed = 0.02
        self.alpha = 0.0; self.beta = 0.0
        self.paused = False

        self.start_q = [0.0314,-0.88,-0.628,0.314,-1.51,0.0, 0.1,0.0, 0,0,0,0,0,0]
        self._goto_start()
        self._setup_nasal_cavity()

    def _goto_start(self):
        for j,n in enumerate(self.joint_names):
            jid = self.jids[n]
            if jid != -1: self.data.qpos[jid] = self.start_q[j]
        mujoco.mj_forward(self.model, self.data)

    def _setup_nasal_cavity(self):
        cavity_top = self.data.site_xpos[self.site_cavity_top].copy()
        cavity_bot = self.data.site_xpos[self.site_cavity_bot].copy()
        
        self.cavity_top = cavity_top
        self.cavity_bot = cavity_bot
        
        axis = cavity_top - cavity_bot
        self.cavity_height = np.linalg.norm(axis)
        self.axis_unit = axis / self.cavity_height
        self.P = np.eye(3) - np.outer(self.axis_unit, self.axis_unit)
        
        R0 = self.data.xmat[self.body_tool_tip].reshape(3,3)
        x_ref = R0[:,0]
        x_proj = x_ref - np.dot(x_ref, self.axis_unit) * self.axis_unit
        if np.linalg.norm(x_proj) < 1e-8:
            tmp = np.array([1,0,0])
            if abs(np.dot(tmp, self.axis_unit)) > 0.9:
                tmp = np.array([0,1,0])
            x_proj = tmp - np.dot(tmp, self.axis_unit) * self.axis_unit
        self.x0 = x_proj / np.linalg.norm(x_proj)
        self.y0 = np.cross(self.axis_unit, self.x0)
        
        print(f"\n🏥 鼻腔约束系统")
        print(f"="*60)
        print(f"鼻腔半径: {self.R*1000:.2f} mm")
        print(f"鼻腔深度: {self.cavity_height*1000:.2f} mm")
        print(f"="*60 + "\n")

    def _desired_dir(self):
        d = self.axis_unit + self.alpha*self.x0 + self.beta*self.y0
        return d / np.linalg.norm(d)

    def _get_tool_chain_points(self):
        tool_tip_pos = self.data.xpos[self.body_tool_tip].copy()
        points = []
        for i in range(self.n_check_points):
            t = i / (self.n_check_points - 1)
            point = self.cavity_bot + t * (tool_tip_pos - self.cavity_bot)
            points.append(point)
        return points

    def _check_nasal_cavity_constraint(self):
        tool_points = self._get_tool_chain_points()
        violations = []
        max_radius = 0.0
        
        for idx, point in enumerate(tool_points):
            vec_from_bot = point - self.cavity_bot
            axial_projection = np.dot(vec_from_bot, self.axis_unit)
            t = axial_projection / self.cavity_height
            
            if t < 0:
                center_on_axis = self.cavity_bot
            elif t > 1:
                center_on_axis = self.cavity_top
            else:
                center_on_axis = self.cavity_bot + t * self.cavity_height * self.axis_unit
            
            radial_vec = self.P @ (point - center_on_axis)
            radius = np.linalg.norm(radial_vec)
            max_radius = max(max_radius, radius)
            
            if radius > self.R + 1e-4:
                violations.append({
                    'index': idx,
                    'position': t,
                    'radius': radius,
                    'point': point,
                    'center': center_on_axis
                })
        
        return max_radius, violations, len(violations) == 0

    def _enforce_nasal_cavity(self, max_inner=25, tol=5e-4):
        for _ in range(max_inner):
            max_r, violations, satisfied = self._check_nasal_cavity_constraint()
            if satisfied:
                return True
            
            if not violations:
                return True
            
            violations.sort(key=lambda x: x['radius'], reverse=True)
            worst = violations[0]
            
            point = worst['point']
            center = worst['center']
            radius = worst['radius']
            
            radial_vec = self.P @ (point - center)
            if radius < 1e-12:
                continue
            
            dir_radial = radial_vec / radius
            target_point = center + dir_radial * (self.R - self.eps)
            error = self.P @ (target_point - point)
            
            J_tip = np.zeros((3, self.model.nv))
            mujoco.mj_jacBodyCom(self.model, self.data, J_tip, None, self.body_tool_tip)
            J = self.P @ J_tip[:, self.main_ids]
            
            lam = 0.12
            try:
                dq = np.linalg.solve(J.T@J + lam**2*np.eye(len(self.main_ids)), J.T@error)
            except np.linalg.LinAlgError:
                return False
            
            dq_step = np.clip(dq/8.0, -0.10, 0.10)
            for _s in range(8):
                for i, jid in enumerate(self.main_ids):
                    self.data.qpos[jid] += dq_step[i]
                self._apply_limits()
                mujoco.mj_forward(self.model, self.data)
        
        return False

    def _track_direction(self, dir_unit, iters=6, tol=5e-3):
        tool_pos = self.data.xpos[self.body_tool_tip].copy()
        dist_from_entry = np.linalg.norm(tool_pos - self.cavity_bot)
        ideal_pos = self.cavity_bot + dist_from_entry * dir_unit
        
        for _ in range(iters):
            tool_pos = self.data.xpos[self.body_tool_tip].copy()
            error = self.P @ (ideal_pos - tool_pos)
            
            if np.linalg.norm(error) < tol:
                return True
            
            J = np.zeros((3, self.model.nv))
            mujoco.mj_jacBodyCom(self.model, self.data, J, None, self.body_tool_tip)
            J_proj = self.P @ J[:, self.main_ids]
            
            lam = 0.10
            try:
                dq = np.linalg.solve(J_proj.T@J_proj + lam**2*np.eye(len(self.main_ids)), J_proj.T@error)
            except np.linalg.LinAlgError:
                return False
            
            dq_step = np.clip(dq/6.0, -0.15, 0.15)
            for _s in range(6):
                for i, jid in enumerate(self.main_ids):
                    self.data.qpos[jid] += dq_step[i]
                self._apply_limits()
                mujoco.mj_forward(self.model, self.data)
        
        return False

    def _apply_limits(self):
        for name, jid in self.jids.items():
            if jid != -1 and jid < self.model.nq:
                if hasattr(self.model, 'jnt_limited') and self.model.jnt_limited[jid]:
                    lo, hi = self.model.jnt_range[jid]
                    self.data.qpos[jid] = float(np.clip(self.data.qpos[jid], lo, hi))

    def run(self, seconds=3600, dt=0.016):
        rend = SimpleRenderer(self.model, self.data, title="Nasal Cavity Constraint - Fixed")
        print("🎮 控制：↑↓ 俯仰  ←→ 偏航  A/D 缩/伸  R 复位  空格 暂停  Esc 退出")
        print("✅ 修复：不按按键时保持静止\n")
        
        steps = int(seconds/dt)
        frame_count = 0
        
        while steps > 0:
            steps -= 1
            frame_count += 1
            if rend.should_close(): break
            rend.poll()

            v_alpha = v_beta = v_line = 0.0
            if glfw.get_key(rend.window, glfw.KEY_UP)    == glfw.PRESS: v_alpha += +1.0
            if glfw.get_key(rend.window, glfw.KEY_DOWN)  == glfw.PRESS: v_alpha += -1.0
            if glfw.get_key(rend.window, glfw.KEY_LEFT)  == glfw.PRESS: v_beta  += +1.0
            if glfw.get_key(rend.window, glfw.KEY_RIGHT) == glfw.PRESS: v_beta  += -1.0
            if glfw.get_key(rend.window, glfw.KEY_A)     == glfw.PRESS: v_line  += -1.0
            if glfw.get_key(rend.window, glfw.KEY_D)     == glfw.PRESS: v_line  += +1.0
            if glfw.get_key(rend.window, glfw.KEY_R)     == glfw.PRESS: 
                self.alpha = 0.0; self.beta = 0.0; time.sleep(0.12)
            if glfw.get_key(rend.window, glfw.KEY_SPACE) == glfw.PRESS:
                self.paused = not self.paused; time.sleep(0.12)
            if glfw.get_key(rend.window, glfw.KEY_ESCAPE)== glfw.PRESS: break

            if not self.paused:
                self.alpha += np.deg2rad(self.angle_speed_deg)*v_alpha*dt
                self.beta  += np.deg2rad(self.angle_speed_deg)*v_beta *dt

                if self.jid_line != -1 and v_line != 0.0:
                    self.data.qpos[self.jid_line] += self.line_speed*v_line*dt
                    self._apply_limits()
                    mujoco.mj_forward(self.model, self.data)

                # ✅ 关键修改：只在有键盘输入时才执行约束控制
                has_input = (v_alpha != 0 or v_beta != 0 or v_line != 0)
                
                if has_input:
                    d = self._desired_dir()
                    for _ in range(3):
                        self._enforce_nasal_cavity(max_inner=10, tol=5e-4)
                        self._track_direction(d, iters=4, tol=5e-3)
                    
                    ok = self._enforce_nasal_cavity(max_inner=20, tol=5e-4)
                    
                    if not ok:
                        self.alpha *= 0.96
                        self.beta *= 0.96
                # ✅ 没有输入时：跳过约束控制，保持静止

                if self.debug and frame_count % 30 == 0:
                    max_r, violations, satisfied = self._check_nasal_cavity_constraint()
                    status = "✅ 在鼻腔内" if satisfied else f"❌ 越界 {len(violations)}点"
                    mode = "🔴 运动" if has_input else "⚪ 静止"
                    print(f"Frame {frame_count:5d} | 最大半径: {max_r*1000:6.3f}mm / {self.R*1000:.2f}mm  {status}  {mode}")

            rend.render()
            time.sleep(dt)
        
        rend.close()

def main():
    ctrl = NasalCavityConstraint(
        MODEL_PATH,
        cavity_radius=0.020,
        eps=5e-4,
        n_check_points=15,
        debug=True
    )
    ctrl.run(seconds=3600, dt=0.016)
    print("\n✅ 退出")

if __name__ == "__main__":
    main()
