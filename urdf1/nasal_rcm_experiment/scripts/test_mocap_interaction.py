#!/usr/bin/env python3
"""独立测试mocap，并用鼠标绕选中的局部轴旋转。"""

from __future__ import annotations

import time

import glfw
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

def rotation_ring_geoms(segments=32, radius=0.014):
    colors = (
        "1 0.1 0.1 0.72",
        "0.1 1 0.1 0.72",
        "0.1 0.3 1 0.72",
    )
    geoms = []
    for axis in range(3):
        for index in range(segments):
            angle0 = 2.0 * np.pi * index / segments
            angle1 = 2.0 * np.pi * (index + 1) / segments
            point0 = np.zeros(3)
            point1 = np.zeros(3)
            plane_axes = [value for value in range(3) if value != axis]
            point0[plane_axes] = radius * np.array([
                np.cos(angle0), np.sin(angle0)
            ])
            point1[plane_axes] = radius * np.array([
                np.cos(angle1), np.sin(angle1)
            ])
            values = " ".join(
                f"{value:.7f}" for value in np.concatenate((point0, point1))
            )
            geoms.append(
                f'<geom name="ring_{axis}_{index:02d}" type="capsule" '
                f'fromto="{values}" size="0.00045" '
                f'rgba="{colors[axis]}" contype="0" conaffinity="0"/>'
            )
    return "\n".join(geoms)


MODEL_XML = f"""
<mujoco model="mocap_test">
  <option gravity="0 0 0"/>
  <worldbody>
    <geom type="plane" size="0.25 0.25 0.01"
          rgba="0.15 0.20 0.25 1"/>
    <body name="mocap_target" mocap="true" pos="0 0 0.04">
      <geom name="origin" type="sphere" size="0.0018"
            rgba="1 0.85 0 1" contype="0" conaffinity="0"/>
      <geom name="axis_x" type="box" pos="0.010 0 0"
            size="0.010 0.0009 0.0009"
            rgba="1 0.1 0.1 1" contype="0" conaffinity="0"/>
      <geom name="axis_y" type="box" pos="0 0.010 0"
            size="0.0009 0.010 0.0009"
            rgba="0.1 1 0.1 1" contype="0" conaffinity="0"/>
      <geom name="axis_z" type="box" pos="0 0 0.010"
            size="0.0009 0.0009 0.010"
            rgba="0.1 0.3 1 1" contype="0" conaffinity="0"/>
      {rotation_ring_geoms()}
    </body>
    <body pos="0 0 0.002">
      <geom type="sphere" size="0.001" rgba="1 1 1 0.8"
            contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>
"""


class MocapAxisViewer:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_string(MODEL_XML)
        self.data = mujoco.MjData(self.model)
        self.body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "mocap_target"
        )
        self.mocap_id = self.model.body_mocapid[self.body_id]
        self.initial_position = self.data.mocap_pos[self.mocap_id].copy()
        self.initial_quaternion = self.data.mocap_quat[self.mocap_id].copy()

        if not glfw.init():
            raise RuntimeError("GLFW初始化失败")
        self.window = glfw.create_window(
            1100, 760, "Mocap Local-Axis Rotation Test", None, None
        )
        if self.window is None:
            glfw.terminate()
            raise RuntimeError("GLFW窗口创建失败")
        glfw.make_context_current(self.window)
        glfw.swap_interval(1)

        self.camera = mujoco.MjvCamera()
        self.option = mujoco.MjvOption()
        self.scene = mujoco.MjvScene(self.model, maxgeom=1000)
        self.context = mujoco.MjrContext(
            self.model, mujoco.mjtFontScale.mjFONTSCALE_150.value
        )
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.camera.lookat[:] = [0.0, 0.0, 0.04]
        self.camera.distance = 0.18
        self.camera.azimuth = 135
        self.camera.elevation = -20

        self.last_x = 0.0
        self.last_y = 0.0
        self.left_down = False
        self.right_down = False
        self.middle_down = False
        self.shift_down = False
        self.selected_axis = None
        self.drag_tangent_screen = np.array([1.0, 0.0])
        self.axis_names = {"axis_x": 0, "axis_y": 1, "axis_z": 2}
        self.ring_geom_ids = {axis: [] for axis in range(3)}
        for geom_id in range(self.model.ngeom):
            name = mujoco.mj_id2name(
                self.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id
            )
            if name and name.startswith("ring_"):
                self.ring_geom_ids[int(name.split("_")[1])].append(geom_id)

        glfw.set_cursor_pos_callback(self.window, self.on_cursor)
        glfw.set_mouse_button_callback(self.window, self.on_button)
        glfw.set_scroll_callback(self.window, self.on_scroll)
        glfw.set_key_callback(self.window, self.on_key)
        mujoco.mj_forward(self.model, self.data)
        self.update_scene()

    def update_scene(self):
        mujoco.mjv_updateScene(
            self.model, self.data, self.option, None, self.camera,
            mujoco.mjtCatBit.mjCAT_ALL, self.scene,
        )

    def select_axis(self, x, y):
        width, height = glfw.get_framebuffer_size(self.window)
        if width <= 0 or height <= 0:
            return None, None
        geom_id = np.array([-1], dtype=np.int32)
        flex_id = np.array([-1], dtype=np.int32)
        skin_id = np.array([-1], dtype=np.int32)
        selected_point = np.zeros(3)
        mujoco.mjv_select(
            self.model, self.data, self.option, width / height,
            x / width, 1.0 - y / height, self.scene,
            selected_point, geom_id, flex_id, skin_id,
        )
        if geom_id[0] < 0:
            return None, None
        name = mujoco.mj_id2name(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, int(geom_id[0])
        )
        if name in self.axis_names:
            return self.axis_names[name], selected_point
        if name and name.startswith("ring_"):
            return int(name.split("_")[1]), selected_point
        return None, None

    def update_ring_highlight(self):
        base_colors = (
            np.array([1.0, 0.1, 0.1, 0.72]),
            np.array([0.1, 1.0, 0.1, 0.72]),
            np.array([0.1, 0.3, 1.0, 0.72]),
        )
        for axis, geom_ids in self.ring_geom_ids.items():
            color = base_colors[axis].copy()
            if self.selected_axis is None:
                color[3] = 0.72
            elif axis == self.selected_axis:
                color[:3] = np.minimum(1.0, color[:3] + 0.35)
                color[3] = 1.0
            else:
                color[3] = 0.18
            self.model.geom_rgba[geom_ids] = color

    def set_drag_tangent(self, selected_point):
        center = self.data.xpos[self.body_id].copy()
        body_rotation = self.data.xmat[self.body_id].reshape(3, 3)
        axis_world = body_rotation[:, self.selected_axis]
        radial = selected_point - center
        tangent = np.cross(axis_world, radial)
        tangent_norm = np.linalg.norm(tangent)
        if tangent_norm < 1e-10:
            self.drag_tangent_screen = np.array([1.0, 0.0])
            return
        tangent /= tangent_norm
        head = np.zeros(3)
        forward = np.zeros(3)
        up = np.zeros(3)
        mujoco.mjv_cameraInModel(
            head, forward, up, self.scene
        )
        right = np.cross(forward, up)
        right /= np.linalg.norm(right)
        screen = np.array([
            np.dot(tangent, right),
            -np.dot(tangent, up),
        ])
        norm = np.linalg.norm(screen)
        self.drag_tangent_screen = (
            screen / norm if norm > 1e-8 else np.array([1.0, 0.0])
        )

    def rotate_local_axis(self, axis, angle):
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(
            matrix, self.data.mocap_quat[self.mocap_id]
        )
        rotation_vector = np.zeros(3)
        rotation_vector[axis] = angle
        rotated = (
            matrix.reshape(3, 3)
            @ Rotation.from_rotvec(rotation_vector).as_matrix()
        )
        mujoco.mju_mat2Quat(
            self.data.mocap_quat[self.mocap_id], rotated.reshape(9)
        )

    def translate_in_view_plane(self, dx, dy):
        camera = self.scene.camera[0]
        forward = np.asarray(camera.forward)
        up = np.asarray(camera.up)
        right = np.cross(forward, up)
        right /= np.linalg.norm(right)
        up = up / np.linalg.norm(up)
        scale = self.camera.distance / 600.0
        self.data.mocap_pos[self.mocap_id] += (
            -dx * scale * right + dy * scale * up
        )

    def on_button(self, window, button, action, mods):
        down = action == glfw.PRESS
        x, y = glfw.get_cursor_pos(window)
        self.last_x, self.last_y = x, y
        self.shift_down = bool(mods & glfw.MOD_SHIFT)
        if button == glfw.MOUSE_BUTTON_LEFT:
            self.left_down = down
            if down and not self.shift_down:
                self.selected_axis, selected_point = self.select_axis(x, y)
                labels = ("X/红", "Y/绿", "Z/蓝")
                if self.selected_axis is None:
                    print("未选中旋转环；请点击红、绿或蓝色圆环。")
                else:
                    print(f"已选中局部{labels[self.selected_axis]}轴")
                    self.set_drag_tangent(selected_point)
                self.update_ring_highlight()
        elif button == glfw.MOUSE_BUTTON_RIGHT:
            self.right_down = down
        elif button == glfw.MOUSE_BUTTON_MIDDLE:
            self.middle_down = down

    def on_cursor(self, window, x, y):
        dx, dy = x - self.last_x, y - self.last_y
        self.last_x, self.last_y = x, y
        if self.left_down and self.shift_down:
            self.translate_in_view_plane(dx, dy)
        elif self.left_down and self.selected_axis is not None:
            tangent_pixels = np.dot(
                np.array([dx, dy]), self.drag_tangent_screen
            )
            self.rotate_local_axis(
                self.selected_axis, tangent_pixels * 0.012
            )
        elif self.right_down:
            mujoco.mjv_moveCamera(
                self.model, mujoco.mjtMouse.mjMOUSE_ROTATE_H,
                dx / 1000.0, 0.0, self.scene, self.camera,
            )
            mujoco.mjv_moveCamera(
                self.model, mujoco.mjtMouse.mjMOUSE_ROTATE_V,
                0.0, -dy / 1000.0, self.scene, self.camera,
            )
        elif self.middle_down:
            mujoco.mjv_moveCamera(
                self.model, mujoco.mjtMouse.mjMOUSE_MOVE_H,
                dx / 1000.0, 0.0, self.scene, self.camera,
            )
            mujoco.mjv_moveCamera(
                self.model, mujoco.mjtMouse.mjMOUSE_MOVE_V,
                0.0, -dy / 1000.0, self.scene, self.camera,
            )

    def on_scroll(self, window, x_offset, y_offset):
        del window, x_offset
        self.camera.distance = float(np.clip(
            self.camera.distance * (1.0 - 0.08 * y_offset),
            0.04, 1.0,
        ))

    def on_key(self, window, key, scancode, action, mods):
        del scancode, mods
        if action not in (glfw.PRESS, glfw.REPEAT):
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_R:
            self.data.mocap_pos[self.mocap_id] = self.initial_position
            self.data.mocap_quat[self.mocap_id] = self.initial_quaternion
        elif key in (glfw.KEY_X, glfw.KEY_Y, glfw.KEY_Z):
            axis = {
                glfw.KEY_X: 0, glfw.KEY_Y: 1, glfw.KEY_Z: 2,
            }[key]
            self.rotate_local_axis(axis, np.deg2rad(5.0))
        elif key in (glfw.KEY_A, glfw.KEY_S, glfw.KEY_D):
            axis = {
                glfw.KEY_A: 0, glfw.KEY_S: 1, glfw.KEY_D: 2,
            }[key]
            self.rotate_local_axis(axis, -np.deg2rad(5.0))

    def run(self):
        print("点击红/绿/蓝旋转环，沿圆环切向拖动进行局部单轴旋转。")
        print("Shift+左键拖动mocap；右键旋转相机；中键平移相机；滚轮缩放。")
        print("X/Y/Z正转，A/S/D反转，R复位，Esc退出。")
        last_print = 0.0
        try:
            while not glfw.window_should_close(self.window):
                glfw.poll_events()
                mujoco.mj_forward(self.model, self.data)
                self.update_scene()
                width, height = glfw.get_framebuffer_size(self.window)
                viewport = mujoco.MjrRect(0, 0, width, height)
                mujoco.mjr_render(viewport, self.scene, self.context)
                glfw.swap_buffers(self.window)
                now = time.monotonic()
                if now - last_print >= 1.0:
                    print(
                        "mocap位置(mm): "
                        f"{np.round(self.data.mocap_pos[self.mocap_id] * 1000, 2)}"
                    )
                    last_print = now
                time.sleep(0.005)
        finally:
            self.context.free()
            self.scene.free()
            glfw.destroy_window(self.window)
            glfw.terminate()


def main():
    MocapAxisViewer().run()


if __name__ == "__main__":
    main()
