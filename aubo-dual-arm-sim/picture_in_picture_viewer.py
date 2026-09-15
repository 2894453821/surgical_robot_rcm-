"""
文件作用：
    提供一个 MuJoCo OpenGL 画中画窗口。主画面使用可由鼠标操控的自由相机，
    右下角持续渲染模型中的 ``front_view`` 固定正面相机。

输入：
    MuJoCo ``MjModel`` 和 ``MjData``；模型中必须存在名为 ``front_view``
    的 camera。窗口每次 ``sync()`` 都使用同一份仿真数据渲染两个视口。

输出：
    一个 GLFW 三维窗口。左键拖动旋转，右键拖动平移，滚轮缩放；右下角
    画面只用于观察，不接收鼠标控制。

运行方式：
    不单独运行，由 ``run_mujoco.py`` 和 ``run_omega_mujoco.py`` 调用。

安全边界：
    本模块只负责显示，不修改关节、TCP、主手、AUBO SDK 或 ADS 数据。
"""

from __future__ import annotations

import glfw
import mujoco


class PictureInPictureViewer:
    """在同一 GLFW 窗口内渲染自由主视角与右下角固定正面视角。"""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        title: str = "AUBO 双臂 MuJoCo — 右下角为正面视角",
        width: int = 1280,
        height: int = 900,
        visible: bool = True,
    ) -> None:
        self.model = model
        self.data = data
        self._closed = False
        self._last_cursor = (0.0, 0.0)

        if not glfw.init():
            raise RuntimeError("GLFW 初始化失败，无法创建 MuJoCo 画中画窗口")
        glfw.window_hint(glfw.VISIBLE, glfw.TRUE if visible else glfw.FALSE)
        self._window = glfw.create_window(width, height, title, None, None)
        if self._window is None:
            glfw.terminate()
            raise RuntimeError("GLFW 窗口创建失败")

        glfw.make_context_current(self._window)
        # 画面频率由上层调度器限制为60 Hz；这里关闭垂直同步阻塞，避免
        # swap_buffers等待显示器刷新而拖慢500 Hz MuJoCo控制循环。
        glfw.swap_interval(0)
        self.cam = mujoco.MjvCamera()
        self._front_cam = mujoco.MjvCamera()
        self._option = mujoco.MjvOption()
        self._scene = mujoco.MjvScene(model, maxgeom=10_000)
        self._context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)
        mujoco.mjv_defaultFreeCamera(model, self.cam)
        mujoco.mjv_defaultCamera(self._front_cam)

        front_camera_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_CAMERA, "front_view"
        )
        if front_camera_id < 0:
            self.close()
            raise RuntimeError("MuJoCo 模型缺少 front_view 正面相机")
        self._front_cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        self._front_cam.fixedcamid = front_camera_id

        glfw.set_mouse_button_callback(self._window, self._on_mouse_button)
        glfw.set_cursor_pos_callback(self._window, self._on_cursor_move)
        glfw.set_scroll_callback(self._window, self._on_scroll)
        glfw.set_key_callback(self._window, self._on_key)

    def _on_mouse_button(self, window, button, action, mods) -> None:
        del button, action, mods
        self._last_cursor = glfw.get_cursor_pos(window)

    def _on_cursor_move(self, window, xpos: float, ypos: float) -> None:
        dx = xpos - self._last_cursor[0]
        dy = ypos - self._last_cursor[1]
        self._last_cursor = (xpos, ypos)

        left = glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS
        right = glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS
        middle = glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_MIDDLE) == glfw.PRESS
        if not (left or right or middle):
            return

        _, height = glfw.get_window_size(window)
        if height <= 0:
            return
        shift = (
            glfw.get_key(window, glfw.KEY_LEFT_SHIFT) == glfw.PRESS
            or glfw.get_key(window, glfw.KEY_RIGHT_SHIFT) == glfw.PRESS
        )
        if right:
            mouse_action = (
                mujoco.mjtMouse.mjMOUSE_MOVE_H
                if shift
                else mujoco.mjtMouse.mjMOUSE_MOVE_V
            )
        elif left:
            mouse_action = (
                mujoco.mjtMouse.mjMOUSE_ROTATE_H
                if shift
                else mujoco.mjtMouse.mjMOUSE_ROTATE_V
            )
        else:
            mouse_action = mujoco.mjtMouse.mjMOUSE_ZOOM
        mujoco.mjv_moveCamera(
            self.model,
            mouse_action,
            dx / height,
            dy / height,
            self._scene,
            self.cam,
        )

    def _on_scroll(self, window, xoffset: float, yoffset: float) -> None:
        del window, xoffset
        mujoco.mjv_moveCamera(
            self.model,
            mujoco.mjtMouse.mjMOUSE_ZOOM,
            0.0,
            -0.05 * yoffset,
            self._scene,
            self.cam,
        )

    def _on_key(self, window, key: int, scancode: int, action: int, mods: int) -> None:
        del scancode, mods
        if key == glfw.KEY_ESCAPE and action == glfw.PRESS:
            glfw.set_window_should_close(window, True)

    def is_running(self) -> bool:
        return not self._closed and not glfw.window_should_close(self._window)

    def sync(self) -> None:
        """将同一仿真状态分别绘制到主视口和右下角正面视口。"""
        if not self.is_running():
            return
        glfw.make_context_current(self._window)
        framebuffer_width, framebuffer_height = glfw.get_framebuffer_size(self._window)
        if framebuffer_width <= 0 or framebuffer_height <= 0:
            glfw.poll_events()
            return

        main_viewport = mujoco.MjrRect(0, 0, framebuffer_width, framebuffer_height)
        mujoco.mjv_updateScene(
            self.model,
            self.data,
            self._option,
            None,
            self.cam,
            mujoco.mjtCatBit.mjCAT_ALL,
            self._scene,
        )
        mujoco.mjr_render(main_viewport, self._scene, self._context)

        inset_width = max(280, int(framebuffer_width * 0.31))
        inset_height = max(175, int(inset_width * 9 / 16))
        inset_width = min(inset_width, max(1, framebuffer_width - 32))
        inset_height = min(inset_height, max(1, framebuffer_height - 32))
        margin = 16
        border = mujoco.MjrRect(
            framebuffer_width - inset_width - margin - 4,
            margin - 4,
            inset_width + 8,
            inset_height + 8,
        )
        inset = mujoco.MjrRect(
            framebuffer_width - inset_width - margin,
            margin,
            inset_width,
            inset_height,
        )
        mujoco.mjr_rectangle(border, 0.03, 0.03, 0.03, 1.0)
        mujoco.mjv_updateScene(
            self.model,
            self.data,
            self._option,
            None,
            self._front_cam,
            mujoco.mjtCatBit.mjCAT_ALL,
            self._scene,
        )
        mujoco.mjr_render(inset, self._scene, self._context)

        glfw.swap_buffers(self._window)
        glfw.poll_events()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        window = getattr(self, "_window", None)
        if window is not None:
            glfw.destroy_window(window)
        glfw.terminate()

    def __enter__(self) -> "PictureInPictureViewer":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
