import mujoco
import time
import glfw
import numpy as np

def scroll_callback(window, xoffset, yoffset):
    global cam 
    cam.distance *=1 - 0.1 * yoffset
def main():
    global cam
    model = mujoco.MjModel.from_xml_path("/home/lmy/urdf1/urdf/mjmodel.xml")
    data = mujoco.MjData(model)

    if not glfw.init():
        raise Exception("glfw can not be initialized!")

    window = glfw.create_window(1200, 900, "Mujoco Robotik Simulation", None, None)

    if not window:
        glfw.terminate()
        raise Exception("glfw window can not be created!")

    glfw.make_context_current(window)
    glfw.set_scroll_callback(window, scroll_callback)

    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance = 3.0
    cam.azimuth = 90
    cam.elevation = -20

    opt = mujoco.MjvOption()
    pert = mujoco.MjvPerturb()
    scene = mujoco.MjvScene(model, maxgeom=10000)
    con = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)

    end_effector_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "sg6_Link")
    print("End Effector Site ID:", end_effector_body_id)
    if end_effector_body_id == -1:
        raise ValueError("End effector site 'sg6' not found in the model.")
        glfw.terminate()
        return
    
    while not glfw.window_should_close(window):
        end_effector_pos = data.body(end_effector_body_id).xpos
        print("End Effector Position:", end_effector_pos)   
        mujoco.mj_step(model, data)
        viewport = mujoco.MjrRect(0, 0, 1200, 900)
        mujoco.mjv_updateScene(
            model,
            data,
            opt,
            pert,
            cam,
            mujoco.mjtCatBit.mjCAT_ALL.value,
            scene,
        )
        mujoco.mjr_render(viewport, scene, con)
        glfw.swap_buffers(window)
        glfw.poll_events()
    glfw.terminate()
if __name__ == "__main__":
    main()
