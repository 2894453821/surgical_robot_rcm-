#!/usr/bin/env python3
"""Display the recorded inverted pose without hardware or physics stepping."""
import time
import numpy as np
from mujoco import viewer
from run_left_rcm_control import load_scene, add_marker


def main():
    model, data, config = load_scene()
    with viewer.launch_passive(model, data) as handle:
        handle.cam.lookat[:] = [0, 0, 1.0]
        handle.cam.distance = 2.8
        handle.cam.azimuth = 135
        handle.cam.elevation = -20
        add_marker(handle.user_scn, np.array(config['left']['point_world_m']),
                   0.008, [1, 0, 0, 1])
        print('倒置位参考构型；红球为RCM点。仅静态查看，不连接OMEGA7。', flush=True)
        while handle.is_running():
            handle.sync()
            time.sleep(1 / 60)


if __name__ == '__main__':
    main()
