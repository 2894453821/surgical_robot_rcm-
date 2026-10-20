#!/usr/bin/env python3
"""Receive latest scene state only. This node cannot publish AUBO commands."""

from pathlib import Path
import json
import sys
import time

import mujoco
from mujoco import viewer
import numpy as np
import surgical_rcm_runtime as ros
from std_msgs.msg import Float64MultiArray, String
from line_ads_display import line_ads_text


def main():
    ros.init_node("rcm_state_viewer")
    model_path = ros.get_param("~model_path", str(
        Path(__file__).resolve().parents[1] / "models" / "dual_i5h_with_surgical_end_effectors.xml"))
    model = mujoco.MjModel.from_xml_path(model_path)
    data = mujoco.MjData(model)
    ros.loginfo("RCM Viewer 模型已加载，正在打开独立显示窗口")
    count = model.nq + model.nu + model.nbody * 7 + 6
    latest = [None]
    latest_ads = [None]

    def receive_signals(message):
        try:
            row = json.loads(message.data)
            if row.get("line_ads") is not None:
                latest_ads[0] = row["line_ads"]
        except (ValueError, TypeError, AttributeError):
            pass

    ros.Subscriber("/surgical_rcm/control_signals", String, receive_signals,
                   queue_size=1, buff_size=1024 * 1024, tcp_nodelay=True)

    def receive(message):
        if len(message.data) == count:
            latest[0] = message.data  # replace, never replay old frames

    ros.Subscriber("/surgical_rcm/simulation_state", Float64MultiArray,
                     receive, queue_size=1, buff_size=1024 * 1024, tcp_nodelay=True)
    keys = ros.Publisher("/surgical_rcm/viewer_key", String, queue_size=1)
    timing = ros.Publisher("/surgical_rcm/viewer_timing", String, queue_size=1)

    def key_callback(key):
        event = {32: "pause", ord("T"): "mode", ord("t"): "mode",
                 ord("Q"): "quit", ord("q"): "quit"}.get(key)
        if event:
            keys.publish(event)

    # No control-worker imports: viewing cannot open OMEGA7 or an AUBO SDK.
    from run_left_rcm_control import add_marker
    with viewer.launch_passive(model, data, key_callback=key_callback,
                               show_left_ui=False, show_right_ui=False) as handle:
        handle.cam.distance, handle.cam.azimuth, handle.cam.elevation = 1.0, 135, -18
        rcm_marker = add_marker(handle.user_scn, [0, 0, 0], .009, [1, .02, .02, 1])
        target_marker = add_marker(handle.user_scn, [0, 0, 0], .003, [1, .85, .05, 1])
        centered = False
        last_begin = last_report = time.monotonic()
        periods = []
        while not ros.is_shutdown() and handle.is_running():
            begin = time.monotonic()
            periods.append(1000 * (begin - last_begin))
            last_begin = begin
            snapshot = latest[0]
            if snapshot is not None:
                values = np.asarray(snapshot)
                if not np.isfinite(values).all():
                    time.sleep(1 / 30)
                    continue
                offset = 0
                for array in (data.qpos, data.ctrl, model.body_pos, model.body_quat):
                    size = array.size
                    array[:] = values[offset:offset + size].reshape(array.shape)
                    offset += size
                data.qvel[:] = 0.0
                mujoco.mj_forward(model, data)
                rcm, target = values[-6:-3], values[-3:]
                handle.user_scn.geoms[rcm_marker].pos[:] = rcm
                handle.user_scn.geoms[target_marker].pos[:] = target
                if not centered:
                    handle.cam.lookat[:] = rcm
                    centered = True
            labels, values = line_ads_text(latest_ads[0], time.monotonic())
            handle.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150,
                              mujoco.mjtGridPos.mjGRID_TOPLEFT, labels, values))
            handle.sync()
            if begin - last_report >= 1.0:
                intervals = np.asarray(periods)
                timing.publish(json.dumps(dict(
                    mean_ms=float(intervals.mean()), std_ms=float(intervals.std()),
                    min_ms=float(intervals.min()), max_ms=float(intervals.max()),
                    hz=float(1000 / intervals.mean()))))
                periods.clear()
                last_report = begin
            time.sleep(max(0.0, 1 / 30 - (time.monotonic() - begin)))
    # Closing the window never sends quit, disables servo, or shuts down peers.


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    finally:
        ros.shutdown()
