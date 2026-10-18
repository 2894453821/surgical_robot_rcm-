#!/usr/bin/env python3
"""Latch the initial measured AUBO pose and hold it as the ServoJ target.

This is a no-intentional-motion smoke test for the minimal driver. It waits for
fresh joint feedback, republishes the latched pose at 50 Hz, then asks the
driver to enter RCM servo mode. Ctrl-C disables servo mode.
"""
import math
import threading
import time

import surgical_rcm_runtime as ros
from sensor_msgs.msg import JointState
from std_msgs.msg import String

JOINTS = (
    "shoulder_joint", "upperArm_joint", "foreArm_joint",
    "wrist1_joint", "wrist2_joint", "wrist3_joint",
)


class HoldCurrent:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = None
        self.last_rx = 0.0
        self.held_target = None
        self.enable_requested = False
        self.target_pub = ros.Publisher(
            "/aubo_i5/joint_target_command", JointState, queue_size=1)
        self.control_pub = ros.Publisher(
            "/aubo_i5/control_command", String, queue_size=1)
        self.status = ""
        ros.Subscriber(
            "/aubo_i5/joint_states", JointState, self.on_state,
            queue_size=1, tcp_nodelay=True)
        ros.Subscriber(
            "/aubo_i5/control_status", String, self.on_status, queue_size=1)

    def on_state(self, msg):
        if len(msg.name) != len(msg.position):
            return
        by_name = dict(zip(msg.name, msg.position))
        if any(name not in by_name for name in JOINTS):
            return
        q = [by_name[name] for name in JOINTS]
        age = ros.stamp_seconds(ros.now()) - ros.stamp_seconds(msg.header.stamp)
        if not all(math.isfinite(value) for value in q) or not 0 <= age <= .10:
            return
        with self.lock:
            self.latest = q
            self.last_rx = time.monotonic() - age

    def on_status(self, msg):
        self.status = msg.data

    def publish_target(self):
        with self.lock:
            if self.latest is None:
                return False
            if time.monotonic() - self.last_rx > 0.10:
                return False
            if self.held_target is None:
                self.held_target = list(self.latest)
            q = list(self.held_target)
        msg = JointState()
        msg.header.stamp = ros.now()
        msg.name = list(JOINTS)
        msg.position = q
        self.target_pub.publish(msg)
        return True

    def run(self):
        # Never share command topics with the RCM controller or another tester.
        ros.sleep(0.5)  # Allow DDS endpoint discovery before the fail-closed graph check.
        ros.assert_command_sources(("/aubo_i5/joint_target_command", "/aubo_i5/control_command"))
        deadline = time.monotonic() + 5.0
        rate = ros.Rate(50)
        while not ros.is_shutdown() and time.monotonic() < deadline:
            if self.publish_target():
                break
            rate.sleep()
        else:
            raise RuntimeError("No fresh /aubo_i5/joint_states within 5 s")

        # Pre-fill the latest-command buffer before enabling.
        for _ in range(10):
            if not self.publish_target():
                raise RuntimeError("Joint feedback became stale before enable")
            rate.sleep()

        self.enable_requested = True
        self.control_pub.publish(String(data="enable_rcm_control"))
        enable_deadline = time.monotonic() + 3.0
        acknowledged = False
        ros.logwarn("Requested ServoJ hold-current test; no intentional motion command is generated")

        while not ros.is_shutdown():
            if not self.publish_target():
                ros.logerr("Joint feedback stale; requesting ServoJ disable")
                self.control_pub.publish(String(data="fault_rcm_control"))
                return
            if self.status.startswith("ACTIVE|rcm_six_axis_unlimited"):
                acknowledged = True
            if not acknowledged and time.monotonic() > enable_deadline:
                raise RuntimeError("No ServoJ enable acknowledgement within 3 s")
            if acknowledged and self.status.startswith("INACTIVE"):
                raise RuntimeError("ServoJ became inactive")
            if self.status.startswith(("ERROR", "FAULT")):
                raise RuntimeError("Driver status: " + self.status)
            rate.sleep()


if __name__ == "__main__":
    ros.init_node("aubo_hold_current_test")
    tester = HoldCurrent()
    ros.on_shutdown(
        lambda: tester.control_pub.publish(String(data="disable_rcm_control"))
        if tester.enable_requested else None)
    try:
        tester.run()
    finally:
        if tester.enable_requested:
            tester.control_pub.publish(String(data="disable_rcm_control"))
            time.sleep(.05)

        ros.shutdown()
