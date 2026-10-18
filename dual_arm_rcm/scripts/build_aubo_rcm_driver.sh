#!/usr/bin/env bash
# Build ROS 2 packages only; never starts a driver or robot.
set -eo pipefail
rcm_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="${rcm_repo}/.ros2_build/python:${PYTHONPATH:-}"
cd "${rcm_repo}"
/usr/bin/python3 -m colcon build --base-paths ros2_runtime aubo_rcm_driver_v1 dual_arm_rcm \
  --build-base .ros2_build/build --install-base .ros2_build/install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON "$@"
/usr/bin/python3 -m colcon test --build-base .ros2_build/build \
  --install-base .ros2_build/install --packages-select surgical_rcm_runtime aubo_rcm_driver dual_arm_rcm \
  --event-handlers console_direct+
/usr/bin/python3 -m colcon test-result --test-result-base .ros2_build/build --verbose
