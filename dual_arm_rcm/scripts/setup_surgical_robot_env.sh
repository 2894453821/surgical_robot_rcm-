#!/usr/bin/env bash
# ROS 2 Jazzy uses Ubuntu Python 3.12, not the old Python 3.11 Conda runtime.
_rcm_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="${_rcm_repo}/.ros2_build/python:${PYTHONPATH:-}"
if [[ -f "${_rcm_repo}/.ros2_build/install/setup.bash" ]]; then
  source "${_rcm_repo}/.ros2_build/install/setup.bash"
else
  echo "Build first: bash ${_rcm_repo}/dual_arm_rcm/scripts/build_aubo_rcm_driver.sh" >&2
fi
export OMEGA7_DHD_LIBRARY="${OMEGA7_DHD_LIBRARY:-${_rcm_repo}/../src/surgical_robot_master/lib/libdhd.so.3.14.0}"
unset _rcm_repo
