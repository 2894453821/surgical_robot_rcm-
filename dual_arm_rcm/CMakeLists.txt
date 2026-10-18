cmake_minimum_required(VERSION 3.16)
project(dual_arm_rcm)
find_package(ament_cmake REQUIRED)
# Keep the scripts together: simulation entry points resolve assets relative to
# their source file. Small installed launchers run the scripts from package share.
foreach(entry run_pose_gated_rcm rcm_state_viewer run_hardware_migration run_omega7_decoupled)
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/${entry}.py"
"#!/usr/bin/python3
import runpy, sys
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
p = Path(get_package_share_directory('dual_arm_rcm')) / 'scripts' / '${entry}.py'
sys.path.insert(0, str(p.parent))
runpy.run_path(str(p), run_name='__main__')
")
  install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/${entry}.py" DESTINATION lib/${PROJECT_NAME})
endforeach()
install(DIRECTORY config launch models scripts DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS PATTERN "__pycache__" EXCLUDE PATTERN ".vscode" EXCLUDE
  PATTERN "*.launch" EXCLUDE)
# Required by model materialization and OMEGA7's reader; install these alongside
# the model package so installed entry points work outside the source tree.
install(DIRECTORY ../aubo-dual-arm-sim ../sdk-3.17.7 DESTINATION share
  USE_SOURCE_PERMISSIONS PATTERN "__pycache__" EXCLUDE PATTERN ".git" EXCLUDE)
install(DIRECTORY ../end/meshes DESTINATION share/end)
install(DIRECTORY ../urdf1/meshes DESTINATION share/urdf1)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(pose_gate tests/test_pose_gate.py)
endif()
ament_package()
