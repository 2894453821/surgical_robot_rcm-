# RTDE migration validation — 2026-09-21

This section reports the current RTDE change. All sections below the historical
separator describe the earlier RPC-feedback implementation, not RTDE measurements.

- Actual linked SDK: `aubo_driver/vendor/aubo_sdk`, version
  `0.24.1-rc.3+318754d`. Verified `RtdeClient`, `setTopic`, `subscribe` and
  `InputParser::popVectorDouble` in the installed `aubo_sdk/rtde.h`.
- `bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh`: production node compiled
  and linked against that SDK and ROS Noetic; original two C++ tests passed.
- Conventional `catkin_make` in `.rcm_build/catkin_check` built both
  `aubo_rcm_driver` and `dual_arm_rcm`, including the final additional tests.
  Build command: `catkin_make -C .rcm_build/catkin_check
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=RelWithDebInfo
  -DCATKIN_ENABLE_TESTING=ON -j2` (ROS Noetic and parent overlay sourced).
- `ctest --output-on-failure` from `.rcm_build/catkin_check/build`: **3/3 passed**
  (`driver_runtime`, `servo_guard`, and catkin's pose-gate Python test target).
- Modified Python files passed `python3 -m py_compile`, including under the
  project `surgical_robot` environment.
- Full Python suite: **27/28 passed**. The one failure is
  `test_hardware_target_lead.HardwareTargetLeadTest.test_rcm_slowdown_and_recovery_are_unchanged`:
  the current, pre-existing solver fixes `slowdown = 1`, while the test expects
  0.5 at 0.4 mm. Re-running this test with the pre-change runtime and adapter
  backups reproduced the identical failure. Neither the solver nor that test
  was changed in this migration.

New/updated regression coverage:

- RTDE uses port 30010 and the output recipe `R1_actual_q` at 100 Hz.
- A 180 ms blocked Servo RPC does not prevent new actual feedback; feedback
  remains younger than 60 ms during the stall. The delayed Servo call faults
  and does not trigger command replay.
- Intermediate commands received during a 40 ms RPC are overwritten; the next
  dispatched command is the latest recovery target. Sequence and overwrite
  counters reflect selection, without holding the target lock during RPC.
- Duplicate/reordered ROS feedback sequences do not refresh watchdog age;
  uint32 wrap and skipped frames are supported.
- RCM solves once per new feedback and retains the previous command otherwise;
  release handling and 60 ms stale-feedback protection remain effective.
- RCM error threshold remains 0.01 m. Logging now derives 10 mm from that constant,
  and a test verifies the text follows a changed constant as well.

No robot connection or physical motion was performed for this migration.
Offline tests validate software scheduling and overwrite behavior, not the real
controller's internal buffering or physical tracking dynamics. Real 100 Hz RTDE
availability, feedback age distribution during ServoJ, target/actual convergence
and fast-motion RCM accuracy remain to be measured on hardware.

---

# Integration validation — 2026-09-21

- Production C++ node built and linked against installed ROS Noetic and the
  existing vendor AUBO SDK. Shared-library resolution passed. Vendor headers
  emit unused-parameter warnings; build completed successfully.
- CTest: **2/2 passed** (`driver_runtime`, `servo_guard`).
- Python/MuJoCo regression suite: **26/26 passed** in `surgical_robot` Python 3.11.
- ROS parsed all three launch files successfully: standalone driver, shadow
  entry, and right-arm hardware entry. Each resolves exactly one new driver node.
- ROS executable lookup resolves the newly built `.rcm_build/devel` binary.
- Modified Python files compile; environment/build shell scripts pass syntax checks.

Fault injection covers independent feedback during a 90 ms Servo RPC stall,
no further sends after fault, nonzero SDK return, command/feedback timeout,
target lead over 0.03 rad, fault persistence across enable requests, unconfirmed
Servo exit, source timestamp freshness and missed-deadline skipping.
Upper-loop tests exercise 100 Hz supervision with 50 Hz feedback, repeated-target
heartbeats, immediate clutch release, stale/reordered samples and fixed-pose hold.

Two pre-existing Python failures hardcoded a 0.3 mm translation step while the
current user configuration contains 0.6 mm. Tests now verify preservation of the
loaded configuration; the configuration was not changed by this integration.

The offline tests above did not connect to a robot or perform physical motion,
OMEGA7 acquisition or GUI interaction. SDK/ROS doubles validate software behavior, not real trajectory-queue
semantics, tracking speed or RCM accuracy. Those still require the on-site
feedback/hold/small-movement sequence in README.md. V1 auto return is unavailable
and explicitly disabled in the alignment panel.


## Live feedback-only test — 2026-09-21

Executed the newly built `aubo_rcm_driver_node` for a 20-second observation
window with `motion_enabled=false` on a dedicated local ROS master. The old
`aubo_joint_reader` executable was not launched. No control/target publisher
was created; Servo was not enabled. Test processes were shut down afterwards.

| Metric | Observed value |
| --- | ---: |
| Joint feedback samples | 989 |
| Receive frequency | 49.999 Hz |
| Mean / p95 / maximum receive interval | 20.000 / 20.850 / 21.466 ms |
| Mean / p95 / maximum source age | 1.514 / 2.266 / 2.698 ms |
| Sampled feedback RPC mean / maximum | 1.054 / 1.253 ms |
| Receive intervals over 60 ms | 0 |
| Driver states | CONNECTED, INACTIVE |
| Result | PASS |

RPC statistics are from 19 periodic timing snapshots, not every RPC call.
Raw metrics and observed ROS graph: [feedback_test_report.json](feedback_test_report.json).
These results validate the live feedback path only; Servo execution, OMEGA7
tracking and physical RCM accuracy remain untested.

Before this run, fixed shutdown so a feedback-only session never calls
`setServoModeSelect(0)`. Shutdown retries Servo exit only if this driver's own
mode transition remains unconfirmed. The C++ runtime test now covers this case;
both CTest executables passed after rebuilding the production node.
