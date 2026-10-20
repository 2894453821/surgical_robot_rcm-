# AUBO RCM driver V1 integration

2026-10-20 line clutch: upper RCM now submits line ADS targets only while its
existing master clutch is active. Release discards queued line work; re-engagement
rebases model displacement onto the last acknowledged PLC target. An SDK write
already in flight remains guarded and cannot be recalled. AUBO hold publication
and the driver's watchdog are unchanged. See [line contract](../dual_arm_rcm/LINE_ADS.md).

2026-10-20 full startup fix: a nonblocking shared-memory slot retains the latest
master sample and its original timestamp instead of queued old samples. ADS
connection/alignment completes before master acquisition starts. During AUBO
enable waits, the controlling thread checks master health every 10 ms; regular
line publication requires enable confirmation and master engagement. Normal shutdown also
requests driver/ADS stop before joining the master. Driver limits are unchanged.
See [validation record](../dual_arm_rcm/analysis/omega_process_20261020.md).

2026-10-20 acquisition startup fix: queued pre-initialization heartbeats must not
rewind the post-initialization lease. Reproduced with a slow fake device; heartbeat
timestamps now advance monotonically. Driver behavior and timeouts are unchanged.

2026-10-20 acquisition isolation: hardware RCM now starts OMEGA7 in a separate
Python interpreter, avoiding shared-GIL contention with RCM computation.
Bounded nonblocking IPC preserves source timestamps and consumer heartbeat.
ADS retains its asynchronous writer; the C++ driver and its 80 ms command
watchdog are unchanged. Acquisition channel reset/EOF now reports a worker fault.
128 offline regression tests and 12 build tests passed; installation was verified.
Restart with the existing version2 command. No hardware validation has been performed.
See [record](../dual_arm_rcm/analysis/omega_process_20261020.md).

2026-10-20 pose-return refresh: the upper adapter now uses a single 20 ms
fixed-goal publisher independent of Tk/model processing and fresh-frame gating.
The driver's 80 ms target watchdog is unchanged. The publisher checks an 80 ms
UI lease, 100 ms feedback freshness and source/driver status; faults request
stop. It is stopped/joined before mode transition. No automatic retry/reset.
Pose-return errors stay visible in the upper panel with motion actions disabled.
118 full offline tests and the subsequently expanded 8-test focused suite passed;
hardware validation pending. See
[record](../dual_arm_rcm/analysis/pose_return_stream_20261020.md).

2026-10-20 scheduling update: upper line ADS writes now run on one dedicated
worker, with a latest-only mailbox. AUBO target publication no longer waits
for the ADS reply. Errors or unacknowledged work exceeding 50 ms trigger
the existing upper fault path. Pending work is discarded on exit; an in-flight
SDK call cannot be undone. AUBO driver code and watchdogs are unchanged.
Viewer signals are coalesced to ~30 Hz; per-cycle trace remains available.
This is not synchronized physical actuation or a measured line feedback loop.
The idle false alarm has been corrected: an already delivered command aging
past 50 ms does not fault when there is no outstanding work. Producer liveness
remains protected by the existing AUBO watchdog.
111 Python offline tests passed; hardware validation is pending. See
[diagnosis](../dual_arm_rcm/analysis/line_ads_scheduling_20261020/REPORT.md).

2026-10-20: Version 2 now sets upper IK `decoupled_line_motion_weight=5.0`
(initial adjustment 1.5, default 1.0). Device-X/world-Y mapping uses gain 2.0
and +/-60 mm range; transverse gain 0.1 and 25 mm disk radius remain.
Physical step bounds and governor speed limits remain. AUBO driver settings
and ADS conversion are unchanged. The viewer displays acknowledged ADS raw
values and derived PLC targets, not actual line feedback. New-configuration
hardware validation is pending; 90 offline tests passed.

2026-10-20 earlier ADS timeout fix (synchronous stage): line output reuses a symbol handle,
matching the old src AdsVariable lifecycle. Startup timeout is 1000 ms and
runtime write timeout is 20 ms (previously 5 ms). The driver and fault handling
were unchanged; ADS latency was then part of the upper control cycle.
The reported upper_rcm_protection followed an ADS handle lookup timeout.

2026-10-20: The upper hardware loop adds optional [line-only ADS output](../dual_arm_rcm/LINE_ADS.md).
The AUBO driver, six-axis command protocol and tuning are unchanged. ADS errors
use the existing upper-layer fault/close path; PLC power/mode requests are not
written. The user confirmed PLC 192.168.0.7 and mm units; version2.json now
enables ADS with 1000 PLC units per model metre, assuming matching positive
directions. No hardware validation was performed.

2026-10-18: The current driver and launch sources are preserved in [version 2](../dual_arm_rcm/versions/version2/README.md), with a SHA-256 manifest. The 0.050 rad driver lead guard remains unchanged. This freeze adds no hardware validation; upper-layer historical test cleanup does not establish that previous failures are fixed.

2026-10-18 current lead thresholds: tracking JSON slowdown/hold doubles to
0.010/0.030 rad. Driver `max_target_lead_rad` default and pose-gated launch override
increase to **0.050 rad**, per the user's final instruction (not 0.030). The upper
hold has a 0.020 rad margin to the driver fault threshold. Pre-enable and every-send
lead checks, stop behavior, timeouts and 100 Hz pacing remain active. This permits
more joint lag and can increase motion RCM error. Other JSON profiles keep their
thresholds; standalone launches without an override inherit the new driver default.
Governor validation now requires 0 < slowdown < hold < 0.05; governor defaults stay
0.005/0.015. The optional upper abort parameter retains its separate (0,0.025] range
and is null in the current profile. The 30 ms recovery smoothing remains enabled.
Occasional long control cycles are execution delays, not a switchable feature;
this change does not resolve scheduling jitter. Rebuild and restart both layers.
Build/install completed: 23 focused Python tests and 12 colcon-reported tests
passed, including driver boundary/over-limit stop checks. Restart both controller
and driver processes; no hardware run was performed.

2026-10-18 steady-motion smoothness update: the tracking profile sets
`hardware_virtual_reference_lag_recovery_tau_s=0.03` (seconds; code default 0).
Only increases in the lead-based speed factor are smoothed; protective reductions
and holding remain immediate. Existing lead thresholds, speed/acceleration limits,
gain, input filtering and geometry remain unchanged. Driver interfaces, defaults,
timing and protections were checked and remain unchanged. Trace records the new
time constant. Recovery is slightly slower; this does not fix observed occasional
long control cycles or establish hardware smoothness. Rebuild/install and restart.
Build/install completed; restart existing processes. 27 focused offline tests and
12 colcon-reported tests passed. No post-change hardware validation was performed.

2026-10-18 current tracking profile disables artificial shaft-segment bounds via
`decoupled_limit_rcm_segment=false`. The pivot may lie on the extended shaft line;
the former mu=0.05–0.95 interval and its 2.35405 mm lower margin no longer constrain
this profile. Initial tip distance stays 80 mm. The code default remains true
for other profiles. Physical model joint/insertion travel, per-step limits, RCM
axis constraints, 25 mm target radius and speed/lead/timeout protections remain.
Driver interfaces, defaults and timing were checked and are unchanged. Rebuild
and restart to load the controller change; no hardware validation was performed.
Build/install completed for this change; restart existing processes to load it.

2026-10-18 right-arm RCM reference geometry: `right_rcm_reference.json` now uses
shaft interpolation mu 0.10885125 (previously 0.5), placing the initial RCM point
80 mm from the straight model tip/axis reference (previously 64.35405 mm).
The RCM point moves 15.64595 mm away from the tip along the shaft and remains
inside the 40 mm marker segment. Reference joints and insertion remain unchanged.
The shared right-arm hardware reference affects profiles using this file; driver
interfaces, timing, defaults and protections are unchanged. Restart and repeat
placement/alignment without rebuilding; the physical pivot must match the new
reference. This is model geometry, not hardware calibration or a constant distance
during insertion/bending. Earlier entries below preserve historical results.
The solver retains mu limits 0.05–0.95, leaving only 2.35405 mm of shaft-relative
travel toward the lower bound at initialization; axial workspace is asymmetric.

2026-10-18 current follow-priority profile: user prioritizes tracking and smoothness
over model error. `rcm_precision_tracking.json` now uses 30 mm/s translation/insertion,
0.6 rad/s joints, 150 mm/s² acceleration and tracking gain 8 (previously 24, 0.48,
120 and 6). Scale 0.10, 50 ms filter, 25 mm radius, RCM solver constraints and
virtual correction 0.05 remain. Driver interfaces, defaults, timing, lead and
timeout protections were checked and remain unchanged. The old 0.05 mm virtual
model peak criterion is diagnostic for this profile, while still enforced on the
historical 24 mm/s baseline. Rate, lead and final convergence checks remain.
No hardware smoothness validation; restart the external JSON without rebuilding.
Earlier entries below preserve historical settings/results.

2026-10-18 current scale/speed update: `rcm_precision_tracking.json` now maps
10 mm master travel to 1 mm target travel (scale 0.15 -> 0.10). Translation and
insertion limits increase from 20 to 24 mm/s, joint speed from 0.4 to 0.48 rad/s,
and acceleration from 100 to 120 mm/s². The 25 mm radius, 50 ms filter, gain 6,
virtual RCM gain 0.05 and lead protection remain. Driver interfaces, defaults,
pacing and protections were checked and remain unchanged. Candidates at 25 and
30 mm/s exceeded the original 0.05 mm virtual RCM criterion in the synthetic
moving-target model; 24 mm/s passed. No hardware validation. Restart the external
JSON without rebuilding; earlier entries below retain historical settings/results.

2026-10-18 current mapping update: `rcm_precision_tracking.json` position scale
is now **0.15**, down from 0.20 (earlier 0.35): 10 mm master travel maps to 1.5 mm
target travel. The 25 mm radius (50 mm diameter), 50 ms filter, 20 mm/s speed
limit and all other controller/driver settings remain unchanged. Driver interfaces,
defaults and pacing were checked; no driver change is needed. Restart the external
JSON profile without rebuilding. No hardware validation was performed. Entries
below preserve earlier settings/results. The moving-target regression retains a
fixed 20 mm/s mapped trajectory independent of the master scale.

2026-10-18 current fast-motion tracking: `rcm_precision_tracking.json` now uses
20 mm/s translation/insertion, 0.4 rad/s joint speed and 100 mm/s² translation
acceleration (previously 11, 0.22, 55). Position scale 0.20, 50 ms input filter,
25 mm radius, axis reference, target gain 6 and 0.005/0.015 rad lead thresholds
remain. Virtual RCM correction gain increases from 0.02 to 0.05 to bound virtual
geometry drift; measured position correction remains zero. Driver interfaces,
pacing and all protections are unchanged. The artificial moving-target test
reduces tracking RMS by about 12–14%, with higher measured-joint-model RCM error;
this is not hardware validation. Fourteen offline tests pass. Restart the same
external JSON profile, without rebuilding. Other profiles/defaults are unchanged.

2026-10-18 latest mapping: `rcm_precision_tracking.json` now has position scale
0.20 (10 mm master travel maps to 2 mm target travel before workspace limiting).
The user requires the existing 50 ms translation filter. Speed remains 11 mm/s,
target gain 6, radius 25 mm; driver interfaces/pacing/protections are unchanged.
Fast master motion can still exceed reference speed/acceleration limits. The
gain-8 candidate did not pass the existing virtual RCM criterion and is not used.
Restart the same profile to load this JSON; no rebuild or hardware run performed.

2026-10-18 current range/response update: `rcm_precision_tracking.json` now
limits the mapped target to a 25 mm sphere about its initial axis reference
(previously 30 mm; not ±25 mm per axis). Rotation remains 90 degrees. Translation/
insertion limits are 11 mm/s, joint limit 0.22 rad/s, translation acceleration
55 mm/s², and virtual target gain 6/s (previously 10, 0.2, 50 and 4).
Axis reference, target tracking, 50 ms input filter, 0.005/0.015 rad lead
thresholds, driver pacing/interfaces and protection remain unchanged. Nine
offline tests pass, including a comparison with the previous response settings.
Faster motion can increase model RCM error; no hardware validation is claimed.
Restart the same external JSON profile; no rebuild required. Earlier speed
entries below are historical, and other profiles/defaults are unchanged.

2026-10-18 latest speed update: the user-selected
`rcm_precision_tracking.json` now uses 10 mm/s translation/insertion, 0.2 rad/s
arm joint speed and 50 mm/s² translation acceleration (previously 5, 0.1, 25).
The nominal acceleration time remains 0.2 s. Target gain 4.0/s, continuum-axis
reference, 0.005/0.015 rad slowdown/hold thresholds and driver protections/pacing
are unchanged. These are upper limits, not guaranteed actual speeds. Restart
the same command/profile; no rebuild is required for this external JSON.
Nine related offline tests pass; the artificial lag model follows faster with
greater moving RCM error. No hardware verification. Earlier speed entries below
are historical; Version 1 and the separate precision profile are unchanged.

2026-10-18 current speed restoration: `rcm_precision_tracking.json` now restores
Version 1 slowdown/hold lead thresholds of **0.005/0.015 rad**. It retains `target`
tracking (4.0/s), `continuum_axis`, 5 mm/s translation/insertion, 0.1 rad/s joint
speed and 25 mm/s² translation acceleration. The profile name is updated; its
path, driver pacing and protections are unchanged. Greater permitted lag may
increase moving RCM error. Restart with the same profile; no rebuild is needed
for this JSON change. The 0.001/0.003 rad target-profile entries below describe
the earlier trial, not the current configuration. The separate incremental
precision profile remains unchanged.
Two offline tests in `test_rcm_precision.py` pass, checking restored baseline
parameters and bounded fixed-target convergence. No full-suite or hardware rerun.

2026-10-18 subsequent reference update: `rcm_precision_tracking.json` now uses
`continuum_axis`, the straight continuum endpoint on the rigid shaft axis,
independent of bending. The model gives 31.35405 mm from continuum root to tip,
plus 13 mm from cyl_top to root; the computed cyl_top extension is 44.35405 mm.
This mode derives the extension from neutral model geometry and ignores the
shaft-extension launch/JSON argument. Yellow marks the mapped goal of this axis
point, not the bent physical tip. Tracking remains active with the same limits;
there is no bend-induced arm compensation. Driver interfaces/protections and
historical profiles are unchanged. This controller source change requires
rebuild/install and restart, superseding the earlier JSON-only instructions.
Twenty related offline tests pass; hardware validation remains outstanding.
Build/install is complete, installed controller source matches, and colcon
reports 12 tests with zero failures. Log: `/tmp/rcm_continuum_axis_build.log`.

2026-10-18 target-following profile: the current requested entry is
`dual_arm_rcm/config/rcm_precision_tracking.json`. Relative to the precision
profile it selects the existing virtual `target` tracking mode with gain 4.0/s
(plus a new name). Remaining target distance is retained through rate limiting.
With the clutch engaged and control unpaused, tracking continues after the
master stops; release/pause stops pursuit, and re-engagement remaps the target.
The 5 mm/s and 0.1 rad/s limits, 0.001/0.003 rad lead thresholds, driver interface,
pacing and protections are unchanged. No measured-tip feedback is introduced;
actual coincidence is not guaranteed for unreachable goals or tracking/calibration
errors. Existing installed implementation supports this external JSON; restart
with the explicit profile, without recompiling. Fourteen related offline tests
pass, including target convergence and release/re-engagement/fault handling.
No hardware verification. Startup and rollback commands are in the upper README.

2026-10-18 optional RCM precision profile:
`dual_arm_rcm/config/rcm_precision.json` changes only the upper virtual-reference
slowdown/hold lead thresholds from 0.005/0.015 to 0.001/0.003 rad (plus its name).
This retimes motion earlier under lag; it does not add measured RCM correction
or change driver parameters, ServoJ pacing, interfaces or the 0.025 rad driver
protection. Version 1 and driver defaults remain unchanged. Actual motion may
be slower and discarded incremental travel is not recovered. Restart with the
explicit profile as documented in the upper README; no rebuild for this JSON.
Eight offline tests pass. An artificial unequal-axis-lag model shows lower RCM
error with reduced displacement; there is no hardware validation of this profile.

2026-10-18 pacing fix: both RCM and pose-return workers now rebase their
schedule on the actual ServoJ call start. A delayed call cannot shorten the
next interval by catching up to the old clock grid. At 100 Hz the next send
is at least one 10 ms period later; overrunning RPCs still skip elapsed slots.
Effective frequency may be slightly below the configured rate. Rebuild/install
with `bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh`, stop old processes,
source the environment again and restart. No parameters, interfaces or fault
protections changed. Version 1 archives remain pre-fix evidence. This fixes a
reproduced short-interval path, not a proven hardware queue-full root cause;
hardware verification is still outstanding. The dated baseline below describes
the earlier freeze, not this subsequent driver change.
Build/install completed; colcon reports 12 tests, zero failures, including
delayed-entry pacing checks for both production workers against the inert SDK.
The guard tests also cover late sends and RPC period boundaries/overruns.
Log: `/tmp/rcm_servo_pacing_build.log`. No full research-suite or hardware rerun.

ROS 2 Jazzy package: `aubo_rcm_driver`. The package lives beside `dual_arm_rcm`, not
inside it, so ROS 2/colcon can discover both packages.

The user-selected upper configuration is now named **版本1号 / Version 1**, stored
in `dual_arm_rcm/config/version1.json`; the legacy stationary-filter config matches.
This names the current 5 mm/s incremental-reference baseline, not a driver fix.
See [Version 1 record](../dual_arm_rcm/versions/version1/README.md) for startup,
test cleanup and preserved fault evidence. SDK `servoJoint` code 2 means
`AUBO_QUEUE_FULL`. The observed 3.653303 ms call interval versus 10 ms configured
period is a lead for investigation, not a confirmed root cause. Driver fault
handling and driver tests remain unchanged; no hardware verification is claimed.

Defaults checked against source and launch files on 2026-10-11. These describe
the files on disk, not a measurement of a running robot. Launch overrides may
change defaults, and existing processes must restart to load file changes.
The integrated entry and its configuration are documented in
[`dual_arm_rcm/README.md`](../dual_arm_rcm/README.md).

2026-10-17 startup follow-up: the Python runtime logging adapter now preserves
business call sites, fixing the pose gate's ordinary/throttled log conflict.
Driver code, interfaces and parameters are unchanged after review. Five local
DDS/logging tests pass; no hardware rerun was performed. The viewer's reported
shutdown `-11` remains unverified; see [migration notes](../ROS2_MIGRATION.md).

## Build and offline tests

From the repository root:

```bash
bash dual_arm_rcm/scripts/build_aubo_rcm_driver.sh
source dual_arm_rcm/scripts/setup_surgical_robot_env.sh
PYTHONPATH="$PWD/aubo-dual-arm-sim:$PYTHONPATH" /usr/bin/python3 -m unittest discover -s dual_arm_rcm/tests -v
```

Build products live in `.ros2_build`; the environment script loads that overlay.
The existing `aubo_driver/vendor/aubo_sdk` supplies the SDK headers/library.
The parent workspace and old driver executable are not overwritten.
Builds use ament/colcon with Ubuntu Python 3.12. The SDK path is configured
with `-DAUBO_SDK_ROOT=/path/to/aubo_sdk`; no ROS 1 `aubo_driver` package is required.

The build runs two C++ test executables. `driver_runtime` compiles the production
ROS 2 node against the inert SDK replacement and injects slow RPC, missing feedback,
missing commands, rejected ServoJ, excessive target lead, and failed Servo exit.
It exercises the actual worker loops without opening sockets or devices.
`servo_guard` checks deadline skipping, freshness, return codes and lead bounds.
These doubles do not model the controller's internal trajectory queue or dynamics.

## Behavior

- RTDE TCP port 30010 subscribes to `R1_actual_q` at 100 Hz. Each received
  frame immediately updates measured joints and publishes `/aubo_i5/joint_states`.
  ServoJ uses an independent RPC client on port 30004 at 100 Hz. There is no
  `getJointPositions()` RPC in this driver.
- ServoJ duration defaults to 0.01 s (10 ms), matching the
  nominal 100 Hz send interval. The local SDK
  `motion_control.h` documents `t` as the effective movement-time parameter;
  this value still needs verification with the actual controller/firmware.
- One latest-target slot and ROS queue size 1; missed deadlines are skipped.
- Each RTDE frame gets a uint64 sequence and `steady_clock` receive timestamp.
  ROS source stamps preserve transport age; the upper buffer rejects duplicate
  or reordered source timestamps (ROS 2 Header has no `seq` field).
  RCM solves only after a new measured frame, using the latest OMEGA7 snapshot;
  intervening ticks retain the previous target and still check the watchdog.
- Nonzero, current, strictly increasing ROS source timestamps are required for
  targets; stale/invalid targets fault. All nodes must share a synchronized clock.
- Maximum absolute per-joint target lead: 0.050 rad, checked before enabling and
  before every ServoJ. Upper integration uses a 100 ms feedback timeout and an
  80 ms command timeout. Standalone feedback timeout also defaults to 100 ms and cannot exceed 100 ms.
- Every nonzero ServoJ return (including BUSY/QUEUE_FULL), RPC duration over 60 ms,
  or successful-send gap over 60 ms latches a fault. No catch-up target is sent.
- Fault or disable received during RPC requests Servo exit immediately after the
  call returns. Failed exit is reported as `servo_exit_unconfirmed` and retried.
  RPC timeout is 100 ms by default; this is a software stop request, not a physical
  stop guarantee. A fault requires a driver restart after investigation.
- An independent monitor publishes `/aubo_i5/timing` even during RTDE loss or
  blocked Servo RPC. It includes `rtde_feedback_hz` (observed frames/second),
  `feedback_age_ms`, `feedback_sequence`, `feedback_steady_timestamp_s`,
  `servo_rpc_ms`, `servo_interval_ms` (RPC start-to-start), `command_age_ms`,
  `command_sequence`, `last_servo_command_sequence` (last attempted RPC), and
  `dropped_or_overwritten_command_count` (accepted RCM targets overwritten
  before the Servo worker takes them; excludes drops inside ROS transport).
  Legacy `target_sequence` and `sent_target_sequence` (last successful RPC)
  remain, as do target lead, active state and fault latch.
  These are periodic snapshots, not latency percentiles. Upper debug trace retains
  each cycle's feedback sequence, actual/target joints and `feedback_updated`.

## Independent pose-return mode

The alignment panel supports slow auto return again. RTDE feedback, RCM Servo and
pose return run independently. Only the two motion workers use RPC clients. RCM targets use
`/aubo_i5/joint_target_command`; return goals use `/aubo_i5/pose_return_target`.
The return worker publishes its emitted steps on `/aubo_i5/pose_return_servo_target`.

Only one motion worker can own Servo. A conflicting enable is rejected; the
current worker must confirm exit first. Exit failure retains ownership and
latches a fault. Both target mailboxes are cleared on exit, and packets generated
before exit are discarded. Other-mode traffic cannot refresh the active watchdog.

Return speed is bounded to at most 2 deg/s per joint (default 2 deg/s), and its
emitted reference remains within the configured measured-joint lead limit.
The final goal is latched per session; changing it requires stopping and confirming
again. Arrival requires the ramp to reach its goal and measured joints to remain
within 0.5 deg for 0.5 seconds, followed by confirmed Servo exit. Total return time
is limited to 120 seconds. The panel waits for exit acknowledgement before allowing
RCM; its existing placement gate and operator confirmation remain.

Return is joint-space positioning before RCM and does not maintain an RCM constraint
along the path. Use the existing panel confirmation with the instrument withdrawn.
The hardware entry defaults to `hardware_target_ramp_enabled=true`. Master
translation targets pass through the upstream ramp, whose configured step cap
is 0.0005 m and step-change cap is 0.0001 m per control cycle. The hardware
migration config uses `decoupled_max_reference_step_m=0.0014` m (1.4 mm).
This is the Cartesian correction cap, not a guaranteed physical displacement
or an independent velocity limit. Coordinated joint bounds also constrain the result.
`hardware_target_lead_scale` remains 1.0; there is no new joint speed limiter.
RTDE defaults to 100 Hz; ServoJ and the upper hardware loop default to 100 Hz.
The RCM abort threshold remains 10 mm.
Feedback age now allows 100 ms; Servo RPC/send-gap guards remain 60 ms.
Restart the launch to apply these startup settings.
Passing `hardware_target_ramp_enabled:=true` explicitly selects the default.
Passing `false` removes the upstream translation step cap only; the step-change
cap still applies, as do the bounded RCM solve and measured-joint lead check.

The hardware config now uses continuous tracking: `translation_stop_enabled=false`
and `hardware_stationary_hold_enabled=false`. Active-clutch requests keep updating
even during slow movement, and new feedback drives RCM solves without automatic
rest latching. Reversal uses the ordinary step-change bound instead of forcing
one zero-step cycle. Clutch release, pause and fault handling remain available.
This removes software interruptions, not the finite response time of the ramp
or robot. At nominal 100 Hz the target step cap permits at most 50 mm/s of virtual
reference target progression; faster requests can still create target backlog.
Disabling automatic hold also allows input noise and feedback corrections through.

Stationary hold remains optional and disabled by default.
The default right-arm hardware entry places its virtual reference point 20 mm
beyond the rigid shaft top (2026-10-17 adjustment from 100 mm). Its launch argument
overrides the JSON; hardware and both temporary test JSONs are synchronized to
0.02 m. Standalone shadow/controller defaults remain 0.10 m. This changes upper
kinematics, not driver interfaces or ServoJ parameters. No hardware validation
of the new reference geometry has been performed.
Later on 2026-10-17 the optional `stationary_filter_config.json` enables
`hardware_solver_state_mode="virtual_reference"` (code/default entry: `measured`).
The upper loop integrates mapped target displacement in its own reference model;
RCM gain 0.02 acts on that model and position gain remains zero. The stored 40 ms
velocity lead is bypassed in this mode, avoiding accumulation of servo lead.
Measured joints remain available for health checks and real-side model diagnostics,
and align the reference at startup/re-engagement. Fresh-frame gating is replaced
by one reference update per control period; feedback freshness protection remains.
`hardware_virtual_reference_max_lead_rad` defaults to 0.02, allowed (0, 0.025]
or `null`. The optional test config now sets `null` at the user's request to
disable the upper reference-to-measurement magnitude abort. Finite-value checks
and lead diagnostics remain. Rebuild/install and restart to apply this change.
The driver's 0.025 rad default guard, ServoJ interface and parameters are unchanged.
The driver can still stop on excessive tracking lead.
The later virtual-reference governor limits mapped translation to 0.005 m/s
and 0.025 m/s², arm reference speed to 0.1 rad/s per axis, and virtual insertion
to 0.005 m/s. These remain the code defaults for
`hardware_virtual_reference_{speed_m_s,acceleration_m_s2,joint_speed_rad_s,insertion_speed_m_s}`.
The optional config later raises translation/insertion speed to 0.006 m/s and
arm reference speed to 0.12 rad/s (20% increase requested by the user), keeping
acceleration at 0.025 m/s². Only the external JSON changed; restart with the same
config after the governor has been installed. No rebuild or driver change is
needed for this speed adjustment. No hardware validation was performed.
Subsequently, at the user's explicit rollback request, `stationary_filter_config.json`
restores 0.005 m/s translation/insertion and 0.1 rad/s arm speed, explicitly selecting
`hardware_virtual_reference_tracking_mode="incremental"`. Acceleration remains
0.025 m/s², slowdown/hold thresholds 0.005/0.015 rad, translation range 0.03 m,
position gain zero and virtual RCM gain 0.02. Target-tracking code remains optional
and inactive in this rollback configuration. Restart using this config; no rebuild
or driver changes are needed. The existing 50 ms master-input timeout still applies.
`hardware_virtual_reference_slowdown_lead_rad=0.005` starts smooth slowing;
`hardware_virtual_reference_hold_lead_rad=0.015` holds the rigid reference until
the measured joints catch up. Current validation requires 0 < slowdown < hold <
0.05. The entire seven-axis RCM increment is scaled together, including recovery,
and prospective lead is bounded without re-enabling the upper abort. There is no
position correction or displacement backlog. Translation acceleration applies
to the mapped input, not individual joints or the physical tip. Clutch/re-alignment,
hold and lead protection take priority over smooth deceleration; wrist mapping
retains its own limits. Ordinary release of translation input may have a short
deceleration tail. Missed cycles do not accumulate catch-up steps. Only virtual
mode uses this governor. Rebuild/install and restart; driver settings stay unchanged.
Governor validation: 17 focused offline tests passed; full suite 83/87 passed,
with only the same four existing target-lead failures. Build/install completed;
colcon's 12 tests passed and installed runtime matches source. No hardware run.
There is no measured RCM correction in this mode and no position catch-up, including
lost increments from solver limits. This does not establish actual tip/RCM accuracy.
Rebuild/install the upper package and restart with the optional config to apply.
Set the mode back to `measured` and restart to restore the earlier velocity-lead
behavior below. Trace `solver_state_mode` distinguishes the two paths. Validation
is offline only; no hardware motion was started for this change.
Upper runtime tests: 11 passed; full upper suite: 77/81 passed, with the same four
target-lead failures reproduced using the pre-change solver behavior in memory.
Build/install completed; colcon reported 12 tests with no failures. Installed
control scripts match source. These results are not hardware validation.

The optional `stationary_filter_config.json` also overrides the reference
mode with `decoupled_reference_mode="continuum_tip"` as described below.
A separate `virtual_target_tracking_config.json` now enables
`hardware_virtual_reference_tracking_mode="target"` (default: `incremental`).
The trial's `max_target_translation_m` is now 0.025 (previously 0.03), a 25 mm
radius about the initial mapping origin, not a per-axis bound. Rotation remains
90 degrees; speeds and driver settings are unchanged. The rollback config keeps
0.03 m. This external JSON adjustment only requires restarting the trial.
It forms a proportional step from mapped target minus **virtual** tip position,
using `hardware_virtual_reference_tracking_gain_s_inv=4.0` (finite positive,
also the code default) and then the same governor/RCM constraints. Remaining
distance persists as virtual position error after the master stops, while the
clutch stays engaged. Release/pause stops pursuit; re-engagement remaps from
the current pose. Position gain for the original measured-state path remains
zero; this adds no measured-tip position correction or integral error state.
Only `virtual_reference` solver mode supports target tracking. The trial retains
6 mm/s translation/insertion, 0.12 rad/s arm reference speed, 25 mm/s² mapped
acceleration and the prior lead thresholds. Driver settings are unchanged.
Build/install the updated upper package once; switch launch `control_config`
back to the unchanged `stationary_filter_config.json` to restore incremental
behavior without rebuilding. Target convergence is conditional on reachability,
joint bounds and lower-loop tracking. Virtual bend-induced tip displacement is
seen by this feedback, but flexible axes still have no measured feedback.
Trace includes tracking mode, gain and virtual tracking error separately from
the measured-side model error. Validation is offline only.
Target-tracking validation: 21 focused tests passed, full suite 87/91 passed
with the same four existing target-lead failures. Build/install completed;
colcon's 12 tests passed, installed scripts match source. No hardware run.

Both optional configs override the reference
mode with `decoupled_reference_mode="continuum_tip"`: mapping, error reporting
and the translation Jacobian use model site `right_ee_ee_site`. In this mode the
20 mm shaft extension is ignored. RCM remains a shaft-axis constraint; wrist
mapping stays independent, without added compensation for bending motion.
Only AUBO joints have measured feedback; continuum/insertion axes are model state.
Position gain remains zero, so this does not guarantee tip/target coincidence.
The code default `shaft_extension` preserves other entry points. Trace includes
`reference_mode`. Seventeen focused offline tests passed, including bent-tip
finite-difference Jacobians and RCM preservation. No hardware run was performed.
Later on 2026-10-17, the same optional `stationary_filter_config.json` sets
`decoupled_rcm_correction_gain=0.02` and `decoupled_position_tracking_gain=0.0`
to restore weak upper RCM recovery while leaving position-error tracking disabled. Code defaults remain
0.2 and 1.0 respectively (each valid in finite range [0, 1]). Local RCM motion
constraints, measured feedback and existing abort checks remain; this is not fully
open-loop control. The retained 40 ms velocity feedforward does not guarantee the
actual master/slave displacement ratio or removal of residual position error.
Trace records `rcm_correction_gain` and `position_tracking_gain`.
Driver interfaces and parameters were checked and need no changes. No hardware
validation of this weak-recovery configuration has been performed. This later
gain adjustment was checked as JSON; previous offline tests were not rerun.
The 2026-10-17 optional `stationary_filter_config.json` now enables a 50 ms mapped
translation filter with hold disabled, following the user's request for continuous
tremor filtering. Its original 30 ms plus hold version passed twenty focused offline
tests; this later configuration adjustment was checked as JSON, without a hardware
rerun or a repeat of that suite. Driver interfaces and parameters were reviewed.
If hold is explicitly enabled, on entry the raw-master
anchor is reset; cumulative displacement over 0.25 mm releases hold, including slow
motion. Driver interfaces, ServoJ parameters and watchdogs were reviewed and are
unchanged. Physical stability remains unverified.
For hold entry with active clutch,
raw-master displacement from a fixed detection anchor must remain at
or below 0.25 mm, requested-position tracking error at or below 0.3 mm, and RCM
error at or below 0.3 mm for 0.18 s, with entry confirmed on fresh feedback.
It then holds the previous six-axis and virtual insertion targets while wrist
targets continue updating. Position drift is computed at the rigid-shaft virtual
reference point, not a measured flexible tip. Drift above 1 mm or RCM error
above 0.5 mm during hold requests a fault stop. Displacements below the cumulative
release threshold may be suppressed; the continuous default leaves hold disabled.
See the main README for details.

Fault logs now include the control stage, elapsed work, last applied feedback
age/sequence and the subscriber's latest callback/source-age diagnostics. Driver
`/aubo_i5/timing` snapshots are retained in the control trace once per update;
virtual model joints and the configured Cartesian cap are also recorded.
A stale-data fault requests driver stop before waiting for OMEGA SDK cleanup.
These diagnostics do not prove oscillation resolved or physical stop confirmed.

The upper trace additionally records the outgoing command's ROS source stamp,
publish start/end times, physical feedback joints, and pre-solve model state.
The existing `/aubo_i5/servo_target` stamp is generated after successful RPC;
it is not the original target stamp. Match histories rather than treating the
latest asynchronous Servo snapshot as the command from the same control row.
RTDE age starts at the host receive callback, not the controller's sampling clock.
No driver parameters or send scheduling were changed by this diagnostic update.

## On-site sequence (not executed by offline tests)

Stop any old driver or other writer of the `/aubo_i5/*` command topics first.

Feedback only, no Servo enable:

```bash
ros2 launch aubo_rcm_driver minimal_driver.launch.py motion_enabled:=false
ros2 topic hz /aubo_i5/joint_states
ros2 topic echo /aubo_i5/timing
```

Stop that launch before the next step. With the robot unobstructed and a local
operator ready to stop it, test Servo hold separately from the upper controller:

```bash
ros2 launch aubo_rcm_driver minimal_driver.launch.py motion_enabled:=true
# Another terminal with the same environment:
ros2 run aubo_rcm_driver hold_current_test.py
```

The test checks for competing command publishers, latches one measured pose,
keeps publishing that fixed pose at 50 Hz, checks feedback freshness and Servo
acknowledgement, and requests disable on exit. It enables real Servo operation;
it is not part of the offline suite.

Stop both processes, then use the integrated right-arm entry:

```bash
ros2 launch dual_arm_rcm right_unlimited_hardware.launch.py
```

The existing pose gate and operator confirmation remain. This project's hardware
entry controls the right AUBO only, even though its simulation contains two arms.
Check real feedback gaps, `q_target - q_actual`, last Servo target, RPC duration
and RCM error during a small movement; offline tests do not establish that the
original physical tracking problem is solved.

SDK version `0.24.1-rc.3+318754d` (vendor `VERSION` file). API verified against
the locally linked `aubo_driver/vendor/aubo_sdk/include/aubo_sdk/rtde.h`: `arcs::aubo_sdk::RtdeClient`, `setTopic(false, {"R1_actual_q"},
100.0, 0)`, `subscribe(channel, callback)`, and `InputParser::popVectorDouble()`.
The recipe must be accepted by the connected controller; setup failure exits
without enabling motion. There is no RPC feedback fallback.

`hardware_rcm_runtime.py` retains `RCM_ABORT_ERROR_M = 0.01` (10 mm); its error
message now formats the configured threshold instead of incorrectly saying 1 mm.
This change does not select a new RCM abort threshold.

## 2026-10-11 frequency update

The integrated entry uses 500 Hz OMEGA7 sampling, 100 Hz upper control/target
publication and 100 Hz ServoJ with 0.01 s command duration. RTDE and per-frame
JointState remain 100 Hz. Scene publication and the independent MuJoCo viewer
target 30 Hz; timing summaries remain approximately 1 Hz. These are startup
settings, not new hardware measurements. Existing per-cycle bounds, mapping
scale, feedback/command timeouts and Servo RPC guards are unchanged.

## ROS 2 migration (2026-10-17)

`rclcpp` owns the node, parameter services, publishers and subscriptions. The
default mutually exclusive callback group serializes incoming commands; SDK
RTDE and Servo workers retain their existing monotonic watchdogs and limits.
Capabilities `rcm_speed_limit_enabled=false` and `pose_return_supported=true`
are read-only and ignore launch overrides, so unsupported limits cannot be advertised.
Status topics are reliable/transient-local; joint feedback and targets are
reliable/keep-last(1). DDS endpoint discovery replaces ROS master queries.

Build, DDS tests, known baseline test failures and validation limits are recorded
in [ROS2_MIGRATION.md](../ROS2_MIGRATION.md). No physical robot was started.
2026-10-20 latest upper-layer change: version2 reverses device-X translation
only (`forward_direction=-1`). The requested 20x line output has subsequently
been cancelled: `line_ads.output_multiplier=1`, restoring the original ADS
conversion and initial-position alignment. Viewer values reflect actual commands.
AUBO driver code, protocol and protection are unchanged. Hardware validation
is pending; see [LINE_ADS.md](../dual_arm_rcm/LINE_ADS.md).
