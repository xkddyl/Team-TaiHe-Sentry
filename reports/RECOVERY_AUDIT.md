# V014-3V3 recovery audit

## Recovered baseline

- Project: `S-ROS-FUSION-01-V014-3V3`
- Scene: `scenes/Sentry_V014_RMUL2027_3V3.usda`
- Isaac Sim: 6.0.1 GUI with Motion BVH enabled
- ROS 2: Jazzy, `ROS_DOMAIN_ID=57`, `rmw_fastrtps_cpp`
- Live runtime state: Isaac, ROS 2 and RViz2 running; physics time advancing.

The previous Codex session had exited completely. The recovery therefore used a
fresh dedicated Isaac Sim process rather than assuming old PIDs were live.

## Problems found and corrected

1. `ROS2CLI_NO_DAEMON=1` is not a valid `ros2` CLI option. Startup checks were
   changed to `ros2 node list --no-daemon --spin-time 5`.
2. A Play epoch could start the runtime after the launcher's short discovery
   window. Startup now waits with explicit DDS discovery time.
3. Stop could unlink `motion_stop.request` before the old in-Kit runtime saw it,
   leaving a second runtime publisher. The request is now retained until the
   runtime node disappears.
4. Runtime process ownership now recognizes both the new isolated install and
   the inherited V013 install when the process cwd is this project.
5. A steering command at the mechanical end stop could throw on a tiny solver
   overshoot. The inverse kinematics now clamps feedback only within a declared
   `0.02 rad` numerical tolerance; larger excursions still fail.
6. GUI status now converts IPC timeouts into a machine-readable `ERROR`
   instead of terminating without a status file.

## Verification

- V013 source scene remains unmodified at
  `1d6d14967f11dca7f5fe15c0df0b12d10a8ebcf3076c858db77a0637491686ef`.
- V014 source scene remains unmodified at
  `31c37de358d2bb8acedaddca08a527b9ce602e226267054f51eabec1af9ee4dd`.
- V014-3V3 scene hash:
  `5d08710fca9611080ea01e7e6b2032e5a98c29c566fecceb02758ca1641f39a4`.
- All core topics have one publisher, except `/tf_static`, which has the five
  expected static frame publishers.

## Final health probe QoS correction

The live `/sentry/camera/image_raw` and
`/sentry/fusion/lidar_projection/image` Publishers advertise reliable QoS.
The diagnostic probe initially requested best effort, which is endpoint
compatible but allowed large, low-frequency image samples to be dropped while
matching statistics and clouds arrived. The probe now requests reliable QoS
for these two derived/raw image topics. Three consecutive health checks passed
with fresh samples from every required topic and one Publisher per core topic.

The pre-QoS-fix error receipt remains at
`runs/final/STATUS_INITIAL_TRANSIENT_ERROR.txt`. A later 10-second-window
receipt is retained as `runs/final/STATUS_10S_WINDOW_TRANSIENT_ERROR.txt`.
These are evidence of false-negative diagnostic states, not fusion failures.
The check now uses a 20-second live window by default; the override is
`V014_STATUS_SAMPLE_SECONDS`.
