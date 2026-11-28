# V014 engineering control acceptance

## Outcome

`V014_ENGINEERING_CONTROL_AND_ROBOT_MODEL_PASS`

V014 adds a persistent ROS 2 control runtime to the frozen V013 robot while
preserving the original mechanical model and sensor stack.

## Implemented runtime

`tools/v014_motion_runtime.py` runs inside the dedicated Isaac Sim process and:

- Subscribes to `/sentry/cmd_vel`.
- Converts Twist into four-swerve steering and wheel targets.
- Rate-limits steering to 0.4 rad/s.
- Acceleration-limits wheel targets to 1.0 rad/s^2.
- Stops wheels after 0.25 simulation seconds without a command.
- Honors latched `/sentry/emergency_stop`.
- Publishes all 10 joint positions, velocities and efforts.
- Integrates `/sentry/odom` from wheel feedback and measured geometry.
- Publishes `/sentry/control_status`.

`tools/v014_watch.py` starts one fresh runtime for each Play epoch and stops it
when `/clock` disappears. This avoids stale Articulation tensor handles after
Stop/Play.

## Measured control result

The bounded acceptance measured:

- Forward displacement: 0.1031 m
- Reverse displacement: -0.0975 m
- Left displacement: 0.0586 m
- Right displacement: -0.0961 m
- Rotation: 0.3379 rad
- JointState samples: 1583
- Wheel odom samples: 1582
- Status samples: 1581

All forward/reverse/left/right sensing directions in wheel odometry agree with
the separately published ground-truth pose.

Timeout status:

`COMMAND_TIMEOUT_STOPPED`, command age 0.30 s, all wheel targets zero.

Emergency stop status:

`EMERGENCY_STOPPED`, emergency-stop bit true, all wheel targets zero.

## RobotModel

The generated URDF has 11 links and 10 joints. At runtime its joint-state
values were compared against a direct Articulation read:

- maximum difference: 0.00000203 rad
- all joint names matched
- all link frames present

RViz screenshot:

`runs/v014_robot_model/RVIZ_FINAL.png`

The display uses simplified geometry at the actual joint frames, not rebuilt
CAD meshes.

## Stop/Play and restart

After Stop:

- `/clock`, camera, LiDAR, IMU, JointState and odom produce no new samples.
- the runtime node exits.

After Play:

- the clock watcher starts a new runtime.
- JointState and odom restart from reset epoch.
- camera, LiDAR, IMU, colored point cloud and TF recover.

Stopping all ROS 2 integration and invoking `START_V014_ALL.sh --no-rviz
--play` also restored the stack. A duplicate full-start check preserved all
owned PIDs.

## Ten-minute soak

Profile:

`DAILY_LINEAR_FORWARD_REVERSE_WITH_MIDPOINT_ESTOP`

Results:

- wall duration: 600.5 s
- requested duration: 600 s
- JointState/odom: 13,214 / 13,214
- full-sensor rate: about 22.0 Hz
- maximum feedback gap: 0.325 s
- non-finite samples: 0
- wrong joint counts: 0
- world height span: 0.0000146 m
- maximum planar excursion: 0.0903 m
- final wheel targets: zero

The midpoint emergency stop was observed in `EMERGENCY_STOPPED`.
This final run used the current runtime hash
`72566e713825c05e449278439e0027071a2406559d574d506164f8c3202f4a91`.

## Preserved failed investigations

All failed attempts remain under:

`runs/v014_soak/failures/`

They include:

- a soak subscriber that itself limited observation to about 5 Hz,
- a false PASS invalidated after discovering free fall,
- a duplicate-ground collision experiment,
- oversized-ground contact degradation,
- a torture profile that tipped during repeated aggressive direction changes,
- an early final-stop sample before the acceleration ramp completed.

No failed result was rewritten as PASS.

## Remaining limitations

- Display idle/DPMS can throttle the GUI. The awake final soak measured about
  22 Hz; keep the display awake during attended long runs.
- Wheel odom does not yet publish a Nav2-standard `odom -> base_link` TF edge
  because V013 already owns `world -> base_link`.
- RobotModel visuals are simplified link proxies.
- Long soak covers everyday linear motion; lateral and rotate are bounded
  tests rather than 10-minute endurance modes.
