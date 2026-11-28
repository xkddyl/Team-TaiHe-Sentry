# V014-3V3 field drive acceptance

## Result

`V014_3V3_FIELD_DRIVE_PASS`

The final field run used real ROS 2 Twist inputs and PhysX wheel-ground motion.
The run recorded 5,937 JointState samples, 5,937 wheel-odometry samples, and
7,913 ground-truth reference samples.

Key measured phases:

| Phase | Forward-control displacement | Wheel odom delta | Result |
| --- | ---: | ---: | --- |
| Start exit | 0.163 m | 0.162 m | PASS |
| Field forward | 1.792 m | 1.780 m | PASS |
| Left approach | -1.063 m | 0.351 m tangent | PASS |
| Central boundary approach | obstacle-limited | 0.568 m tangent | PASS |
| Center stop | < 0.001 m | < 0.001 m | PASS |
| Field reverse | -0.786 m | -0.822 m forward component | PASS |

The odometry deltas are expressed in the chassis-relative frame by the
controller, while truth deltas are world-frame vectors.

The command timeout reached `COMMAND_TIMEOUT_STOPPED` with all four wheel
targets zero. Emergency stop reached `EMERGENCY_STOPPED` with zero wheel
targets, followed by a successful recovery motion. The chassis remained upright
throughout, with maximum recorded tilt about 0.42 degrees.

## Speed

The isolated V014-3V3 controller uses a 0.20 m/s translation clamp and 0.50 rad/s
yaw clamp. Increasing the wheel-joint cap from 1.0 to 3.2 rad/s raised measured
straight-line speed from about 0.05 m/s to 0.126 m/s in the direct probe.

## Scope

The route validates driving from the red-side start area, approaching the
central highland/boundary, stopping, returning, rotating, composing translation
with rotation, timeout stopping, emergency stopping, and recovery. The approach
path showed no ramp elevation effect, so ramp traversal remains a noted field
geometry limitation rather than a claimed pass.
