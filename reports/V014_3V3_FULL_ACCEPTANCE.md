# V014-3V3 full acceptance

## Verdict

`SIM_FUNCTIONAL_PASS_WITH_HARDWARE_CALIBRATION_BLOCKED`

The RMUL 2027 3V3 field and complete Sentinel work together in one Isaac Sim
PhysX scene. The simulated physical, control, sensor, timing, projection,
colored-cloud, RViz and rosbag paths have executable evidence. A measured
physical camera/lens calibration and physical LiDAR-camera calibration remain
blocked by missing device evidence and data.

## Gate summary

| Gate | Result |
| --- | --- |
| Field composition and geometry | PASS |
| Single PhysX world and contact | PASS |
| Four-swerve field motion | PASS |
| Timeout stop, emergency stop, recovery | PASS |
| 10-joint state, separate wheel odometry | PASS |
| Camera/LiDAR/IMU streams | PASS |
| Simulation camera intrinsics | PASS |
| Simulation LiDAR-camera TF/extrinsic | PASS |
| Dynamic gimbal and chassis TF | PASS |
| 2D LiDAR projection | PASS |
| Image-colored 3D cloud | PASS |
| Frame-level temporal matching | PASS |
| RViz2 integrated view | PASS |
| Stop/Play and ROS restart | PASS |
| 600 s stability | PASS |
| Bag metadata and subscriber replay | PASS |
| Measured hardware calibration | BLOCKED |
| Ramp and tunnel traversal | NOT_TESTED |

## Field and physics

The official field is referenced without modification. It is Z-up, 1 m/unit,
has eight visual and eight collision meshes, and an outer CAD envelope of
12.6 x 8.6 x 0.52 m. The declared floor area is 12 x 8 m. TestGround/TestField
are inactive only in the integration scene. Static and drive runs used real
PhysX contacts, not world transforms during Play.

## Calibration and fusion

Simulation camera truth is 1440 x 1080 with
`fx=fy=1100.275297150387`, `cx=720`, `cy=540` and zero distortion. The live
CameraInfo matches with zero numeric error.

The simulation LiDAR-to-camera installation matrix has 0.000309 degrees
rotation error and 1.267 um translation error relative to the authored truth.
An independent four-point simulation check produced 0.112 px RMS and 0.154 px
P95. This is not a field natural-geometry accuracy result and not a hardware
measurement.

Seven projection cases covered static field, Yaw +/-30 degrees, Pitch +/-5
degrees, combined Yaw/Pitch and chassis motion. All contained nonblank camera
images, actual changed projection pixels, and non-empty colored clouds.

## Evidence

- `runs/final/RESULT.json`
- `runs/camera_calibration/RESULT.json`
- `runs/lidar_camera_calibration/RESULT.json`
- `runs/lidar_camera_projection/RESULT.json`
- `runs/v014_3v3_drive/RESULT.json`
- `runs/v014_3v3_sensors/RESULT.json`
- `runs/v014_soak/RESULT.json`
- `runs/v014_3v3_bag_replay/RESULT.json`
- `runs/v014_3v3/ISAAC_V014_3V3_FINAL.png`
- `runs/lidar_camera_projection/RVIZ_FINAL.png`
- `runs/lidar_camera_projection/FULLSCREEN_FINAL.png`

## Remaining work before physical claims

Identify the installed camera as UM or UC, identify the lens, capture a
hardware calibration dataset, and perform a physical LiDAR-camera calibration.
For field coverage, execute an explicitly selected ramp and tunnel route.
For V015, design the Nav2 `map -> odom -> base_link` migration without
duplicating the existing verified transforms prematurely.
