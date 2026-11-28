# V014.1 full acceptance

## Overall verdict

`V014_1_SIM_FUNCTIONAL_PASS_WITH_PERFORMANCE_AND_RECORDING_LIMITS`

The V014.1 simulation achieves real four-swerve ground motion near 0.5 m/s,
improves field LiDAR-camera coverage, maintains dynamic TF, produces genuine
projection and colored point clouds, displays them in RViz2, and survives a
final 600-second run.

The 5 Hz wall-clock fusion target and full-resolution rosbag2 recording do not
pass. Physical hardware calibration remains blocked.

## Control result

Final staged Ground Truth steady speeds:

```text
0.20 m/s command -> 0.1905 m/s
0.30 m/s command -> 0.2814 m/s
0.40 m/s command -> 0.3798 m/s
0.50 m/s command -> 0.4743 m/s
```

At 0.5 m/s the peak was 0.5340 m/s, 95% acceleration time 1.10 s, stop distance
0.344 m, maximum wheel rate 10.56 rad/s, and four-wheel contact 94.7%.

Safe lateral, rotation, composite motion, command timeout, emergency stop and
recovery pass. The global steering gate prevents partial wheel drive during
turn reconfiguration.

## Fusion result

Selected RTX LiDAR firing rate is 10 kHz. Mean frame returns increased from
4.92k to 9.90k; same-pose visible projected points increased from 4.90 to
10.45, a 113.4% increase. Seven field views cover static, Yaw +/-30 degrees,
Pitch +/-5 degrees, combined gimbal and chassis motion.

At 0.5 m/s the high-speed fusion quality test passes with mean visible points
9.6 in the tested view. Frame timestamps differ by 0.10 s, corresponding to
5.28 cm translation uncertainty. The RTX LiDAR lacks trustworthy per-point
time, so deskew is not claimed.

## Performance result

The final 30 s wall-clock sample measured 3.89 Hz LiDAR and 2.50 Hz fused
colored cloud/projection. The 600 s run measured 4.66 Hz camera, 3.53 Hz
LiDAR, and 2.12 Hz fused outputs. Therefore the 5 Hz wall-clock target is
`FAIL`.

## Recording and replay

Full-resolution MCAP recording is `FAIL` and the unsuccessful bags are retained
as `INVALIDATED`. A bounded bag with real 1 Hz, 720x540 image previews and
normal-rate non-image topics is valid and passed actual subscriber replay in an
isolated ROS domain.

## Final stability

Final 600 s:

```text
Observed wall duration: 601.796 s
JointState/odom:       20.864 Hz
IMU:                   20.917 Hz
TF:                    20.916 Hz
Camera:                 4.663 Hz
LiDAR:                  3.533 Hz
Colored/projection:     2.117 Hz
Max JointState gap:     0.414 s
Four-wheel contact:    89.4%
Midpoint emergency stop: PASS
NaN / wrong joint schema: 0 / 0
```

## Evidence

- `runs/v014_1_speed/RESULT.json`
- `runs/v014_1_dynamic/RESULT.json`
- `runs/v014_3v3_static/RESULT.json`
- `runs/v014_1_fusion/final_projection_10k/RESULT.json`
- `runs/v014_1_fusion/high_speed/RESULT.json`
- `runs/v014_1_fusion/PERFORMANCE_10K.json`
- `runs/v014_soak_final/RESULT_FINAL_PASS.json`
- `runs/v014_1_bag_replay/RESULT.json`
