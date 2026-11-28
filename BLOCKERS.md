# V015.3 Blockers

## FAIL

- Full-field occupancy coverage is `0.2217391304347826`, below 0.90.
- Timestamp matching is `4945/5591`, below 0.95.
- Camera unique-new-frame mean is `1.090389048951124` Hz, below 5 Hz.
- Swerve dynamic `timeout_stop=false`; overall speed task remains FAIL.

## BLOCKED

- Independent moving-image pixel correspondence is unavailable.
- Real hardware camera/LiDAR/IMU calibration requires hardware measurements.
- GitHub publication requires an explicitly authorized remote; no tag or push performed.

## NOT_TESTED

- Cross-device migration; only same-host alternate-path validation can be claimed.
- Ramp/tunnel regions beyond the physically accepted route.
