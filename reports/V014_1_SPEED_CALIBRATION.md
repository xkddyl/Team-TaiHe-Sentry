# V014.1 four-swerve speed calibration

## Result

`V014_1_FOUR_SWERVE_0P5_MPS_PASS`

The command is a planar vector norm limit. V014.1 keeps
`MAX_PLANAR_SPEED_MPS = 0.5`; `vx` and `vy` do not each have an independent
0.5 m/s allowance, so diagonal commands cannot reach 0.707 m/s.

## Wheel requirement

The CAD-derived rolling radius is 0.0525 m. Pure rolling at 0.5 m/s therefore
requires:

```text
0.5 / 0.0525 = 9.5238 rad/s
```

The previous 3.2 rad/s simulation limit made the target physically impossible.
V014.1 uses:

- Wheel physical-rate cap: 10.5 rad/s.
- Runtime joint feedback cap: 10.5 rad/s.
- Wheel target acceleration cap: 8.0 rad/s².
- Planar acceleration setting: 0.6 m/s².
- Yaw-rate cap: 0.5 rad/s, unchanged.
- Steering-rate cap: 0.7 rad/s, unchanged.

The first V014.1 run reached 0.441 m/s ground speed at a 0.5 m/s command while
the wheel odometry was already about 0.49 m/s. The measured wheel/ground slip
was therefore about 10%. A 1.10 wheel-slip compensation was added to the wheel
target only; the public ROS command limit remains 0.5 m/s.

## Staged measured result

| Command | Ground-truth steady mean | Error | Peak | 95% acceleration | Stop distance |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.20 m/s | 0.1905 m/s | -0.0095 m/s | 0.2151 m/s | 0.450 s | 0.0598 m |
| 0.30 m/s | 0.2814 m/s | -0.0186 m/s | 0.3207 m/s | 0.667 s | 0.1286 m |
| 0.40 m/s | 0.3798 m/s | -0.0202 m/s | 0.4278 m/s | 0.850 s | 0.2238 m |
| 0.50 m/s | 0.4743 m/s | -0.0257 m/s | 0.5340 m/s | 1.100 s | 0.3437 m |

At 0.5 m/s, maximum observed joint rate was 10.56 rad/s, within the 10.65
rad/s numerical acceptance guard. Four-wheel contact was present in 94.7% of
samples, maximum chassis tilt was 0.00618 rad, and motion remained inside the
field.

## Evidence

- `runs/v014_1_speed/RESULT.json`
- `runs/v014_1_speed/FINAL_SUMMARY.json`
- `runs/final/plots/SPEED_CURVES.png`
- `runs/v014_1_drive/AUTHORED_JOINT_LIMITS.json`

The wheel radius is CAD-derived, not guessed. The wheel-slip factor is a
measured simulation correction, not a physical hardware calibration.
