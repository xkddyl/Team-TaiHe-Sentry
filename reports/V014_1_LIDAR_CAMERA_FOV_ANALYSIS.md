# V014.1 Camera-LiDAR FOV analysis

## Fixed geometry

The camera and LiDAR installation transforms were not changed.

The simulation camera is 1440 x 1080 with `fx=fy=1100.2753 px`, which gives:

- Horizontal FOV: 66.40 degrees.
- Vertical FOV: 52.28 degrees.

The MID-360S RTX surrogate uses 360 degrees horizontal and -7 to 52 degrees
vertical. A one-degree azimuth / half-degree elevation ray sample over the
authored installation transform places about 6.28% of sampled LiDAR solid angle
inside the camera image. The overlap is a narrow forward sector, wrapping
around azimuth 0/360.

## Interpretation

Low visible point counts in some views are primarily explained by:

1. The physical FOV intersection, not an incorrect optical-frame transform.
2. The field surface geometry and direction of that view.
3. The previous RTX proxy's low effective point count.
4. Coincident samples being reduced by the depth Z-buffer only where needed.

The previous run reported zero occlusion removals in the captured field views,
so over-aggressive occlusion filtering was not the cause of the 6-18 point
cases.

## Density experiment

V014.1 tested 500, 750 and 1000 `numRaysPerLine` values. The RTX sensor's
loaded output remained near 4.9k returns, showing that this field did not
control the effective emitter count for this asset revision.

The effective control was `patternFiringRateHz`. A 20 kHz test raised
same-pose mean returns to 19.74k but was more expensive than necessary. The
selected 10 kHz balance produces about 9.90k returns while maintaining
approximately 9.86 Hz simulation-time LiDAR updates and a higher fusion rate.

## Evidence

- `runs/v014_1_fusion/FOV_OVERLAP.json`
- `runs/v014_1_fusion/density_probe/same_pose_500.json`
- `runs/v014_1_fusion/density_probe/pattern_firing_20000.json`
- `runs/v014_1_fusion/density_probe/same_pose_10000.json`
- `runs/v014_1_fusion/SENSOR_PRIM_AUDIT.json`

These are simulation model values. They do not claim measured physical FOV.
