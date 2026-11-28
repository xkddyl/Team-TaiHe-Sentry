# Colored point cloud validation

`/sentry/fusion/colored_points` preserves the original `mid360_link` XYZ
geometry and adds a packed RGB field from the matched camera pixel. The output
timestamp is the LiDAR timestamp.

For the validated field captures:

- Raw point counts were approximately 4.8k to 5.0k per frame.
- Output geometry retained all valid XYZ points.
- Projected visible points ranged from 2 to 96 depending on gimbal view.
- Non-black RGB assignments ranged from 2 to 86 points.
- Every tested frame produced a non-empty colored cloud.

Status: `V014_3V3_COLORED_POINTCLOUD_PASS`.

The cloud is visibly rendered by RViz2 with RGB coloring. Image colors are not
assigned to out-of-image points. The channel order was checked against the
camera encoding path.
