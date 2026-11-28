# LiDAR-camera projection validation

## ROS interface

The isolated `sentry_fusion` node now publishes:

- `/sentry/fusion/lidar_projection/image` (`sensor_msgs/msg/Image`)
- `/sentry/fusion/lidar_projection/stats` (`std_msgs/msg/String`)
- `/sentry/fusion/colored_points` (`sensor_msgs/msg/PointCloud2`)

The overlay is distance colored with the Turbo map and 3 px points. Original
camera images are unchanged.

## Static and dynamic captures

Seven captures cover field static, Yaw +30 degrees, Yaw -30 degrees, Pitch
+5 degrees, Pitch -5 degrees, combined Yaw/Pitch, and chassis motion. All
contain nonblank camera images and actual projected LiDAR pixels.

The most visible field case was Yaw -30 degrees with 96 projected points.
Synchronized image-to-cloud time differences were 0.0 or 0.1 s. CameraInfo
matched to 0.0 s. No schema, TF-tree, or publisher-duplication failure occurred.

Status: `V014_3V3_LIDAR_CAMERA_PROJECTION_PASS`.

## Remaining accuracy limits

The natural field does not provide independently correspondence-labeled point
features, so a per-point field reprojection RMS cannot be truthfully certified.
The measured `0.112 px` value belongs to the independent simulation calibration
points. Occlusion is a LiDAR projection Z-buffer approximation. The RTX LiDAR
has no trustworthy per-point timestamps, so deskew is not claimed.
