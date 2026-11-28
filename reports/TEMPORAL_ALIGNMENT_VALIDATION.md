# Temporal alignment validation

- Simulation clock source: `/clock`.
- Image and LiDAR messages are matched by header timestamps.
- LiDAR-to-camera TF is queried at the PointCloud2 timestamp.
- Static sensor transforms use `/tf_static` with transient-local QoS.
- Dynamic robot transforms use `/tf`.

During the projection acceptance, image-to-cloud differences were either
`0.0 s` or `0.1 s`; CameraInfo-to-cloud differences were `0.0 s`. These values
are within the configured `0.12 s` matching window. The real RTX LiDAR packet
does not expose trustworthy per-point timing, so no per-point deskew is
implemented or claimed.

Each new Play epoch clears fusion buffers and TF cache through the existing
timestamp bridge behavior. The downstream TF query still rejects a sample when
an exact historical transform is unavailable.
