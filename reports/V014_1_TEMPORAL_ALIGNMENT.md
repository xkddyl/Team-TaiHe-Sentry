# V014.1 temporal alignment

## Frame-level synchronization

Image, CameraInfo and PointCloud2 continue to use their header simulation
timestamps. The 0.12 s matching limit and per-cloud TF timestamp lookup are
retained.

In the final seven-view projection regression, Image-to-LiDAR differences were
either 0.0 or 0.1 s and CameraInfo-to-LiDAR was 0.0 or 0.1 s. TF lookup failure
count remained zero.

## High-speed effect

At the measured 0.5 m/s target:

- Mean synchronization delta: 0.100 s.
- Maximum accepted delta: 0.10 s.
- Mean translation uncertainty from frame timing: approximately 5.28 cm.
- Maximum translation uncertainty from frame timing: approximately 5.28 cm.

These are frame-time displacement bounds, not pixel RMS values.

The RTX LiDAR does not expose trustworthy per-point timestamps. V014.1
therefore does not claim per-point deskew or sub-frame motion compensation.

## Queue timing fix

Fusion output can reuse the nearest camera image for multiple distinct LiDAR
clouds, but each output frame keeps its own LiDAR timestamp and TF query. No
identical fused frame is counted as a new sensor frame. Simulation-time fusion
reached about 7.0 Hz at high speed; the 5 Hz target was not met in wall-clock
terms because the camera itself produced about 0.67-0.70 wall-clock Hz in the
measurement windows.

## Evidence

- `runs/v014_1_fusion/final_projection_10k/RESULT.json`
- `runs/v014_1_fusion/high_speed/RESULT.json`
- `runs/v014_1_fusion/PERFORMANCE_10K.json`
