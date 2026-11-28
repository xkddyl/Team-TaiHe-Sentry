# V014.1 rosbag2 and replay acceptance

## Valid bounded bag

`bags/v014_1_final_10s_20261126_223049`

- MCAP size: 8.7 MiB.
- Duration: 9.002 s.
- Messages: 1,815.
- `metadata.yaml`: present.
- Camera preview: 2 frames.
- Projection preview: 1 frame.
- LiDAR: 28 frames.
- IMU: 231 messages.
- JointState: 203 messages.
- Wheel odometry: 203 messages.
- Colored PointCloud2: 6 frames.
- Projection statistics: 6 messages.
- TF: 264 messages; `/tf_static`: 5 messages.

The full-resolution live ROS image topics were not changed. The bag uses
1 Hz, 720 x 540 preview topics to prevent the observed MCAP high-bandwidth I/O
failure:

- `/v014_1_record/camera/image_preview_720x540`
- `/v014_1_record/fusion/lidar_projection/image_preview_720x540`

All non-image data is recorded from its normal topic without artificial
duplication.

## Actual replay

The bag was played at 4x in isolated `ROS_DOMAIN_ID=58`. Player exit code was
0 and a subscriber received all 15 recorded topics, including both image
preview streams, point clouds, IMU, JointState, odometry, projection stats, TF
and `/tf_static`.

Status: `V014_1_BAG_REPLAY_SUBSCRIBER_PASS`.

## Invalidated attempts

Five rejected attempts are retained with `INVALIDATED.md`:

- `bags/v014_1_final_joint_20261126_211325`
- `bags/v014_1_final_motion_20261126_212543`
- `bags/v014_1_final_short_20261126_213022`
- `bags/v014_1_final_valid_20261126_213620`
- `bags/v014_1_final_valid2_20261126_213813`

They document the I/O problem and were not treated as successful bags.

## Evidence

- `bags/v014_1_final_valid3_20261126_214036/INFO.txt` (earlier valid bounded backup)
- `bags/v014_1_final_10s_20261126_223049/INFO.txt`
- `bags/v014_1_final_10s_20261126_223049/metadata.yaml`
- `runs/v014_1_bag_replay/RESULT.json`
- `runs/v014_1_bag_replay/bag_play.log`
