# V016 Dependency and License Baseline

## Team TaiHe runtime

- Ubuntu 24.04.5, Python 3.12.3.
- ROS 2 Jazzy.
- Isaac Sim 6.0.1.
- Python: NumPy 1.26.4, SciPy 1.11.4, PyYAML 6.0.1, OpenCV 4.6.0,
  Matplotlib 3.6.3, psutil 5.9.8, pytest 7.4.4.
- Build: CMake 3.28.3, GCC 13.3.0.

`requirements.lock` and `manifests/V016_DEPENDENCY_LOCK.json` are the source of
truth. ROS package declarations live in each `package.xml`. `opencv-python` is
removed from the Python lock because the project uses the system
`python3-opencv` package.

## Reference licenses

| Reference | License | Use |
| --- | --- | --- |
| BIT `navi_minco_bit` | Apache-2.0 | architecture study |
| PolarBear `pb2025_sentry_nav` | Apache-2.0 | ROS conventions study |
| WMJ `ISAAC-RM` | GPL-3.0 | README/documentation study only |

No third-party implementation code is copied into this repository this round.
Any future code import requires a written compatibility and license review.

## Missing tool

`ffmpeg` is absent from `PATH`. It does not block static/unit/ROS-message work,
but video generation and codec acceptance remain `BLOCKED` until the operator
installs it.
