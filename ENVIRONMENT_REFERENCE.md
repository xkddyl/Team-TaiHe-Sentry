# Environment Reference

Validated environment:

- Ubuntu 24.04.5 LTS
- Python 3.12
- ROS 2 Jazzy
- RMW Fast DDS C++ (`rmw_fastrtps_cpp`)
- ROS domain 57
- Isaac Sim 6.0.1-rc.7-compatible installation
- NVIDIA driver 595.99.02
- RTX 4060 Laptop GPU, 8 GiB
- GCC 13.3, CMake 3.28
- NumPy 1.26.4, SciPy 1.11.4, OpenCV 4.13 headless,
  PyYAML 6.0.1, Matplotlib 3.6.3

Isaac Sim, CUDA, drivers and ROS are not stored in Git. Install a compatible
toolchain according to NVIDIA/vendor licensing, then set `ISAAC_SIM_ROOT`.
If Isaac Sim cannot run, CPU-only source, map and report work remains
available, but physical/RTX acceptance cannot be claimed.
