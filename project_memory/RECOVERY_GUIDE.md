# Recovery Guide

## From a new computer

1. Install Ubuntu 24.04, ROS 2 Jazzy and a compatible Isaac Sim 6.0.1 toolchain.
2. Install `git`, Git LFS, `gh`, `colcon`, CMake, GCC, Python 3.12, FFmpeg.
3. Authenticate the user's own GitHub account. Do not copy credentials.
4. Clone the private project repository:
   `https://github.com/xkddyl/Team-TaiHe-Sentry.git`.
5. Run `./BOOTSTRAP.sh --download-assets`.
6. Run `./CHECK_ENVIRONMENT.sh` and `./CHECK_PROJECT_STATE.sh`.
7. Read `project_memory/NEXT_ACTION.md`.

`BOOTSTRAP.sh` obtains:

- reviewed robot assets from the existing private asset repository;
- the official RMUL2027 simulator release from `hxyulin/rm-map-tools`;
- OpenCalib compatibility data from this project's Release;
- current maps and acceptance data from this project's Release.

The bootstrap verifies SHA-256 and performs path relocation. It does not copy
the old username or directory structure.

## Same-host recovery test

Use a new empty directory and only the GitHub remote plus downloaded Release
assets. Never read required assets from the original V015.3 directory.

## Limits

Same-host different-path recovery is not cross-device recovery. Isaac Sim
licensing, GPU compatibility, and vendor hardware remain operator-supplied.
