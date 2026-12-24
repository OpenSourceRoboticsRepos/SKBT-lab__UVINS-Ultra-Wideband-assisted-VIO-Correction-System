# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What this is

UVINS: UWB-aided correction of the stereo-inertial odometry of VINS-Fusion (ROS 1, C++). Code for Xing, Li, Pan
and Feng, "Ultra-Wideband assisted Visual-Inertial Localization Correction System with Position-Unknown UWB
Anchors", IROS 2025.

## Packages

- `estimator/` (package `uvins`): VINS-Fusion estimator plus the UWB part.
  - `src/rosNodeTest.cpp`: node; `UWB_callback` filters the three ranges, aligns them in time and asks for a correction.
  - `src/eliminator/UWB_eliminator.{h,cpp}`: `E_K_FILTER`: 4-sample mean filter, cubic interpolation to the VIO
    time, EKF for the covariance, Ceres sliding window (10 states) of position corrections.
  - `src/estimator/estimator.cpp`: `optimization()` adds the correction `dP` to the two newest window positions.
- `uwb/`: range message (`UWB_msg`, three distances), RViz path node, text logger.
- `camera_models/`, `loop_fusion/`, `global_fusion/`: from VINS-Fusion.
- `config/`: `SKBT_280.yaml` (sensors, topics), `uwb.yaml` (coordinates of the three anchors, UWB tag to IMU).

The anchor coordinates are read from `config/uwb.yaml` and stay fixed: the code published here has no anchor
initialization or refinement.

## Build and run

`catkin_make uwb_generate_messages_cpp && catkin_make` in a workspace (ROS Noetic, OpenCV 4, Ceres, yaml-cpp), then
`roslaunch uvins ros_test.launch` and `rosbag play UVINS_Dataset.bag`.

## Docker

- `docker/Dockerfile` is the one of VINS-Fusion (Kinetic); `docker/Dockerfile.demo` is for this code (Noetic, CPU).
- `docker/fetch_data.sh <data>` downloads the authors' bag (874 MB).
- `docker/run_demo.py` runs the bag with UWB and without it; `docker/evaluate.py` computes the ATE against the
  motion capture of the bag.
