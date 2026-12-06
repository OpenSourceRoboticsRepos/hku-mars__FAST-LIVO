# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

FAST-LIVO (IROS 2022): fast, tightly-coupled LiDAR-Inertial-Visual odometry. Two direct subsystems share one
iterated error-state Kalman filter state:

- **LIO**: raw (downsampled) scan points are registered point-to-plane against an incremental ikd-Tree map
  (FAST-LIO2 style), after IMU forward propagation and backward motion undistortion.
- **VIO**: map points carry image patches; a new image is aligned by minimizing photometric errors of those
  patches (sparse-direct, no feature extraction), with patch-warping, NCC outlier rejection, and an ESIKF update.

ROS 1 catkin package `fast_livo`, single node `fastlivo_mapping`. Paper: arXiv 2203.00893.

## Architecture

- `src/laserMapping.cpp` - node main: params, subscribers (lidar `livox_ros_driver/CustomMsg` or `PointCloud2`,
  IMU, image), `sync_packages()` (LIO/VIO measurement grouping by image timestamps), ESIKF LIO update loop,
  VIO call into `lidar_selector`, publishers (`/aft_mapped_to_init` odometry, `/path`, `/cloud_registered`,
  `/Laser_map`, ...), optional PCD / TUM pose output (`pose_output_en` -> `Log/camera_pose.txt`).
- `src/IMU_Processing.cpp` - IMU init, propagation, undistortion. `src/preprocess.cpp` - per-LiDAR parsing
  (`lidar_type`: 1 Livox Avia, 2 Velodyne, 3 Ouster, 4 Hesai XT32, 5 Mid360).
- `src/lidar_selection.cpp`, `frame.cpp`, `point.cpp`, `map.cpp` (`vio` library) - visual map, patch selection,
  photometric alignment (SVO-derived; uses `vikit` camera models and `Sophus` SE3).
- `include/ikd-Tree/`, `include/FOV_Checker/` (`ikdtree` library), `include/IKFoM_toolkit/`, `common_lib.h`.
- `config/*.yaml` (sensor topics, filter/cov params, extrinsics `Rcl/Pcl`), `config/camera_*.yaml` (vikit
  pinhole intrinsics), `launch/mapping_*.launch` (Avia own data, NTU-VIRAL, MARS-LVIG, Mid360; all start rviz).

Dependencies: ROS 1 (Ubuntu 16.04-20.04), PCL, Eigen, OpenCV, **Sophus at commit a621ff (non-templated)**,
`rpg_vikit` (catkin, in the workspace), `livox_ros_driver` (only for `CustomMsg`).

## Build / run (native)

```bash
cd ~/catkin_ws/src && git clone https://github.com/uzh-rpg/rpg_vikit.git && <livox_ros_driver> && <this repo>
cd .. && catkin_make && source devel/setup.bash
roslaunch fast_livo mapping_avia_ntu.launch     # then: rosbag play <ntu_viral>.bag
```

Requires hardware-synchronized LiDAR/camera/IMU data (camera-IMU time offset is not estimated).

## Docker (replication)

- `Dockerfile` (root): `ros:noetic-ros-base-focal`; Sophus a621ff (patched `so2.cpp` for current libstdc++),
  rpg_vikit 10871da (vikit_py ignored, `-march=native` removed), `docker/livox_ros_driver` (message-only
  stand-in), catkin_make Release. Image `osrr/hku-mars__fast-livo:demo`.
- `docker/run_demo.sh` (default CMD): downloads NTU-VIRAL `eee_03` (2.0 GB, Hugging Face) into `/data` if
  missing, extracts Leica GT from the bag, runs roscore on port 11354 + `docker/mapping_ntu_headless.launch`
  (same configs as `launch/mapping_avia_ntu.launch`, no rviz) + `docker/traj_recorder.py`, plays the bag
  (`PLAY_RATE`, `MAX_SEC`), then `docker/eval_ate.py` (SE(3) Umeyama alignment + estimated prism lever arm)
  and prints `[demo] RESULT: PASS|FAIL`.
- `docker/fetch_ntu_viral.sh <dir> [seq]` - dataset download only.

```bash
docker build --progress=plain -t osrr/hku-mars__fast-livo:demo .
mkdir -p ntu && docker run --rm --name osrr_fastlivo -v $PWD/ntu:/data osrr/hku-mars__fast-livo:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hku-mars__fast-livo:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hku-mars__fast-livo:demo osrr/hku-mars__fast-livo:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
