# ORB-SLAM3 ROS 2 Wrapper

A ROS 2 wrapper for ORB-SLAM3 supporting **monocular**, **stereo**, and **RGB-D** modes with the Intel RealSense D435i camera. Includes launch files for both **single-machine** and **distributed (robot + control room PC)** setups, as well as simulation playback using TUM RGB-D datasets.

---

## Table of Contents

1. [Quick Overview](#quick-overview)
2. [Prerequisites](#prerequisites)
3. [Installation & Build](#installation--build)
4. [Launch Guide](#launch-guide)
   - [Option A — Single Machine (camera + SLAM on the same PC)](#option-a--single-machine-camera--slam-on-the-same-pc)
   - [Option B — Distributed Setup (Robot PC + Control Room PC)](#option-b--distributed-setup-robot-pc--control-room-pc)
   - [Option C — Simulation with TUM Dataset](#option-c--simulation-with-tum-dataset)
5. [Running Individual Nodes Manually](#running-individual-nodes-manually)
6. [Output Files](#output-files)
7. [Visualizing Results](#visualizing-results)
8. [Troubleshooting](#troubleshooting)
9. [Technical Reference](#technical-reference)

---

## Quick Overview

| Launch File | What It Does | Who Runs It |
|---|---|---|
| `d435i.launch.py` | Starts the D435i camera driver **and** ORB-SLAM3 together | Single machine |
| `server_controller.launch.py` | Starts **only the camera driver** and streams topics over the network | Robot PC |
| `client_controller.launch.py` | Starts **only ORB-SLAM3**, subscribing to topics from the robot | Control room PC |
| `tum3.launch.py` | Runs ORB-SLAM3 against a pre-recorded TUM RGB-D dataset (no camera needed) | Any machine |

---

## Prerequisites

Before you begin, make sure you have the following installed:

- **Ubuntu 24.04**
- **ROS 2 Jazzy**
- **OpenCV ≥ 4.4**
- **Intel RealSense SDK** (for real-camera use)

### Install ROS 2 Dependencies

```bash
sudo apt install ros-$ROS_DISTRO-vision-opencv
sudo apt install ros-$ROS_DISTRO-message-filters
sudo apt install ros-$ROS_DISTRO-realsense2-camera
```

---

## Installation & Build

### Step 1 — Create the ROS 2 Workspace

```bash
mkdir -p ~/ros2_ws/src
```

### Step 2 — Clone the Repository

```bash
cd ~/ros2_ws/src
git clone <your-repo-url> ORB_SLAM3_ROS2
```

> **Note:** Replace `<your-repo-url>` with the actual Git URL of this repository.

### Step 3 — Source ROS 2

Do this in **every new terminal** before running any ROS 2 commands:

```bash
source /opt/ros/jazzy/setup.bash
```

### Step 4 — Build the Workspace

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select orbslam3
```

> ⏱️ The first build takes several minutes — ORB-SLAM3 and its third-party libraries (DBoW2, g2o) are compiled from source inside the `Thirdparty/` folder. No external ORB-SLAM3 installation is required.

### Step 5 — Source the Install

After every build, source the workspace:

```bash
source ~/ros2_ws/install/local_setup.bash
```



---

## Launch Guide

All launch files support a `mode` argument: `mono`, `stereo`, or `rgbd`. The default is `mono`.

### Option A — Single Machine (camera + SLAM on the same PC)

Use this when the D435i camera and your compute are on the **same machine**.

**Monocular mode:**
```bash
ros2 launch orbslam3 d435i.launch.py mode:=mono
```

**Stereo mode:**
```bash
ros2 launch orbslam3 d435i.launch.py mode:=stereo
```

**RGB-D mode (recommended for best tracking accuracy):**
```bash
ros2 launch orbslam3 d435i.launch.py mode:=rgbd
```

**Disable the Pangolin viewer (headless / SSH use):**
```bash
ros2 launch orbslam3 d435i.launch.py mode:=rgbd enable_viewer:=false
```

---

### Option B — Distributed Setup (Robot PC + Control Room PC)

Use this when the camera is on the robot and SLAM runs on a separate workstation over the network.

> **Prerequisite:** Both PCs must be on the same network and ROS 2 DDS discovery must be configured so they can see each other's topics.  
> Set `ROS_DOMAIN_ID` to the same value on both machines:
> ```bash
> export ROS_DOMAIN_ID=42   # use the same number on both PCs
> ```

#### On the Robot PC — run the server:

```bash
ros2 launch orbslam3 server_controller.launch.py mode:=rgbd
```

This starts the RealSense D435i driver and publishes camera topics over the network.

#### On the Control Room PC — run the client:

```bash
ros2 launch orbslam3 client_controller.launch.py mode:=rgbd
```

This starts ORB-SLAM3 and subscribes to the camera topics coming from the robot.

**Available modes for the distributed setup:**

```bash
# Monocular
ros2 launch orbslam3 server_controller.launch.py mode:=mono   # Robot PC
ros2 launch orbslam3 client_controller.launch.py mode:=mono   # Control Room PC

# Stereo
ros2 launch orbslam3 server_controller.launch.py mode:=stereo
ros2 launch orbslam3 client_controller.launch.py mode:=stereo

# RGB-D
ros2 launch orbslam3 server_controller.launch.py mode:=rgbd
ros2 launch orbslam3 client_controller.launch.py mode:=rgbd

# Disable Pangolin viewer on client
ros2 launch orbslam3 client_controller.launch.py mode:=rgbd enable_viewer:=false
```

---

### Option C — Simulation with TUM Dataset

Use this to run ORB-SLAM3 against a pre-recorded dataset — **no camera required**. Great for testing and development.

The launch file uses the TUM Freiburg3 long-office-household sequence by default.

**Monocular simulation:**
```bash
ros2 launch orbslam3 tum3.launch.py mode:=mono
```

**RGB-D simulation:**
```bash
ros2 launch orbslam3 tum3.launch.py mode:=rgbd
```

**Slow down playback (recommended for stability):**
```bash
ros2 launch orbslam3 tum3.launch.py mode:=rgbd playback_rate:=0.5
```

**Use a custom dataset folder:**
```bash
ros2 launch orbslam3 tum3.launch.py mode:=rgbd dataset:=/path/to/your/tum/sequence
```

**Available arguments for `tum3.launch.py`:**

| Argument | Default | Description |
|---|---|---|
| `mode` | `mono` | SLAM mode: `mono`, `stereo`, or `rgbd` |
| `dataset` | (bundled TUM3 path) | Path to TUM dataset root folder |
| `playback_rate` | `0.5` | Playback speed — `1.0` = real-time, `0.5` = half speed |
| `startup_delay` | `8.0` | Seconds to wait for vocabulary loading before frames start publishing |
| `enable_viewer` | `true` | Show Pangolin viewer (`true`/`false`) |

---

## Running Individual Nodes Manually

If you prefer to run nodes directly without a launch file (advanced use):

```bash
# Monocular
ros2 run orbslam3 mono PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG

# Stereo (BOOL_RECTIFY = true or false)
ros2 run orbslam3 stereo PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG BOOL_RECTIFY

# RGB-D
ros2 run orbslam3 rgbd PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG

# Stereo-Inertial
ros2 run orbslam3 stereo-inertial PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG BOOL_RECTIFY
```

**To enable the Pangolin viewer when running manually:**
```bash
ORB_SLAM3_ENABLE_VIEWER=1 ros2 run orbslam3 rgbd PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG
```

Config files for the D435i are located at:

| Mode | Config Path |
|---|---|
| Monocular | `config/monocular/RealSense_D435i.yaml` |
| Stereo | `config/stereo/RealSense_D435i.yaml` |
| RGB-D | `config/rgb-d/RealSense_D435i.yaml` |

The vocabulary file is at: `vocabulary/ORBvoc.txt` (auto-extracted from `.tar.gz` on first launch if needed).

---

## Output Files

When ORB-SLAM3 finishes (or you Ctrl+C), it automatically saves:

| File | Location | Contents |
|---|---|---|
| `KeyFrameTrajectory.txt` | `~/ros2_ws/KFT/` | Camera trajectory (TUM format) |
| `MapPointCloud.ply` | `~/ros2_ws/MPC/` | 3D map point cloud |

---

## Visualizing Results

**Visualize the trajectory in 3D:**
```bash
evo_traj tum ~/ros2_ws/KFT/KeyFrameTrajectory.txt -p --plot_mode=xyz
```

**View the 3D map point cloud:**
```bash
pcl_viewer ~/ros2_ws/MPC/MapPointCloud.ply
```

---

## Troubleshooting

**`sophus/se3.hpp` not found during build:**
```bash
cd ~/ros2_ws/src/ORB_SLAM3_ROS2/Thirdparty/ORB_SLAM3/Thirdparty/Sophus
mkdir -p build && cd build
cmake .. && sudo make install
```
Then re-run `colcon build`.

**Camera topics not received on client PC:**
- Confirm both machines have the same `ROS_DOMAIN_ID`.
- Run `ros2 topic list` on the client to check if topics are visible.
- Check firewall rules — UDP multicast must be allowed between both machines.

**Pangolin viewer crashes or freezes (Wayland desktop):**
```bash
ros2 launch orbslam3 d435i.launch.py mode:=rgbd enable_viewer:=false
```

**Build fails with OpenCV version error:**
- This project requires **OpenCV ≥ 4.4**. Check your version: `python3 -c "import cv2; print(cv2.__version__)"`

---

---

# Technical Reference

> This section is for engineers who want to understand the internals of the system.

## Demo Video

[![orbslam3_ros2](https://user-images.githubusercontent.com/31432135/220839530-786b8a28-d5af-4aa5-b4ed-6234c2f4ca33.PNG)](https://www.youtube.com/watch?v=zXeXL8q72lM)

## Project Architecture

This repository bundles ORB-SLAM3 and all its third-party dependencies (DBoW2, g2o, Sophus) entirely within `Thirdparty/ORB_SLAM3/`. There is **no external ORB-SLAM3 installation required** — everything is compiled as part of the ROS 2 package by `CMakeLists.txt`.

```
ORB_SLAM3_ROS2/
├── CMakeLists.txt              # Unified build: ORB-SLAM3 + ROS2 nodes
├── src/
│   ├── monocular/              # Monocular ROS2 node
│   ├── stereo/                 # Stereo ROS2 node
│   ├── rgbd/                   # RGB-D ROS2 node
│   └── stereo-inertial/        # Stereo-Inertial ROS2 node
├── launch/
│   ├── d435i.launch.py         # Single machine (camera + SLAM)
│   ├── server_controller.launch.py  # Robot PC: camera only
│   ├── client_controller.launch.py  # Control room PC: SLAM only
│   └── tum3.launch.py          # TUM dataset simulation
├── config/
│   ├── monocular/              # Camera YAML configs
│   ├── stereo/
│   ├── rgb-d/
│   └── ...
├── vocabulary/
│   └── ORBvoc.txt.tar.gz       # ORB vocabulary (auto-extracted)
├── scripts/
│   └── tum_publisher.py        # TUM dataset image publisher node
└── Thirdparty/
    └── ORB_SLAM3/              # Full embedded ORB-SLAM3 source
```

## ROS 2 Topic Remappings (D435i)

The launch files automatically remap RealSense driver topics to what ORB-SLAM3 nodes expect:

| Mode | ORB-SLAM3 Expects | Remapped From (RealSense Driver) |
|---|---|---|
| Mono | `/camera` | `/camera/camera/color/image_raw` |
| Stereo Left | `/camera/left` | `/camera/camera/infra1/image_rect_raw` |
| Stereo Right | `/camera/right` | `/camera/camera/infra2/image_rect_raw` |
| RGB-D Color | `/camera/rgb` | `/camera/camera/color/image_raw` |
| RGB-D Depth | `/camera/depth` | `/camera/camera/aligned_depth_to_color/image_raw` |

## RealSense Camera Profiles

| Mode | Resolution | FPS | Streams |
|---|---|---|---|
| Mono | 640×480 | 30 | Color only |
| Stereo | 640×480 | 30 | Infra1 + Infra2, depth disabled |
| RGB-D | 640×480 | 30 | Color + Depth aligned, sync enabled |

## QoS Notes

- **Live camera** (`d435i.launch.py`, `server_controller.launch.py`): Uses `BEST_EFFORT` QoS to match the RealSense driver.
- **Dataset playback** (`tum3.launch.py`): Uses `RELIABLE` QoS (via `ORB_SLAM3_QOS_RELIABLE=1`) to ensure no frames are silently dropped during playback.

## Environment Variables

| Variable | Effect |
|---|---|
| `ORB_SLAM3_ENABLE_VIEWER=1` | Enable the Pangolin 3D viewer |
| `ORB_SLAM3_QOS_RELIABLE=1` | Use RELIABLE QoS (set automatically by `tum3.launch.py`) |

## Build System Notes

- The build targets C++17 (`-std=c++17`) and compiles with `-O3 -march=native` in Release mode.
- Shared libraries (`libORB_SLAM3.so`, `libDBoW2.so`, `libg2o.so`) are installed into the standard ROS 2 `lib/` directory and added to `LD_LIBRARY_PATH` automatically by the launch files.
- Python site-packages path is set for **ROS 2 Jazzy on Ubuntu 24.04** (`python3.12`). If using a different distro, update line 11 of `CMakeLists.txt`.

## Acknowledgments

This repository is based on [curryc/ros2_orbslam3](https://github.com/curryc/ros2_orbslam3) with additions for stereo-inertial mode, improved build system, D435i integration, distributed launch support, and TUM dataset simulation.
