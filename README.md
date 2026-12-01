# ORB-SLAM3 ROS 2 Wrapper

A ROS 2 wrapper for ORB-SLAM3 supporting **monocular**, **stereo**, and **RGB-D** modes with the Intel RealSense D435i camera. Includes launch files for both **single-machine** and **distributed (robot + control room PC)** setups, as well as simulation playback using TUM RGB-D datasets.

The [RGB-D mapping and navigation workflow](#rgb-d-mapping-and-navigation) uses RTAB-Map to build a colored 3D map, then uses Gazebo Harmonic and Nav2 to drive a differential-drive robot through the mapped room.

---

## Table of Contents

1. [Quick Overview](#quick-overview)
   - [RGB-D mapping and navigation](#rgb-d-mapping-and-navigation)
     - [Reproduce the office simulation](#reproduce-the-office-simulation)
     - [Furnished house with a live rolling 3D view](#furnished-house-with-a-live-rolling-3d-view)
     - [How the color map was built](#how-the-color-map-was-built)
     - [Map and navigate a real room](#map-and-navigate-a-real-room)
2. [Prerequisites](#prerequisites)
   - [Install Pangolin (required)](#install-pangolin-required)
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

## RGB-D mapping and navigation

### Reproduce the office simulation

On Ubuntu 24.04 with ROS 2 Jazzy and the ROS apt repository configured, install the mapping, simulator, and navigation packages. CloudCompare opens the exported point cloud.

```bash
sudo apt update
sudo apt install git curl python3-opencv python3-numpy python3-yaml cloudcompare \
  ros-jazzy-rtabmap ros-jazzy-ros-gz ros-jazzy-rviz2 \
  ros-jazzy-nav2-bringup ros-jazzy-depthimage-to-laserscan \
  ros-jazzy-teleop-twist-keyboard
```

For a fresh checkout, clone the `rgb_map` branch.

```bash
git clone --branch rgb_map https://github.com/alsfheng/ros2_orbslam3.git
cd ros2_orbslam3
```

From the repository root, run the mapper. On first use it downloads and extracts the TUM Freiburg3 long-office-household sequence under `datasets/tum_rgbd/`. The compressed download is about 1.4 GB. The command opens an RGB preview, then prints the paths to the wide colored PLY and the RTAB-Map database. Press **Esc** to close the preview while mapping continues. Open the PLY in CloudCompare with **Ctrl+O** and select **PLY** as the file type.

```bash
./rgb-map/run-colored-mapping.sh
```

Use `--headless` for a terminal-only mapping run, `--dataset /path/to/extracted/sequence` to reuse another copy of this sequence, or `--skip 0` to process every paired frame. The default processes every third pair. Generated files go under `build/rgb-map/` by default. Set `RGB_MAP_OUTPUT_DIR` consistently across all commands to use a different location.

Build the simulation assets once using the database path printed above. The script builds a textured Gazebo world and an occupancy grid for Nav2 from the same run.

```bash
./rgb-map/prepare-office-sim.sh /path/printed/by/the/mapper/tum-office.db
```

Run the simulator from a desktop terminal.

| Command | What opens |
|---|---|
| `./rgb-map/run-wide-office-sim.sh` | Gazebo with keyboard driving. Keep the terminal focused and use **i** forward, **,** reverse, **j/l** turn, and **k** stop. |
| `./rgb-map/run-wide-office-sim.sh --navigation` | Gazebo and 3D RViz with the textured room, blue robot, orange heading arrow, and cyan route. In RViz, wait for **Navigation** and **Localization** to show **active**, then use **Nav2 Goal** and click-drag on surveyed floor to choose a destination and heading. |
| `./rgb-map/run-wide-office-sim.sh --demo` | The same navigation setup with a preset goal east of the table. |
| `./rgb-map/run-wide-office-sim.sh --profile` | The same navigation setup with one-second resource sampling. Combine with `--demo` for a repeatable test. |
| `./rgb-map/run-wide-office-sim.sh --front-view` | Gazebo and the navigation view, plus a separate RViz window with live camera RGB and a colored 3D reconstruction from the front-facing simulated D435i. Add `--demo` to watch it update during an autonomous drive. |

The front view projects synchronized color and depth into a fresh point cloud each frame. Gazebo renders the textured office, and the reconstruction uses the resulting camera messages and calibration. Surfaces outside the current camera view or hidden behind objects have no live points. The navigation view continues to show the saved room map and Nav2 route.

Use **Views → Top-down diagnostics** in RViz for the overhead view. Turn off **Textured room** in **Displays** to inspect just the 2D grid and overlays. Goals need a route with enough robot clearance through surveyed floor. Dark occupied cells represent walls or furniture, and unsurveyed floor remains unknown.

Press **Ctrl+C** in the launch terminal to stop. Profile mode prints its output directory. `profile/summary.txt` gives peaks and process-group summaries, alongside CSVs for host and per-core CPU use, process RAM and disk I/O, host swap and network I/O, and GPU counters where supported. The tested RTX 4080 handled Gazebo's scene and simulated RGB-D rendering and RViz's 3D view. Nav2 planning, AMCL, and depth-to-scan conversion ran on the CPU. Host counters include other applications, and the process-tree rows isolate the simulation stack.

### Furnished house with a live rolling 3D view

The first run downloads a pinned revision of the furnished AWS Small House assets and prepares them for Gazebo Harmonic. Gazebo shows the house and a wheelchair-sized differential-drive proxy, about 0.70 m wide and 0.75 m long. Run these commands from the repository root. [AWS Small House assets](https://github.com/aws-robotics/aws-robomaker-small-house-world/tree/ff9631ca6d1db9c1ba656498151464b5ab74aafe)

| Command | Test |
|---|---|
| `./rgb-map/run-wide-office-sim.sh --house` | Keyboard driving. Keep the terminal focused and use **i** forward, **,** reverse, **j/l** turn, and **k** stop. |
| `./rgb-map/run-wide-office-sim.sh --house --navigation` | Pick your own Nav2 goals in RViz. |
| `./rgb-map/run-wide-office-sim.sh --house --demo` | Watch a preset short autonomous drive near the dining area. |

For your own goal, wait for **Navigation** and **Localization** to show **active** in RViz. Click **Nav2 Goal**, then click-drag on open floor to set the destination and final heading. Start with a goal about a meter away, with room to turn. Nav2 uses the supplied house occupancy map and a conservative clearance radius around the larger chassis.

During the drive, the **cyan line** shows the planned path and the **orange arrow** shows the robot's heading. The same window shows the rolling 3D reconstruction. Select **Views → House floor plan** for top-down goal placement. If **Front camera RGB** is collapsed, drag its lower edge down to expand it. Add `--profile` to any house command to record resource use. Press **Ctrl+C** in the launch terminal to stop.

RViz shows the camera's live RGB feed and a 3D view that follows the robot from above and behind. The reconstruction projects synchronized RGB and depth using camera calibration, transforms each frame with timestamped wheel odometry, and accumulates up to three seconds of observations in a 2.5 cm voxel grid. Recently observed surfaces can remain visible after a turn. Unseen surfaces stay blank, and moving objects can leave short trails until the old samples expire. The house model supplies Gazebo's sensor scene and collisions, while the rolling view receives only the camera stream, calibration, and odometry.

#### Handheld RGB-D mapping

**Use RTAB-Map with tracking recovery, global bundle adjustment, and TSDF fusion.** RTAB-Map estimates six-degree-of-freedom camera poses from aligned RGB-D frames and uses revisits to reconnect the trajectory. Global bundle adjustment refines the camera poses jointly. TSDF fusion integrates the original measured depth and RGB using those refined poses and writes a colored surface mesh. In the expanded Gazebo survey, this reduced the 90th-percentile held-out depth error from **86.9 cm to 6.4 cm** compared with RTAB-Map and TSDF alone. [Benchmark and meeting demo](benchmark/BENCHMARK.md)

**One-time setup on Ubuntu 24.04 with ROS 2 Jazzy.** From the repository root, install the capture and reconstruction dependencies. Rebuild the ORB-SLAM3 package in your colcon workspace after updating the checkout so the `rgbd_replay` executable is installed.

```bash
sudo apt install ros-jazzy-realsense2-camera ros-jazzy-rtabmap \
  ros-jazzy-cv-bridge ros-jazzy-message-filters python3-opencv python3-venv \
  build-essential pkg-config libopencv-dev libpcl-dev
python3 -m venv "$HOME/.venvs/rgbd-fusion"
"$HOME/.venvs/rgbd-fusion/bin/python" -m pip install open3d pillow scipy
```

From the root of your ROS workspace, build the new replay executable and source the workspace in the terminal you will use for both commands.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select orbslam3
source install/setup.bash
```

Return to the repository root in the same terminal. The RealSense driver may require the device permissions described in the [RealSense ROS driver setup](https://github.com/realsenseai/realsense-ros).

**1. Record.** Connect the D435i by USB 3 and run this from the repository root. The command starts the camera and the recorder together. Wait for `Saved 1 synchronized RGB-D pairs` before moving. Walk slowly, keep views overlapping, and revisit recognizable junctions. Press **Ctrl+C** to stop both processes. The new survey directory contains timestamped RGB, aligned 16-bit depth in millimeters, and camera intrinsics.

```bash
./rgb-map/record-d435i.sh "$HOME/room-survey"
```

**2. Reconstruct and compare.** Use a new output directory. The command replays the survey with RTAB-Map and ORB-SLAM3. It builds three full-color TSDF meshes from RTAB-Map poses before and after global bundle adjustment and from ORB-SLAM3 poses. When the meshes are ready, it starts a loopback-only HTTP server and opens the comparison in your default browser. **Ctrl+C** stops the server. Add `--no-browser` to build the meshes and viewer files without starting the server.

```bash
./rgb-map/reconstruct-d435i.sh "$HOME/room-survey" "$HOME/room-reconstruction"
```

The new output directory holds the full-resolution color meshes, trajectories, and logs. The browser shows simplified meshes. The Sunday simulation reference requires Gazebo ground-truth poses, so a physical recording has three comparison entries. The handheld workflow produces a 3D survey mesh. See the mounted-robot workflow below for the occupancy map and navigation setup.

#### Diffbot offline mapping baseline

```bash
./rgb-map/run-house-mapping.sh
./rgb-map/run-house-mapping.sh --dataset /path/to/rgbd --texture visual-recovery
```

The planar replay compares visual RGB-D, tracking recovery, and depth-assisted registration. It exports colored clouds and 2D occupancy maps. Use the handheld mode for freely moving the camera.

#### COOLHUT wheelchair in the house

```bash
./rgb-map/run-wide-office-sim.sh --wheelchair
./rgb-map/run-wide-office-sim.sh --wheelchair --navigation
./rgb-map/run-wide-office-sim.sh --wheelchair --demo
```

Run one of these commands at a time. They select keyboard driving, interactive Nav2 goals, and a preset goal, respectively. Gazebo uses the [COOLHUT URDF](rgb-map/coolhut.urdf) for the chair geometry. RViz uses the same model and shows the left-armrest camera feed and rolling reconstruction. With navigation enabled it also displays the planned route.

The listing diagram gives an envelope of 37.4 × 23.6 × 34.6 inches (length, width, height). The model approximates that envelope with a seat, backrest, armrests, footplate, driven rear wheels, and passive front swivel casters. Axle spacing, wheel diameters, and inertias are estimates for simulation. [COOLHUT product and photo gallery](https://www.walmart.com/ip/12671674746)

The `d435i_mount` joint is defined relative to the point on the floor under the rear axle midpoint. Its initial estimate is **0.425 m forward, 0.254 m left, and 0.640 m above the floor**, with the camera looking straight ahead. Update its `origin` from your measurements to change the Gazebo sensor pose and both ROS camera transforms together. The Nav2 local footprint includes the forward footplate. Test occupant geometry, measured clearances, and chair dynamics separately before using the model for physical-robot decisions.

### How the color map was built

1. **Use the original RGB and depth frames.** The TUM recording contains full-color `rgb/` images and aligned 16-bit `depth/` images. We matched each color frame to one depth frame within 20 ms and kept the matching pairs ordered by the RGB timestamp. For TUM, 5,000 depth units represent one meter. The source recording is the [TUM Freiburg3 RGB-D sequence](https://webshare.cvg.cit.tum.de/g/rgbd/dataset/).
2. **Estimate camera poses and fuse the frames.** RTAB-Map used the calibrated RGB-D sequence for visual odometry and loop closure. Depth and camera intrinsics provided 3D geometry. Each corresponding RGB pixel supplied color. The exporter placed the colorized depth samples into the same coordinate frame using the optimized keyframe poses, then consolidated nearby samples with a 1 cm voxel grid. The TUM ground truth was available for evaluation. Navigation in Gazebo later used AMCL and wheel odometry.
3. **Retain distant returns.** RTAB-Map's default cloud export caps depth at 4 m. We exported the same database with an 8 m cap to recover more wall and room detail. The wide PLY contains individual RGB values and preserves tabletop detail when viewed in CloudCompare. The 8 m cutoff is an export setting for this recording. Camera range on a real survey depends on the device and conditions.
4. **Use camera textures for the Gazebo visual.** The first Gazebo visual reduced the scan to flat-colored triangles on a 6.5 cm grid. The replacement uses a triangulated surface with an 8192×8192 texture atlas projected from the original RGB keyframes. This preserves details such as tabletop markings and chair colors. The mesh uses depth-image decimation 2 and a 1.2 cm voxel grid. Gazebo and RViz render the textured OBJ, MTL, and texture together.
5. **Build collision and navigation geometry separately.** We leveled the scan with a fitted floor plane and projected supported walls and furniture into a 6 cm grid. The same occupied cells drive Gazebo's collision geometry and Nav2's map. A denser export using every depth pixel recovered floor observations around the far side of the table. Local closing connects short gaps between observed floor samples, and the remaining unsurveyed cells stay unknown. The simulator's scan-to-world conversion uses a floor fit and spawn pose specific to this TUM room. Physical rooms use their own surveyed occupancy maps.

The color PLY and textured OBJ are 3D viewing assets. Nav2 plans on the separate YAML/PGM occupancy map. In simulation, the D435i produces synchronized 640×480 color and depth streams, and a horizontal slice of the depth image supplies the scan used by AMCL and the local costmap. For a physical robot with a 360° lidar, use the lidar scan for localization and planar obstacle detection and keep the D435i for color mapping and additional depth coverage. [Nav2 mapping and localization guide](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/sensors/mapping_localization/)

### Map and navigate with a mounted robot

The following workflow assumes a differential-drive base with encoder odometry, a mounted D435i, and a 2D lidar. The camera and lidar drivers, base controller, and robot description run on the robot. RViz and offline 3D export can run on a separate workstation. The physical setup still requires integration and testing with your particular base and sensors.

**1. Bring up the base and sensors.** The base driver should publish `/odom` and the `odom → base_link` transform, consume velocity commands on its configured command topic, and stop when commands time out. Publish the measured `base_link` transforms to the lidar and camera in the robot description. Start the lidar driver on `/scan` and use the camera driver with synchronized color and aligned depth. [RealSense ROS 2 driver](https://github.com/realsenseai/realsense-ros) · [Nav2 transform requirements](https://docs.nav2.org/jazzy/getting_started/navigation_concepts/state_estimation/)

```bash
sudo apt install ros-jazzy-realsense2-camera ros-jazzy-rtabmap-ros \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup

source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=camera camera_name:=camera \
  enable_color:=true enable_depth:=true align_depth.enable:=true enable_sync:=true \
  rgb_camera.color_profile:=640x480x30 depth_module.depth_profile:=640x480x30
```

Verify `/odom`, `/scan`, the sensor transforms, and the camera topics with `ros2 topic list` and `ros2 run tf2_ros tf2_echo base_link camera_link`. Adjust the launch remaps if your driver namespace differs.

**2. Survey the space in mapping mode.** Start RTAB-Map in a second Jazzy terminal. This example uses the base's wheel odometry, keeps RGB-D keyframes for the 3D map, and uses the planar lidar for the navigation grid. Choose a new database directory for each independent survey. [RTAB-Map ROS 2 launch arguments](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_launch/launch/rtabmap.launch.py)

```bash
source /opt/ros/jazzy/setup.bash
room="$HOME/room-maps/first-survey"
mkdir -p "$room"
ros2 launch rtabmap_launch rtabmap.launch.py \
  namespace:=rtabmap frame_id:=base_link visual_odometry:=false odom_topic:=/odom \
  rgb_topic:=/camera/camera/color/image_raw \
  depth_topic:=/camera/camera/aligned_depth_to_color/image_raw \
  camera_info_topic:=/camera/camera/color/camera_info \
  subscribe_scan:=true scan_topic:=/scan approx_sync:=true qos:=2 \
  database_path:="$room/office.db" rtabmap_viz:=false \
  args:="--RGBD/CreateOccupancyGrid true --Grid/Sensor 0 --Grid/3D false --Grid/CellSize 0.05"
```

Drive slowly around the perimeter and around furniture. Keep overlap between views, explicitly capture corners and the floor along the routes you want to drive, and return to a recognizable starting area to give loop closure a chance to correct drift. Preview `/rtabmap/map` in RViz during the survey. A camera-only survey can use RTAB-Map's visual odometry with `frame_id:=camera_link` to make a color map. The mounted-base example above provides a planar lidar map for navigation.

**3. Save the navigation map and export the color assets.** Save the occupancy grid while RTAB-Map is still running. Keep the resulting `office.yaml` and image together. Stop the mapper with **Ctrl+C** to flush the database, then run the offline exports. `--max_range 4` is a starting cutoff in meters for the D435i. Adjust it to the reliable depth measured in your room. [RTAB-Map occupancy topic](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_util/src/MapsManager.cpp) · [Nav2 map saver](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_map_server/src/map_saver/main_cli.cpp)

```bash
source /opt/ros/jazzy/setup.bash
room="$HOME/room-maps/first-survey"
ros2 run nav2_map_server map_saver_cli -t /rtabmap/map -f "$room/office" \
  --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0

# Run these two exports after stopping RTAB-Map.
rtabmap-export --cloud --max_range 4 --decimation 2 --voxel 0.01 \
  --output_dir "$room" --output office-color "$room/office.db"
rtabmap-export --mesh --texture --texture_size 8192 --max_range 4 --decimation 2 --voxel 0.012 \
  --output_dir "$room" --output office-textured "$room/office.db"
```

**4. Switch to localization and navigation.** With the base and lidar still publishing, configure Nav2 for the real robot's frames, footprint, wheel odometry, scan topic, velocity command interface and speed limits. Match the base driver's command message type (`Twist` or `TwistStamped`). Use the physical robot's Nav2 parameter file with the saved map and real time. Set the initial pose in RViz with **2D Pose Estimate**, confirm the scan aligns with the walls, then send a short **Nav2 Goal** on surveyed floor. **Nav2** owns `map → odom` through AMCL in this phase, so stop RTAB-Map's mapping session before starting localization. [Nav2 Jazzy robot setup](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/)

```bash
source /opt/ros/jazzy/setup.bash
room="$HOME/room-maps/first-survey"
ros2 launch nav2_bringup bringup_launch.py \
  map:="$room/office.yaml" params_file:=/path/to/your/robot_nav2.yaml \
  use_sim_time:=false autostart:=true
```

For mini-PC testing, measure the camera, lidar, base and Nav2 processes during a representative hardware drive. Gazebo's physics and simulated camera rendering and RViz's textured view are separate loads from the physical robot's navigation stack.

---

## Prerequisites

Before you begin, make sure you have the following installed:

- **Ubuntu 24.04**
- **ROS 2 Jazzy**
- **OpenCV ≥ 4.4**
- **Pangolin ≥ 0.9** — required by `package.xml`; available as `ros-jazzy-pangolin` on Jazzy (see below)
- **Intel RealSense SDK** (for real-camera use)
- **numpy 1.x for the system interpreter** — simulation mode's Python publisher
  imports `cv2`, which apt builds against numpy 1.x. A pip `--user` numpy 2.x
  shadows it and breaks the import; see
  [Troubleshooting](#troubleshooting) if `import cv2` fails.

### Install ROS 2 Dependencies

```bash
sudo apt install ros-$ROS_DISTRO-vision-opencv
sudo apt install ros-$ROS_DISTRO-message-filters
sudo apt install ros-$ROS_DISTRO-realsense2-camera
```

### Install Pangolin (required)

Pangolin provides the 3D viewer and is a hard dependency of the ORB-SLAM3 wrapper
(`find_package(Pangolin REQUIRED)` in `CMakeLists.txt`). Install it with
`sudo apt install ros-jazzy-pangolin` on Jazzy. For a source build pinned to
v0.9.1, use the steps below.

**1. Install Pangolin's build dependencies:**
```bash
sudo apt install -y build-essential cmake ninja-build pkg-config git \
  libepoxy-dev wayland-protocols libegl1-mesa-dev libgl1-mesa-dev \
  libglew-dev libx11-dev libxkbcommon-dev libwayland-dev libeigen3-dev
```

**2. Clone and build Pangolin v0.9.1:**
```bash
mkdir -p ~/thirdparty && cd ~/thirdparty
git clone --depth 1 --branch v0.9.1 https://github.com/stevenlovegrove/Pangolin.git
cd Pangolin
cmake -B build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_EXAMPLES=OFF \
  -DBUILD_TESTS=OFF \
  -DBUILD_TOOLS=OFF \
  -DBUILD_PANGOLIN_PYTHON=OFF
cmake --build build -j$(nproc)
```

**3. Install it system-wide:**
```bash
sudo cmake --install build
sudo ldconfig
```

**4. Verify:**
```bash
ls /usr/local/lib/cmake/Pangolin/PangolinConfig.cmake
```

> **Version note:** v0.9.1 is the recommended pin. ORB-SLAM3 only uses the
> long-stable Pangolin API (`CreateWindowAndBind`, `CreatePanel`,
> `CreateDisplay`, `OpenGlRenderState`, `OpenGlMatrix`, `ProjectionMatrix`,
> `ModelViewLookAt`, `Handler3D`, `View`, `Var`, `BindToContext`,
> `FinishFrame`), all of which are present in v0.9.x.

---

## Installation & Build

### Step 1 — Create the ROS 2 Workspace

```bash
mkdir -p ~/ros2_ws/src
```

### Step 2 — Clone the Repository

```bash
cd ~/ros2_ws/src
git clone -b main https://github.com/alsfheng/ros2_orbslam3.git ORB_SLAM3_ROS2
```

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

#### Dataset requirement

Simulation mode **does** need the dataset on disk — it is what supplies the
image stream in place of a camera. It is *not* bundled with this repository
(`datasets/` is listed in `.gitignore`).

`scripts/tum_publisher.py` will download it automatically on first launch if it
is missing, but that lands the ~1.4 GB sequence inside `install/`, where a
`colcon build` can wipe it. Prefer pre-downloading into the **source** tree:

```bash
mkdir -p ~/ros2_ws/src/ORB_SLAM3_ROS2/datasets/tum_rgbd
cd ~/ros2_ws/src/ORB_SLAM3_ROS2/datasets/tum_rgbd
curl -fLO https://vision.in.tum.de/rgbd/dataset/freiburg3/rgbd_dataset_freiburg3_long_office_household.tgz
tar -xzf rgbd_dataset_freiburg3_long_office_household.tgz
rm rgbd_dataset_freiburg3_long_office_household.tgz
```

Then re-run `colcon build` so it is copied into the package share directory.

> The `datasets/` directory must exist before the first build even if you do not
> want the dataset — `CMakeLists.txt` installs it unconditionally, and CMake
> errors out if it is absent. `mkdir -p datasets/tum_rgbd` is enough.

**The real-camera launch files (`d435i.launch.py`, `server_controller.launch.py`,
`client_controller.launch.py`) need no dataset at all** — they stream live from
the D435i via `realsense2_camera`.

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
> `evo` is a Python tool and shares the interpreter's numpy. If it fails with
> a numpy ABI error, see the numpy entry under [Troubleshooting](#troubleshooting).

**View the 3D map point cloud:**
```bash
pcl_viewer ~/ros2_ws/MPC/MapPointCloud.ply
```

---

## Troubleshooting

**`Could not find a package configuration file provided by "Pangolin"`:**

Pangolin is not installed. It is not an apt package — build it from source as
described in [Install Pangolin](#install-pangolin-required) above, then re-run
`colcon build`.

If it *is* installed but CMake still cannot find it, point CMake at the prefix:
```bash
colcon build --symlink-install --packages-select orbslam3 \
  --cmake-args -DCMAKE_PREFIX_PATH=/usr/local
```

**`libpango_*.so: cannot open shared object file` at runtime:**
```bash
sudo ldconfig
```

**`CMake Error: install DIRECTORY given no DESTINATION` / missing `datasets`:**
```bash
mkdir -p ~/ros2_ws/src/ORB_SLAM3_ROS2/datasets/tum_rgbd
```
`CMakeLists.txt` installs `datasets/`, which is gitignored and therefore absent
in a fresh clone.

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

**Viewer windows freeze and the desktop offers "Force Quit" (Wayland session):**

Symptom: SLAM keeps running normally in the terminal — the map initializes,
`*Loop detected` appears, the publisher reaches `Finished publishing dataset` —
but the *"ORB-SLAM3: Current Frame"* window never repaints past
`WAITING FOR IMAGES`, and GNOME pops *"rgbd" is not responding*. Clicking
**Force Quit** sends `SIGKILL`, which the launch log reports as
`process has died ... exit code -9`.

Two separate causes, both specific to a Wayland session:

1. **Pangolin opens a native Wayland window.** If Pangolin was built with the
   Wayland backend (it is, if `libwayland-dev` was installed per
   [Install Pangolin](#install-pangolin-required)), its factory registers
   precedence `default:90` against X11's `default:100`. Lower wins, so
   `CreateWindowAndBind` picks Wayland.
2. **OpenCV's Qt5 highgui is driven from a non-main thread.** ORB-SLAM3 calls
   `cv::namedWindow` / `cv::imshow` / `cv::waitKey` from the viewer thread
   (`Thirdparty/ORB_SLAM3/src/Viewer.cc`), which prints
   `QSocketNotifier: Can only be used with threads started with QThread`.

Fixing only one of them makes things worse — you end up with one native-Wayland
window and one XWayland window driven from the same thread. Force **both** onto
X11:

```bash
QT_QPA_PLATFORM=xcb PANGOLIN_WINDOW_URI=x11:// \
  ros2 launch orbslam3 tum3.launch.py mode:=rgbd playback_rate:=1.0
```

Also raise the compositor's alive-ping timeout so a slow repaint does not
trigger the dialog in the first place (default is 5 s):

```bash
gsettings set org.gnome.mutter check-alive-timeout 60000
```

Verify which session you are on with `echo $XDG_SESSION_TYPE` — on `x11` this
entry does not apply.

**Important:** never resolve this with **Force Quit**. Trajectory and map are
written from the node destructor *after* `Shutdown()` and the final global BA
(`src/rgbd/rgbd-slam-node.cpp`), and `SIGKILL` runs no destructor — the run
produces no output files. End a run with **Ctrl-C on the launch** and wait for
the final BA. Note that the `ORB_SLAM3 Node finished. Trajectory saved in ...`
line is a fixed `LogInfo` in the launch exit handler and prints whether or not
anything was actually written; check `~/ros2_ws/KFT/` to confirm.

If the windows still freeze, run headless — SLAM and the output files are
unaffected:
```bash
ros2 launch orbslam3 d435i.launch.py mode:=rgbd enable_viewer:=false
```

**Build fails with OpenCV version error:**

This project requires **OpenCV ≥ 4.4**. Check the version the *C++ build*
actually uses — the Python binding is a different thing and can fail for
unrelated reasons (see the numpy entry below):
```bash
pkg-config --modversion opencv4
```

**`ImportError: numpy.core.multiarray failed to import` (Python nodes):**

Ubuntu's `python3-opencv` and ROS 2's `cv_bridge` are compiled against apt's
**numpy 1.x**. A `pip install --user numpy` 2.x in `~/.local` shadows it, and
every `import cv2` in that interpreter then fails. This breaks
`tum_publisher.py`, and therefore all of simulation mode.

`scripts/tum_publisher.py` already guards against this — it drops user-site
from `sys.path` before importing `cv2`, so `ros2 launch`, `ros2 run` and direct
execution all work regardless. You only need to act if your *own* scripts hit
it.

Check which numpy wins:
```bash
python3 -c "import numpy; print(numpy.__version__, numpy.__file__)"
```

Per-command workaround:
```bash
PYTHONNOUSERSITE=1 python3 your_script.py
```

Permanent fix — drop the shadowing copy so apt's numpy 1.26 is used again:
```bash
python3 -m pip uninstall numpy          # removes only the ~/.local copy
python3 -c "import numpy, cv2; print(numpy.__version__, cv2.__version__)"
```
Reversible with `python3 -m pip install --user numpy==2.2.3`. Check first that
nothing you rely on needs numpy ≥ 2:
```bash
python3 -m pip list --user
```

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
| `ORB_SLAM3_FINAL_GBA=0` | Skip the final global bundle adjustment before saving (stock ORB-SLAM3 behaviour) |
| `PANGOLIN_WINDOW_URI=x11://` | Force Pangolin onto X11 instead of its native Wayland backend — see [Troubleshooting](#troubleshooting) |
| `QT_QPA_PLATFORM=xcb` | Force OpenCV's Qt5 highgui window onto XWayland — use together with `PANGOLIN_WINDOW_URI` |

## Build System Notes

- The build targets C++17 (`-std=c++17`) and compiles with `-O3 -march=native` in Release mode.
- Shared libraries (`libORB_SLAM3.so`, `libDBoW2.so`, `libg2o.so`) are installed into the standard ROS 2 `lib/` directory and added to `LD_LIBRARY_PATH` automatically by the launch files.
- Python site-packages path is set for **ROS 2 Jazzy on Ubuntu 24.04** (`python3.12`). If using a different distro, update line 11 of `CMakeLists.txt`.

## Acknowledgments

This repository is based on [curryc/ros2_orbslam3](https://github.com/curryc/ros2_orbslam3) with additions for stereo-inertial mode, improved build system, D435i integration, distributed launch support, and TUM dataset simulation.
