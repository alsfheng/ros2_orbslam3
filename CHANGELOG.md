# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased] - 2026-04-06

### Added
- **Distributed System Launch Files**: Added two new launch files to support a distributed ROS 2 setup involving a robot-mounted compute node and an external control room PC.
  - `launch/server_controller.launch.py`: Deploys only the RealSense D435i camera node. Dedicated to run on the mobile robot (Server PC). Exposes topics over the ROS 2 DDS network. Supports mode selection (`mono`, `stereo`, `rgbd`).
  - `launch/client_controller.launch.py`: Deploys only the ORB-SLAM3 core nodes and visualization components (Pangolin viewer). Dedicated to run on the control room workstation (Client PC). Subscribes to camera topics from the remote robot. Retains full configuration and vocabulary handling capabilities.
