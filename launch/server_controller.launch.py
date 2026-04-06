"""
Server Controller Launch File
------------------------------
Runs on the ROBOT PC (mobile robot with D435i attached).

Launches only the RealSense D435i camera node in the appropriate mode
(mono, stereo, or rgbd). The camera topics are published over the ROS 2
network so that a remote client PC can subscribe and run ORB-SLAM3.

Usage:
  ros2 launch orbslam3 server_controller.launch.py mode:=rgbd
  ros2 launch orbslam3 server_controller.launch.py mode:=mono
  ros2 launch orbslam3 server_controller.launch.py mode:=stereo
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription


def generate_launch_description():

    # ------------- Arguments -------------
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='mono',
        description='Camera streaming mode: mono, stereo, or rgbd'
    )

    # ------------- Conditions -------------
    is_mono = IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'mono'"]))
    is_stereo = IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'stereo'"]))
    is_rgbd = IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'rgbd'"]))

    # ------------- RealSense Camera Launch -------------
    rs_launch_file = os.path.join(
        get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py'
    )

    # RGB-D Mode
    realsense_rgbd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([rs_launch_file]),
        launch_arguments={
            'rgb_camera.color_profile': '640x480x30',
            'depth_module.depth_profile': '640x480x30',
            'depth_module.infra_profile': '640x480x30',
            'align_depth.enable': 'true',
            'enable_sync': 'true'
        }.items(),
        condition=is_rgbd
    )

    # Monocular Mode (RGB only)
    realsense_mono = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([rs_launch_file]),
        launch_arguments={
            'rgb_camera.color_profile': '640x480x30',
            'enable_depth': 'false',
            'enable_infra1': 'false',
            'enable_infra2': 'false'
        }.items(),
        condition=is_mono
    )

    # Stereo Mode (Infra1 + Infra2)
    realsense_stereo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([rs_launch_file]),
        launch_arguments={
            'depth_module.infra_profile': '640x480x30',
            'enable_infra1': 'true',
            'enable_infra2': 'true',
            'enable_color': 'false',
            'enable_depth': 'false',
            'enable_sync': 'true'
        }.items(),
        condition=is_stereo
    )

    return LaunchDescription([
        mode_arg,
        LogInfo(msg=['[Server] Launching D435i camera in mode: ', LaunchConfiguration('mode')]),
        realsense_mono,
        realsense_stereo,
        realsense_rgbd,
    ])
