"""Launch one RealSense D435i and its aligned RGB-D recorder."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    driver_launch = Path(get_package_share_directory('realsense2_camera')) / 'launch' / 'rs_launch.py'
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(driver_launch)),
        launch_arguments={
            'camera_name': 'camera',
            'camera_namespace': 'camera',
            'enable_color': 'true',
            'enable_depth': 'true',
            'enable_sync': 'true',
            'align_depth.enable': 'true',
            'depth_module.depth_profile': '640x480x30',
            'rgb_camera.color_profile': '640x480x30',
        }.items(),
    )
    recorder = ExecuteProcess(
        cmd=['/usr/bin/python3', '-u', str(Path(__file__).with_name('record_handheld_rgbd.py')),
             LaunchConfiguration('output')],
        output='screen',
        sigterm_timeout='15',
    )
    return LaunchDescription([
        DeclareLaunchArgument('output'),
        RegisterEventHandler(OnProcessExit(target_action=recorder,
                                           on_exit=[Shutdown(reason='RGB-D recorder exited')])),
        driver,
        recorder,
    ])
