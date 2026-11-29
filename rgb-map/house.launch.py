from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    directory = Path(__file__).resolve().parent
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("rviz_config", default_value=str(directory / "house-view.rviz")),
        DeclareLaunchArgument("external_camera_tf", default_value="false"),
        Node(
            package="tf2_ros", executable="static_transform_publisher", name="house_camera_mount",
            condition=UnlessCondition(LaunchConfiguration("external_camera_tf")),
            arguments=["--x", "0.286", "--z", "0.792", "--frame-id", "office_base_link",
                       "--child-frame-id", "office_camera_link"],
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher", name="house_camera_optical",
            condition=UnlessCondition(LaunchConfiguration("external_camera_tf")),
            arguments=["--roll", "-1.5707963", "--yaw", "-1.5707963",
                       "--frame-id", "office_camera_link", "--child-frame-id", "office_camera_optical_frame"],
        ),
        ExecuteProcess(cmd=[
            "/usr/bin/python3", str(directory / "front_view.py"),
            "--ros-args", "-p", "use_sim_time:=true", "-p", "rolling:=true",
        ]),
        Node(
            package="rviz2", executable="rviz2", name="house_rolling_view",
            arguments=["-d", LaunchConfiguration("rviz_config")],
            parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
