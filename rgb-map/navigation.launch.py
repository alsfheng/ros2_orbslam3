from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    directory = Path(__file__).resolve().parent
    params = LaunchConfiguration("params")
    clock = {"use_sim_time": True}
    cmd_vel = [("cmd_vel", "/office_sim/cmd_vel")]
    camera = "/office_sim/d435i"

    nodes = [
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="camera_mount_tf",
            condition=UnlessCondition(LaunchConfiguration("external_camera_tf")),
            arguments=[
                "--x", LaunchConfiguration("camera_x"), "--z", LaunchConfiguration("camera_z"),
                "--frame-id", "office_base_link", "--child-frame-id", "office_camera_link",
            ],
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="camera_optical_tf",
            condition=UnlessCondition(LaunchConfiguration("external_camera_tf")),
            arguments=[
                "--roll", "-1.5707963", "--yaw", "-1.5707963",
                "--frame-id", "office_camera_link",
                "--child-frame-id", "office_camera_optical_frame",
            ],
        ),
        Node(
            package="depthimage_to_laserscan", executable="depthimage_to_laserscan_node",
            name="office_depth_scan",
            parameters=[clock, {
                "output_frame": "office_camera_link", "range_min": 0.25,
                "range_max": 5.8, "scan_height": 24, "scan_time": 1.0 / 15.0,
            }],
            remappings=[
                ("depth", f"{camera}/depth_image"), ("depth_camera_info", f"{camera}/camera_info"),
                ("scan", "/office_sim/scan"),
            ],
        ),
        Node(
            package="nav2_map_server", executable="map_server", name="map_server",
            parameters=[params, {"yaml_filename": LaunchConfiguration("map")}],
        ),
        Node(package="nav2_amcl", executable="amcl", name="amcl", parameters=[params]),
        Node(
            package="nav2_planner", executable="planner_server", name="planner_server",
            parameters=[params],
        ),
        Node(
            package="nav2_controller", executable="controller_server", name="controller_server",
            parameters=[params], remappings=cmd_vel,
        ),
        Node(
            package="nav2_behaviors", executable="behavior_server", name="behavior_server",
            parameters=[params], remappings=cmd_vel,
        ),
        Node(
            package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
            parameters=[params],
        ),
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            parameters=[clock, {"autostart": True, "node_names": ["map_server", "amcl"]}],
        ),
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            parameters=[clock, {
                "autostart": True, "node_names": [
                    "planner_server", "controller_server", "behavior_server", "bt_navigator",
                ],
            }],
        ),
    ]
    return LaunchDescription([
        DeclareLaunchArgument("map"),
        DeclareLaunchArgument("world"),
        DeclareLaunchArgument("params", default_value=str(directory / "nav2.yaml")),
        DeclareLaunchArgument("camera_x", default_value="0.13"),
        DeclareLaunchArgument("camera_z", default_value="0.36"),
        DeclareLaunchArgument("external_camera_tf", default_value="false"),
        DeclareLaunchArgument("rolling", default_value="false"),
        DeclareLaunchArgument("rviz_config", default_value=str(directory / "navigation.rviz")),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("front_view", default_value="false"),
        DeclareLaunchArgument("front_rviz", default_value="false"),
        *nodes,
        *[
            RegisterEventHandler(OnProcessExit(
                target_action=node,
                on_exit=[EmitEvent(event=Shutdown(reason="A navigation node exited"))],
            ))
            for node in nodes
        ],
        Node(
            package="rviz2", executable="rviz2", name="office_navigation_view",
            arguments=["-d", LaunchConfiguration("rviz_config")],
            parameters=[clock], condition=IfCondition(LaunchConfiguration("rviz")),
        ),
        ExecuteProcess(
            cmd=["/usr/bin/python3", str(directory / "navigation_visuals.py"), LaunchConfiguration("world")],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
        ExecuteProcess(
            cmd=["/usr/bin/python3", str(directory / "front_view.py"), "--ros-args",
                 "-p", "use_sim_time:=true", "-p", ["rolling:=", LaunchConfiguration("rolling")]],
            condition=IfCondition(LaunchConfiguration("front_view")),
        ),
        Node(
            package="rviz2", executable="rviz2", name="office_front_camera_view",
            arguments=["-d", str(directory / "front-view.rviz")],
            parameters=[clock], condition=IfCondition(LaunchConfiguration("front_rviz")),
        ),
    ])
