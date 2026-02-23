import os
import tarfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, AppendEnvironmentVariable, RegisterEventHandler, LogInfo, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'orbslam3'
    pkg_share = get_package_share_directory(pkg_name)

    # Check if ORBvoc.txt exists, if not unzip it
    vocab_path = os.path.join(pkg_share, 'vocabulary', 'ORBvoc.txt')
    if not os.path.exists(vocab_path):
        vocab_tar = os.path.join(pkg_share, 'vocabulary', 'ORBvoc.txt.tar.gz')
        if os.path.exists(vocab_tar):
            print(f"[Launch] Unzipping vocabulary from {vocab_tar}...")
            with tarfile.open(vocab_tar, "r:gz") as tar:
                tar.extractall(path=os.path.dirname(vocab_path))

    home_dir = os.path.expanduser('~')
    work_dir = os.path.join(home_dir, 'ros2_ws')

    # Environment Setup
    # Libraries (libORB_SLAM3.so, libDBoW2.so, libg2o.so) are installed
    # alongside the package in the standard ROS2 lib directory.
    pkg_lib_path = os.path.join(os.path.dirname(pkg_share), '..', 'lib')
    
    set_library_path = AppendEnvironmentVariable(
        'LD_LIBRARY_PATH',
        pkg_lib_path
    )
    
    # Default paths
    default_vocab = os.path.join(pkg_share, 'vocabulary', 'ORBvoc.txt')
    default_dataset = os.path.join(pkg_share, 'datasets', 'tum_rgbd', 'rgbd_dataset_freiburg3_long_office_household')

    # Mode-specific config files
    config_mono = os.path.join(pkg_share, 'config', 'monocular', 'RealSense_D435i.yaml')
    config_stereo = os.path.join(pkg_share, 'config', 'stereo', 'RealSense_D435i.yaml')
    config_rgbd = os.path.join(pkg_share, 'config', 'rgb-d', 'RealSense_D435i.yaml')

    # Declare arguments
    vocab_arg = DeclareLaunchArgument(
        'vocab', 
        default_value=default_vocab,
        description='Path to ORB vocabulary file'
    )
    
    config_arg = DeclareLaunchArgument(
        'config',
        default_value='',
        description='Path to YAML configuration file (leave empty to use default based on mode)'
    )

    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='mono',
        description='SLAM mode: mono, stereo, or rgbd'
    )

    rectify_arg = DeclareLaunchArgument(
        'rectify',
        default_value='false',
        description='Rectify stereo images (true/false)'
    )

    viewer_arg = DeclareLaunchArgument(
        'enable_viewer',
        default_value='true',
        description='Enable Pangolin viewer (true/false)'
    )

    set_viewer_enabled = SetEnvironmentVariable(
        name='ORB_SLAM3_ENABLE_VIEWER',
        value='1',
        condition=IfCondition(LaunchConfiguration('enable_viewer'))
    )

    # Validations conditions
    is_mono = IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'mono'"]))
    is_stereo = IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'stereo'"]))
    is_rgbd = IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'rgbd'"]))

    # ------------- RealSense Camera Launch -------------
    # RGB-D Mode
    realsense_rgbd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        ]),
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
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        ]),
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
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        ]),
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

    # ------------- Monocular Node -------------
    mono_node = Node(
        package=pkg_name,
        executable='mono',
        name='orbslam3_mono',
        output='screen',
        cwd=work_dir,
        condition=is_mono,
        arguments=[
            LaunchConfiguration('vocab'),
            PythonExpression(["'", LaunchConfiguration('config'), "' if '", LaunchConfiguration('config'), "' != '' else '", config_mono, "'"])
        ],
        remappings=[
            ('/camera', '/camera/camera/color/image_raw')
        ]
    )

    # ------------- Stereo Node -------------
    stereo_node = Node(
        package=pkg_name,
        executable='stereo',
        name='orbslam3_stereo',
        output='screen',
        cwd=work_dir,
        condition=is_stereo,
        arguments=[
            LaunchConfiguration('vocab'),
            PythonExpression(["'", LaunchConfiguration('config'), "' if '", LaunchConfiguration('config'), "' != '' else '", config_stereo, "'"]),
            LaunchConfiguration('rectify')
        ],
        remappings=[
            ('/camera/left', '/camera/camera/infra1/image_rect_raw'),
            ('/camera/right', '/camera/camera/infra2/image_rect_raw')
        ]
    )

    # ------------- RGB-D Node -------------
    rgbd_node = Node(
        package=pkg_name,
        executable='rgbd',
        name='orbslam3_rgbd',
        output='screen',
        cwd=work_dir,
        condition=is_rgbd,
        arguments=[
            LaunchConfiguration('vocab'),
            PythonExpression(["'", LaunchConfiguration('config'), "' if '", LaunchConfiguration('config'), "' != '' else '", config_rgbd, "'"])
        ],
        remappings=[
            ('/camera/rgb', '/camera/camera/color/image_raw'),
            ('/camera/depth', '/camera/camera/aligned_depth_to_color/image_raw')
        ]
    )

    # Handle exit event to notify user
    def create_exit_handler(target_node):
        return RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=target_node,
                on_exit=[
                    LogInfo(msg=f"ORB_SLAM3 Node finished. Trajectory saved in ~/ros2_ws/KFT/KeyFrameTrajectory.txt and Map saved in ~/ros2_ws/MPC/MapPointCloud.ply")
                ]
            )
        )

    return LaunchDescription([
        set_library_path,
        vocab_arg,
        config_arg,
        mode_arg,
        rectify_arg,
        viewer_arg,
        set_viewer_enabled,
        realsense_mono,
        realsense_stereo,
        realsense_rgbd,
        mono_node,
        stereo_node,
        rgbd_node,
        create_exit_handler(mono_node),
        create_exit_handler(stereo_node),
        create_exit_handler(rgbd_node)
    ])