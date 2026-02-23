import os
import tarfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, AppendEnvironmentVariable, RegisterEventHandler, LogInfo, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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
    work_dir = os.path.join(os.getcwd())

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
    
    # Mode-specific config files
    config_mono = os.path.join(pkg_share, 'config', 'monocular', 'TUM3.yaml')
    config_rgbd = os.path.join(pkg_share, 'config', 'rgb-d', 'TUM3.yaml')
    # Stereo config for TUM3 doesn't exist by default, reusing mono (user should provide one if they have it) or invalid.
    config_stereo = config_mono 
    
    # We default to the downloaded TUM3 dataset if found in the package share directory
    default_dataset = os.path.join(pkg_share, 'datasets', 'tum_rgbd', 'rgbd_dataset_freiburg3_long_office_household')

    # Declare arguments
    vocab_arg = DeclareLaunchArgument(
        'vocab', 
        default_value=default_vocab,
        description='Path to ORB vocabulary file'
    )
    
    # We allow the user to override config, but if empty we select based on node logic
    config_arg = DeclareLaunchArgument(
        'config',
        default_value='',
        description='Path to YAML configuration file (leave empty to use default based on mode)'
    )
    
    dataset_arg = DeclareLaunchArgument(
        'dataset',
        default_value=default_dataset,
        description='Path to TUM dataset root folder'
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

    playback_rate_arg = DeclareLaunchArgument(
        'playback_rate',
        default_value='0.5',
        description='Dataset playback speed scale. 1.0=realtime, 0.5=half speed (more stable)'
    )

    startup_delay_arg = DeclareLaunchArgument(
        'startup_delay',
        default_value='8.0',
        description='Seconds to wait for SLAM vocabulary loading before publishing frames'
    )

    set_viewer_enabled = SetEnvironmentVariable(
        name='ORB_SLAM3_ENABLE_VIEWER',
        value='1',
        condition=IfCondition(LaunchConfiguration('enable_viewer'))
    )

    # Dataset playback needs RELIABLE QoS so no frames are silently dropped.
    # Live cameras (d435i) use BEST_EFFORT to match the driver.
    set_reliable_qos = SetEnvironmentVariable(
        name='ORB_SLAM3_QOS_RELIABLE',
        value='1'
    )

    # Validations conditions
    is_mono = IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'mono'"]))
    is_stereo = IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'stereo'"]))
    is_rgbd = IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'rgbd'"]))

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
            ('/camera', '/camera')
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
            ('/camera/left', '/camera/left'),
            ('/camera/right', '/camera/right')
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
            ('/camera/rgb', '/camera/rgb'),
            ('/camera/depth', '/camera/depth')
        ]
    )

    # TUM Image Publisher Node
    publisher_node = Node(
        package=pkg_name,
        executable='tum_publisher.py',
        name='tum_publisher',
        output='screen',
        parameters=[
            {'dataset_path': LaunchConfiguration('dataset')},
            {'mode': LaunchConfiguration('mode')},
            {'playback_rate': LaunchConfiguration('playback_rate')},
            {'startup_delay': LaunchConfiguration('startup_delay')}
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
        dataset_arg,
        mode_arg,
        rectify_arg,
        viewer_arg,
        playback_rate_arg,
        startup_delay_arg,
        set_viewer_enabled,
        set_reliable_qos,
        mono_node,
        stereo_node,
        rgbd_node,
        publisher_node,
        create_exit_handler(mono_node),
        create_exit_handler(stereo_node),
        create_exit_handler(rgbd_node)
    ])
