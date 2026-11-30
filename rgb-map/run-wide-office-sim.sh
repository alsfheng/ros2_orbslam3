#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"

headless=false
navigation=false
demo=false
profile=false
front_view=false
house=false
wheelchair=false
capture=false
for option in "$@"; do
    case "$option" in
        --headless) headless=true ;;
        --mapping-capture) house=true; headless=true; capture=true ;;
        --navigation) navigation=true ;;
        --demo) navigation=true; demo=true ;;
        --profile) profile=true ;;
        --front-view) front_view=true ;;
        --house) house=true ;;
        --wheelchair) house=true; wheelchair=true ;;
        *) printf 'Usage: %s [--house | --wheelchair | --mapping-capture] [--navigation | --demo] [--profile] [--front-view] [--headless]\n' "$0" >&2; exit 2 ;;
    esac
done
if "$capture" && { "$wheelchair" || "$navigation"; }; then
    printf 'Mapping capture uses the house Diffbot with the RGB-D camera.\n' >&2
    exit 2
fi

if "$house"; then
    work_dir="$rgb_map_output/house"
    if [[ ! -f "$work_dir/house.sdf" || ! -f "$work_dir/house-nav2.yaml" || ! -f "$work_dir/house-navigation.rviz" ]]; then
        "$rgb_map_dir/prepare-house.sh"
    fi
    work_dir=$(cd -- "$work_dir" && pwd)
    scene="$work_dir/models"
    world="$work_dir/house.sdf"
else
    if "$front_view" || "$profile"; then navigation=true; fi
    work_dir="$rgb_map_output/sim"
    if [[ ! -s "$work_dir/active-assets" ]]; then
        printf 'Prepare the TUM office world with prepare-office-sim.sh first. See the README.\n' >&2
        exit 1
    fi
    work_dir=$(cd -- "$work_dir" && pwd)
    assets="$work_dir/$(< "$work_dir/active-assets")"
    scene="$assets/scene"
    if "$navigation"; then scene="$assets/nav-scene"; fi
    world="$scene/office.sdf"
    if [[ ! -f "$world" ]]; then
        printf 'Generated office world is missing from %s. Re-run prepare-office-sim.sh.\n' "$scene" >&2
        exit 1
    fi
fi

source_jazzy
logs=$(mktemp -d "$work_dir/sim.XXXXXX")
if [[ -n "${RGB_MAP_GAZEBO_ROOT:-}" ]]; then
    # Support an alternate prefix containing unpacked Jazzy runtime packages.
    local_root="$RGB_MAP_GAZEBO_ROOT"
    prefix="$local_root/opt/ros/jazzy"
    vendor="$prefix/opt"
    gz="$vendor/gz_tools_vendor/bin/gz"
    bridge="$prefix/lib/ros_gz_bridge/parameter_bridge"
    gui_template="$vendor/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config"
    config="$logs/gz-config"
    mkdir -p "$config"
    for yaml in "$vendor"/*/share/gz/*.yaml; do
        sed "s|library_path: /opt/ros/jazzy|library_path: $prefix|" "$yaml" > "$config/${yaml##*/}"
    done
    export GZ_CONFIG_PATH="$config"
    for library_dir in "$vendor"/*/lib; do
        LD_LIBRARY_PATH="$library_dir:${LD_LIBRARY_PATH:-}"
    done
    export LD_LIBRARY_PATH="$prefix/lib:$prefix/lib/x86_64-linux-gnu:$local_root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
    export AMENT_PREFIX_PATH="$prefix:${AMENT_PREFIX_PATH:-}"
    export QML2_IMPORT_PATH="$vendor/gz_sim_vendor/lib/gz-sim-8/plugins/gui:$local_root/usr/lib/x86_64-linux-gnu/qt5/qml${QML2_IMPORT_PATH:+:$QML2_IMPORT_PATH}"
    export GZ_SIM_SYSTEM_PLUGIN_PATH="$vendor/gz_sim_vendor/lib/gz-sim-8/plugins"
    export GZ_SIM_PHYSICS_ENGINE_PATH="$vendor/gz_physics_vendor/lib/gz-physics-7/engine-plugins"
    export GZ_RENDERING_PLUGIN_PATH="$vendor/gz_rendering_vendor/lib/gz-rendering-8/engine-plugins"
    export GZ_RENDERING_RESOURCE_PATH="$vendor/gz_rendering_vendor/share/gz/gz-rendering8"
    export OGRE2_RESOURCE_PATH="$vendor/gz_ogre_next_vendor/lib/OGRE-Next"
    export GZ_GUI_PLUGIN_PATH="$vendor/gz_sim_vendor/lib/gz-sim-8/plugins/gui:$vendor/gz_gui_vendor/lib/gz-gui-8/plugins"
else
    if ! gz=$(command -v gz) || ! bridge_prefix=$(ros2 pkg prefix ros_gz_bridge 2>/dev/null); then
        printf 'Install ros-jazzy-ros-gz for Gazebo Harmonic and the ROS bridge.\n' >&2
        exit 1
    fi
    bridge="$bridge_prefix/lib/ros_gz_bridge/parameter_bridge"
    gui_template="$(ros2 pkg prefix gz_sim_vendor)/opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config"
fi
if [[ ! -x "$gz" || ! -x "$bridge" ]]; then
    printf 'The Gazebo or ROS bridge executable is missing. See the README.\n' >&2
    exit 1
fi
export GZ_SIM_RESOURCE_PATH="$scene${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
if "$capture"; then
    export GZ_PARTITION="${GZ_PARTITION:-rgb_map_${USER:-local}_$$}"
else
    export GZ_PARTITION="${GZ_PARTITION:-wide_office_${USER:-local}}"
fi
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

if "$navigation" && [[ -n "${RGB_MAP_NAV2_ROOT:-}" ]]; then
    nav_root="$RGB_MAP_NAV2_ROOT"
    nav_prefix="$nav_root/opt/ros/jazzy"
    export LD_LIBRARY_PATH="$nav_prefix/lib:$nav_prefix/lib/x86_64-linux-gnu:$nav_root/usr/lib:$nav_root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
    export AMENT_PREFIX_PATH="$nav_prefix:$AMENT_PREFIX_PATH"
    export PYTHONPATH="$nav_prefix/lib/python3.12/site-packages:${PYTHONPATH:-}"
fi
if "$navigation" && ! ros2 pkg prefix nav2_amcl >/dev/null 2>&1; then
    printf 'Install ros-jazzy-nav2-bringup to use autonomous navigation.\n' >&2
    exit 1
fi

if "$wheelchair"; then
    urdf="$rgb_map_dir/coolhut.urdf"
    "$gz" sdf -p "$urdf" > "$logs/coolhut.sdf"
    /usr/bin/python3 "$rgb_map_dir/prepare_coolhut.py" "$work_dir" "$logs/coolhut.sdf" "$logs"
    world="$logs/coolhut-house.sdf"
fi

sim_args=(-r -v 3 "$world")
if "$headless"; then
    sim_args+=(-s)
    if "$navigation" || "$house"; then sim_args+=(--headless-rendering); fi
elif [[ -r "$gui_template" ]]; then
    gui="$logs/office-gui.config"
    camera_pose="-2.0 -4.4 5.3 0 0.67 0.72"
    if "$house"; then camera_pose="-6 -10 15 0 0.88 0.95"; fi
    sed -e 's|<width>1000</width>|<width>1440</width>|' \
        -e "s|<camera_pose>.*</camera_pose>|<camera_pose>$camera_pose</camera_pose>|" \
        "$gui_template" > "$gui"
    sim_args+=(--gui-config "$gui")
fi

printf 'Gazebo and ROS bridge logs: %s\n' "$logs"
pids=()
profile_pid=
cleanup() {
    if [[ -n "$profile_pid" ]]; then
        kill -TERM "$profile_pid" 2>/dev/null || true
    fi
    for pid in "${pids[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if "$profile"; then
    printf 'Recording resource metrics in %s/profile. Press Ctrl+C to finish.\n' "$logs"
    setsid /usr/bin/python3 "$rgb_map_dir/profile_resources.py" "$$" "$logs/profile" &
    profile_pid=$!
fi

setsid "$gz" sim "${sim_args[@]}" > "$logs/gazebo.log" 2>&1 &
sim_pid=$!
pids+=("$sim_pid")
bridge_topics=(
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
    '/office_sim/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
    '/office_sim/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry'
)
if ! "$capture"; then
    bridge_topics+=(
        '/office_sim/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'
        '/office_sim/odom_tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
        --ros-args -r /office_sim/odom_tf:=/tf
    )
fi
"$bridge" "${bridge_topics[@]}" > "$logs/bridge.log" 2>&1 &
bridge_pid=$!
pids+=("$bridge_pid")

if "$wheelchair"; then
    "$bridge" '/office_sim/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model' \
        --ros-args -r /office_sim/joint_states:=/joint_states > "$logs/joints.log" 2>&1 &
    pids+=("$!")
    ros2 run robot_state_publisher robot_state_publisher \
        --ros-args --params-file "$logs/coolhut-state.yaml" > "$logs/robot-state.log" 2>&1 &
    pids+=("$!")
fi

if "$navigation" || "$house"; then
    camera=/office_sim/d435i
    "$bridge" \
        "$camera/image@sensor_msgs/msg/Image[gz.msgs.Image" \
        "$camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image" \
        "$camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
        > "$logs/camera-bridge.log" 2>&1 &
    pids+=("$!")
    rviz=true
    front_rviz="$front_view"
    if "$headless"; then
        rviz=false
        front_rviz=false
    fi
    if "$capture"; then
        : # The offline recorder consumes the camera streams directly.
    elif "$wheelchair" && "$navigation"; then
        ros2 launch "$rgb_map_dir/navigation.launch.py" \
            map:="$work_dir/aws-assets/maps/turtlebot3_waffle_pi/map.yaml" world:="$world" \
            params:="$logs/coolhut-nav2.yaml" rviz:="$rviz" rviz_config:="$logs/house-navigation.rviz" \
            external_camera_tf:=true rolling:=true front_view:=true > "$logs/navigation.log" 2>&1 &
    elif "$wheelchair"; then
        ros2 launch "$rgb_map_dir/house.launch.py" rviz:="$rviz" \
            external_camera_tf:=true rviz_config:="$logs/house-view.rviz" > "$logs/house.log" 2>&1 &
    elif "$house" && "$navigation"; then
        ros2 launch "$rgb_map_dir/navigation.launch.py" \
            map:="$work_dir/aws-assets/maps/turtlebot3_waffle_pi/map.yaml" world:="$world" \
            params:="$work_dir/house-nav2.yaml" rviz:="$rviz" rviz_config:="$work_dir/house-navigation.rviz" \
            camera_x:=0.286 camera_z:=0.792 rolling:=true front_view:=true > "$logs/navigation.log" 2>&1 &
    elif "$house"; then
        ros2 launch "$rgb_map_dir/house.launch.py" rviz:="$rviz" > "$logs/house.log" 2>&1 &
    else
        ros2 launch "$rgb_map_dir/navigation.launch.py" \
            map:="$scene/office.yaml" world:="$world" rviz:="$rviz" \
            front_view:="$front_view" front_rviz:="$front_rviz" > "$logs/navigation.log" 2>&1 &
    fi
    if ! "$capture"; then pids+=("$!"); fi
fi

sleep 1
if ! kill -0 "${pids[@]}" 2>/dev/null; then
    tail -30 "$logs"/*.log >&2
    exit 1
fi

if "$navigation"; then
    printf 'Nav2 is starting. Use Nav2 Goal in RViz once Navigation is active.\n'
    if "$demo"; then
        goal=()
        if "$house"; then goal=(4.45 0.31 -0.6); fi
        /usr/bin/python3 "$rgb_map_dir/demo_goal.py" "${goal[@]}"
        if "$headless"; then exit 0; fi
    fi
    wait -n "${pids[@]}"
elif "$headless" || [[ ! -t 0 ]]; then
    wait -n "${pids[@]}"
else
    printf 'Keep this terminal focused to drive. Press k to stop or Ctrl+C to exit.\n'
    ros2 run teleop_twist_keyboard teleop_twist_keyboard \
        --ros-args -r cmd_vel:=/office_sim/cmd_vel -p speed:=0.25 -p turn:=0.7
fi
