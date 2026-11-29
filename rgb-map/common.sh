# Shared paths and runtime setup for the RGB-D mapping tools.
rgb_map_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
rgb_map_repo=$(dirname -- "$rgb_map_dir")
rgb_map_output=${RGB_MAP_OUTPUT_DIR:-"$rgb_map_repo/build/rgb-map"}

source_jazzy() {
    if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
        printf 'ROS 2 Jazzy is required at /opt/ros/jazzy. See the README.\n' >&2
        return 1
    fi
    set +u
    source /opt/ros/jazzy/setup.bash
    set -u
}

source_rtabmap() {
    source_jazzy
    if [[ -n "${RGB_MAP_RTABMAP_ROOT:-}" ]]; then
        local root="$RGB_MAP_RTABMAP_ROOT"
        export PATH="$root/opt/ros/jazzy/bin:$PATH"
        export LD_LIBRARY_PATH="$root/opt/ros/jazzy/lib:$root/opt/ros/jazzy/lib/x86_64-linux-gnu:$root/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
    fi
    if ! command -v rtabmap-export >/dev/null; then
        printf 'RTAB-Map tools are missing. Install ros-jazzy-rtabmap.\n' >&2
        return 1
    fi
}
