#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
if [[ $# != 1 ]]; then
    printf 'Usage: %s NEW_SURVEY_DIRECTORY\n' "$0" >&2
    exit 2
fi
if [[ -e "$1" || -L "$1" ]]; then
    printf 'Choose a new recording directory: %s\n' "$1" >&2
    exit 2
fi
source_jazzy
/usr/bin/python3 -c 'import cv2, cv_bridge, message_filters, rclpy'
ros2 pkg prefix realsense2_camera >/dev/null
exec ros2 launch "$rgb_map_dir/record_d435i.launch.py" "output:=$(realpath -m -- "$1")"
