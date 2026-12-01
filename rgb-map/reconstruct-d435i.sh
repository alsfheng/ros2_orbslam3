#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
if [[ $# -lt 2 || $# -gt 3 || ( $# == 3 && "$3" != --no-browser ) ]]; then
    printf 'Usage: %s SURVEY_DIRECTORY NEW_OUTPUT_DIRECTORY [--no-browser]\n' "$0" >&2
    exit 2
fi
dataset=$(realpath -e -- "$1")
if [[ ! -s "$dataset/camera.json" || ! -d "$dataset/rgb_sync" || ! -d "$dataset/depth_sync" ]]; then
    printf 'Missing camera.json, rgb_sync, or depth_sync in %s\n' "$dataset" >&2
    exit 2
fi
output=$(realpath -m -- "$2")
if [[ -e "$output" || -L "$output" ]]; then
    printf 'Choose a new reconstruction directory: %s\n' "$output" >&2
    exit 2
fi
export RGB_MAP_FUSION_PYTHON=${RGB_MAP_FUSION_PYTHON:-"$HOME/.venvs/rgbd-fusion/bin/python"}
"$RGB_MAP_FUSION_PYTHON" -c 'import open3d, PIL, scipy'
source_jazzy
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-2}
export OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-1}
mkdir -p -- "$output"
printf 'Rebuilding RTAB-Map models. Logs and meshes: %s\n' "$output"
if ! "$rgb_map_dir/run-house-mapping.sh" --handheld --compare --dataset "$dataset" --output "$output" \
    > "$output/rtabmap.log" 2>&1; then
    printf 'RTAB-Map replay or refinement failed. Check the logs in %s\n' "$output" >&2
fi
printf 'Rebuilding ORB-SLAM3 model.\n'
if ! (
    "$RGB_MAP_FUSION_PYTHON" "$rgb_map_dir/orb_replay.py" "$dataset" "$output" &&
        "$RGB_MAP_FUSION_PYTHON" "$rgb_map_dir/fuse_rgbd.py" "$dataset" "$output/orb-camera-poses.txt" "$output/orb-tsdf.ply"
) > "$output/orb-tsdf.log" 2>&1; then
    printf 'ORB-SLAM3 reconstruction failed. See %s/orb-tsdf.log\n' "$output" >&2
fi
exec "$RGB_MAP_FUSION_PYTHON" "$rgb_map_dir/survey_viewer.py" "$output" "${@:3}"
