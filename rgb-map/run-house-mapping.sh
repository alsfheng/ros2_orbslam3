#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"

dataset=
out=
texture=
handheld=false
compare=false
while (( $# )); do
    case "$1" in
        --dataset) dataset="${2:?Expected the recorded RGB-D directory}"; shift 2 ;;
        --output) out="${2:?Expected an output directory}"; shift 2 ;;
        --texture) texture="${2:?Expected a reconstruction mode}"; shift 2 ;;
        --compare) compare=true; shift ;;
        --handheld) handheld=true; shift ;;
        *) printf 'Usage: %s [--dataset PATH] [--output PATH] [--handheld [--compare] | --texture MODE]\n' "$0" >&2; exit 2 ;;
    esac
done
if "$compare" && ! "$handheld"; then
    printf -- '--compare requires --handheld.\n' >&2
    exit 2
fi
if "$handheld" && [[ -z "$dataset" || -n "$texture" ]]; then
    printf -- '--handheld requires --dataset and exports a colored TSDF mesh.\n' >&2
    exit 2
fi
if [[ -n "$texture" && "$texture" != visual && "$texture" != visual-recovery && "$texture" != depth-assisted ]]; then
    printf -- '--texture expects visual, visual-recovery, or depth-assisted.\n' >&2
    exit 2
fi

workspace=$(cd -- "$rgb_map_repo/../.." && pwd)
if [[ -z "${RGB_MAP_RTABMAP_ROOT:-}" && -x "$workspace/build/colored-mapping/root/opt/ros/jazzy/bin/rtabmap-export" ]]; then
    export RGB_MAP_RTABMAP_ROOT="$workspace/build/colored-mapping/root"
fi
if [[ -z "${RGB_MAP_GAZEBO_ROOT:-}" && -d "$workspace/build/wide-office-sim/gazebo/root" ]]; then
    export RGB_MAP_GAZEBO_ROOT="$workspace/build/wide-office-sim/gazebo/root"
fi
source_rtabmap
prefix=$(dirname -- "$(dirname -- "$(command -v rtabmap-export)")")
lib="$prefix/lib/x86_64-linux-gnu"
include=("$prefix"/include/rtabmap-*/rtabmap/core/Rtabmap.h)
if [[ ! -r "${include[0]}" ]] || ! pkg-config --exists opencv4 pcl_common; then
    printf 'RTAB-Map, OpenCV, and PCL development headers are required.\n' >&2
    exit 1
fi

if [[ -z "$out" ]]; then
    mkdir -p "$rgb_map_output/house-mapping"
    out=$(mktemp -d "$rgb_map_output/house-mapping/run.XXXXXX")
else
    mkdir -p "$out"
fi
out=$(cd -- "$out" && pwd)
if [[ -e "$out/visual.db" || -e "$out/visual-recovery.db" || -e "$out/depth-assisted.db" || -e "$out/handheld.db" ]]; then
    printf 'Choose an output directory with no existing mapping databases.\n' >&2
    exit 1
fi
printf 'House mapping output: %s\n' "$out"

if [[ -z "$dataset" ]]; then
    dataset="$out/rgbd"
    house="$rgb_map_output/house"
    if [[ ! -r "$house/house.sdf" ]]; then "$rgb_map_dir/prepare-house.sh"; fi
    simulator=
    cleanup() {
        if [[ -n "$simulator" ]]; then
            kill -TERM "$simulator" 2>/dev/null || true
            wait "$simulator" || true
        fi
    }
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((20 + RANDOM % 80))}"
    "$rgb_map_dir/run-wide-office-sim.sh" --mapping-capture &
    simulator=$!
    /usr/bin/python3 "$rgb_map_dir/record_house_rgbd.py" "$dataset" \
        "$house/aws-assets/maps/turtlebot3_waffle_pi/map.yaml" | tee "$out/survey.log"
    cleanup
    simulator=
fi
dataset=$(cd -- "$dataset" && pwd)
read -r -a compiler_flags <<< "$(pkg-config --cflags opencv4 pcl_common)"
link_paths=(-L"$lib" -Wl,-rpath-link,"$lib")
if [[ -n "${RGB_MAP_RTABMAP_ROOT:-}" ]]; then
    deps="$RGB_MAP_RTABMAP_ROOT/usr/lib/x86_64-linux-gnu"
    link_paths+=(-L"$deps" -Wl,-rpath-link,"$deps")
fi
g++ -O2 -std=c++17 -I"${include[0]%/rtabmap/core/Rtabmap.h}" "${compiler_flags[@]}" \
    "$rgb_map_dir/map_house_rgbd.cpp" -o "$out/map_house_rgbd" "${link_paths[@]}" \
    -lrtabmap_core -lopencv_imgcodecs -lopencv_core

export OMP_NUM_THREADS="${OMP_NUM_THREADS:-2}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
if "$handheld"; then
    fusion_python=${RGB_MAP_FUSION_PYTHON:-python3}
    "$fusion_python" -c 'import open3d, PIL, scipy' || {
        printf 'Install Open3D, Pillow, and SciPy in the RGB_MAP_FUSION_PYTHON environment.\n' >&2
        exit 1
    }
    "$out/map_house_rgbd" "$dataset" "$out/handheld.db" 1 handheld > "$out/handheld.log" 2>&1
    if "$compare"; then
        if ! (
            rtabmap-export --poses_camera --poses_format 10 --output_dir "$out" --output rtab "$out/handheld.db" &&
                "$fusion_python" "$rgb_map_dir/fuse_rgbd.py" "$dataset" "$out/rtab_camera_poses.txt" "$out/rtab-tsdf.ply"
        ) > "$out/rtab-tsdf.log" 2>&1; then
            printf 'RTAB-Map baseline failed. See %s/rtab-tsdf.log\n' "$out" >&2
        fi
    fi
    rtabmap-globalBundleAdjustment "$out/handheld.db" > "$out/bundle-adjustment.log" 2>&1
    rtabmap-export --opt 2 --poses_camera --poses_format 10 --output_dir "$out" --output handheld \
        "$out/handheld.db" > "$out/poses-export.log" 2>&1
    "$fusion_python" "$rgb_map_dir/fuse_rgbd.py" "$dataset" "$out/handheld_camera_poses.txt" "$out/handheld-tsdf.ply"
    exit 0
fi

for mode in visual visual-recovery depth-assisted; do
    "$out/map_house_rgbd" "$dataset" "$out/$mode.db" 2 "$mode" > "$out/$mode.log" 2>&1 || {
        tail -n 20 "$out/$mode.log" >&2
        exit 1
    }
    printf '%s: %s\n' "$mode" "$(tail -n 1 "$out/$mode.log")"
    rtabmap-export --cloud --map --poses --poses_camera --poses_format 10 --max_range 6 \
        --decimation 4 --voxel 0.01 --threads 4 --output_dir "$out" --output "$mode" \
        "$out/$mode.db" > "$out/$mode-export.log" 2>&1
    test -s "$out/${mode}_cloud.ply"
    test -s "$out/$mode.pgm"
    test -s "$out/$mode.yaml"
done

if [[ -n "$texture" ]]; then
    rtabmap-export --mesh --texture --max_range 6 --decimation 3 --voxel 0.015 \
        --poisson_size 0.025 --max_polygons 640000 --texture_size 4096 --texture_count 4 \
        --texture_depth_error 0.08 --texture_range 6 --threads 4 \
        --output_dir "$out" --output "$texture" "$out/$texture.db" > "$out/$texture-mesh.log" 2>&1
    test -s "$out/${texture}_mesh.obj"
fi

printf 'Colored point clouds and occupancy maps: %s\n' "$out"
