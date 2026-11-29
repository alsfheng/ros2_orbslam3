#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"

sequence=rgbd_dataset_freiburg3_long_office_household
dataset="$rgb_map_repo/datasets/tum_rgbd/$sequence"
download=true
headless=false
skip=2
while (( $# )); do
    case "$1" in
        --headless) headless=true; shift ;;
        --dataset) dataset="${2:?Expected an extracted TUM dataset directory}"; download=false; shift 2 ;;
        --skip) skip="${2:?Expected a frame skip count}"; shift 2 ;;
        *) printf 'Usage: %s [--headless] [--dataset PATH] [--skip COUNT]\n' "$0" >&2; exit 2 ;;
    esac
done
if [[ ! "$skip" =~ ^(0|[1-9][0-9]*)$ ]]; then
    printf -- '--skip must be a nonnegative integer.\n' >&2
    exit 2
fi

source_rtabmap
if ! command -v rtabmap-rgbd_dataset >/dev/null; then
    printf 'The rtabmap-rgbd_dataset tool is missing. Install ros-jazzy-rtabmap.\n' >&2
    exit 1
fi

if "$download" && [[ ! -e "$dataset" ]]; then
    parent=$(dirname -- "$dataset")
    mkdir -p "$parent"
    scratch=$(mktemp -d "$parent/.download.XXXXXX")
    trap 'rm -rf -- "$scratch"' EXIT
    url="https://vision.in.tum.de/rgbd/dataset/freiburg3/$sequence.tgz"
    curl --fail --location --retry 2 --output "$scratch/sequence.tgz" "$url"
    tar -xzf "$scratch/sequence.tgz" -C "$scratch"
    if [[ ! -f "$scratch/$sequence/rgb.txt" || ! -f "$scratch/$sequence/depth.txt" ]]; then
        printf 'The downloaded TUM recording is incomplete.\n' >&2
        exit 1
    fi
    mv -Tn -- "$scratch/$sequence" "$dataset"
fi
if [[ ! -f "$dataset/rgb.txt" || ! -f "$dataset/depth.txt" ]]; then
    printf 'Expected rgb.txt and depth.txt in %s\n' "$dataset" >&2
    exit 1
fi

mkdir -p "$rgb_map_output/mapping"
out=$(mktemp -d "$rgb_map_output/mapping/run.XXXXXX")
out=$(cd -- "$out" && pwd)
paired="$out/$sequence"
/usr/bin/python3 "$rgb_map_dir/pair_tum.py" "$dataset" "$paired"

if "$headless" || [[ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    preview=(cat)
else
    preview=(/usr/bin/python3 "$rgb_map_dir/rgb_preview.py" "$paired/rgb_sync" "$skip")
fi
printf 'Mapping the TUM office sequence. Output: %s\n' "$out"
QT_QPA_PLATFORM=offscreen stdbuf -oL -eL rtabmap-rgbd_dataset \
    --output "$out" --output_name tum-office --skip "$skip" "$paired" 2>&1 \
    | tee "$out/mapping.log" | "${preview[@]}"

rtabmap-export --cloud --max_range 8 --decimation 4 --voxel 0.01 \
    --output_dir "$out" --output tum-office-wide "$out/tum-office.db" \
    > "$out/export.log" 2>&1 || { cat "$out/export.log" >&2; exit 1; }
cloud="$out/tum-office-wide_cloud.ply"
test -s "$cloud"
printf '\nColored point cloud: %s\nRTAB-Map database: %s\n' "$cloud" "$out/tum-office.db"
