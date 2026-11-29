#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"

if [[ $# != 1 || ! -f "$1" ]]; then
    printf 'Usage: %s PATH/TO/tum-office.db\n' "$0" >&2
    exit 2
fi
database=$(realpath -- "$1")
source_rtabmap
sim="$rgb_map_output/sim"
mkdir -p "$sim"
sim=$(cd -- "$sim" && pwd)
assets=$(mktemp -d "$sim/assets.XXXXXX")
printf 'Preparing office assets in %s\n' "$assets"

export_map() {
    local name=$1
    shift
    rtabmap-export "$@" --max_range 8 --output_dir "$assets" --output "$name" "$database" \
        > "$assets/$name.log" 2>&1 || { cat "$assets/$name.log" >&2; return 1; }
}

export_map office-wide --cloud --decimation 4 --voxel 0.01
export_map office-floor --cloud --decimation 1 --voxel 0.01
export_map office-textured --mesh --texture --texture_size 8192 --decimation 2 --voxel 0.012

mesh="$assets/office-textured_mesh.obj"
test -s "$mesh"
sed -i -e 's/^Kd .*/Kd 1 1 1/' -e 's/^Ks .*/Ks 0 0 0/' -e 's/^illum .*/illum 1/' \
    "$assets/office-textured_mesh.mtl"

export OPENBLAS_NUM_THREADS="${RGB_MAP_BLAS_THREADS:-2}"
/usr/bin/python3 "$rgb_map_dir/build_world.py" "$assets/office-wide_cloud.ply" "$assets/scene" \
    --textured-obj "$mesh"
/usr/bin/python3 "$rgb_map_dir/build_world.py" "$assets/office-wide_cloud.ply" "$assets/nav-scene" \
    --textured-obj "$mesh" --rgbd --floor-survey "$assets/office-floor_cloud.ply"

active=$(mktemp "$sim/.active-assets.XXXXXX")
printf '%s\n' "${assets##*/}" > "$active"
mv -f -- "$active" "$sim/active-assets"
printf '\nOffice simulator ready. Occupancy map: %s/nav-scene/office.yaml\n' "$assets"
