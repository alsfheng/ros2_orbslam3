#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"

house="$rgb_map_output/house"
mkdir -p "$house"
house=$(cd -- "$house" && pwd)
if [[ ! -f "$house/aws-assets/worlds/small_house.world" ]]; then
    scratch=$(mktemp -d "$house/.download.XXXXXX")
    trap 'rm -rf -- "$scratch"' EXIT
    git -C "$scratch" init -q
    git -C "$scratch" fetch --depth 1 \
        https://github.com/aws-robotics/aws-robomaker-small-house-world.git \
        ff9631ca6d1db9c1ba656498151464b5ab74aafe
    git -C "$scratch" checkout -q --detach FETCH_HEAD
    mv -Tn -- "$scratch" "$house/aws-assets"
fi
/usr/bin/python3 "$rgb_map_dir/build_house.py" "$house"
