"""Create RTAB-Map's synchronized input folders without modifying the TUM dataset."""

import argparse
from bisect import bisect_left, bisect_right
from pathlib import Path


def frames(file):
    result = {}
    for line in file.read_text().splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            stamp, relative_path = line.split(maxsplit=1)
            result[float(stamp)] = relative_path
    return result


def pair(rgb, depth, tolerance=0.020):
    depth_times = sorted(depth)
    candidates = []
    for stamp in rgb:
        first = bisect_left(depth_times, stamp - tolerance)
        last = bisect_right(depth_times, stamp + tolerance)
        candidates.extend((abs(stamp - other), stamp, other) for other in depth_times[first:last])
    used_rgb, used_depth = set(), set()
    for _, rgb_stamp, depth_stamp in sorted(candidates):
        if rgb_stamp in used_rgb or depth_stamp in used_depth:
            continue
        used_rgb.add(rgb_stamp)
        used_depth.add(depth_stamp)
        yield rgb[rgb_stamp], depth[depth_stamp]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    dataset = args.dataset.resolve()
    rgb = frames(dataset / "rgb.txt")
    depth = frames(dataset / "depth.txt")
    pairs = list(pair(rgb, depth))
    if not pairs:
        parser.error("No RGB and depth frame timestamps could be paired")
    for kind in ("rgb_sync", "depth_sync"):
        (args.output / kind).mkdir(parents=True)
    for color, distance in pairs:
        # Identical destination names keep each pair aligned when both streams
        # are read in filename order. The name retains the RGB timestamp.
        name = Path(color).name
        for kind, source in (("rgb_sync", color), ("depth_sync", distance)):
            path = dataset / source
            if not path.is_file():
                raise FileNotFoundError(path)
            (args.output / kind / name).symlink_to(path)
    groundtruth = dataset / "groundtruth.txt"
    if groundtruth.is_file():
        (args.output / groundtruth.name).symlink_to(groundtruth)
    print(f"Paired {len(pairs)} RGB and depth frames within 20 ms.")


if __name__ == "__main__":
    main()
