"""Fuse registered RGB-D observations into a colored TSDF mesh."""

import argparse
import json
from pathlib import Path

import numpy as np
import open3d as o3d
from PIL import Image
from scipy.spatial.transform import Rotation


def timestamp_key(seconds):
    # RTAB-Map's pose export uses rounded timestamps. Match within millisecond precision.
    return round(seconds * 1000)


def camera_to_world(row):
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_quat(row[4:8]).as_matrix()
    pose[:3, 3] = row[1:4]
    return pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('poses', type=Path, help='TUM-format optical camera poses')
    parser.add_argument('output', type=Path)
    parser.add_argument('--voxel', type=float, default=0.025)
    parser.add_argument('--stride', type=int, default=1)
    args = parser.parse_args()
    if args.stride < 1 or not np.isfinite(args.voxel) or args.voxel <= 0:
        parser.error('Stride and voxel size must be positive')

    calibration = json.loads((args.dataset / 'camera.json').read_text())
    intrinsic = o3d.core.Tensor(np.asarray(calibration['k']).reshape(3, 3), o3d.core.float64)
    depth_scale = float(calibration['depth_scale'])
    rows = np.loadtxt(args.poses, ndmin=2)
    if not len(rows) or rows.shape[1] != 8 or not np.isfinite(rows).all():
        raise ValueError('Expected TUM-format optical camera poses with eight finite columns')
    poses = {timestamp_key(row[0]): camera_to_world(row) for row in rows}
    frames = sorted((args.dataset / 'rgb_sync').glob('*.png'))
    registered = [(frame, poses[key]) for frame in frames
                  if (key := timestamp_key(float(frame.stem))) in poses]

    device = o3d.core.Device('CUDA:0' if o3d.core.cuda.is_available() else 'CPU:0')
    grid = o3d.t.geometry.VoxelBlockGrid(
        ('tsdf', 'weight', 'color'), (o3d.core.float32,) * 3, ((1,), (1,), (3,)),
        voxel_size=args.voxel, block_resolution=16, block_count=24000, device=device,
    )
    maximum_depth = 5.6
    truncation = 4.0
    count = 0
    for frame, pose in registered[::args.stride]:
        with Image.open(frame) as image:
            rgb = np.array(image.convert('RGB'))
        with Image.open(args.dataset / 'depth_sync' / frame.name) as image:
            depth = np.array(image, dtype=np.uint16)
        depth[(depth < 0.28 * depth_scale) | (depth > maximum_depth * depth_scale)] = 0
        color_image = o3d.t.geometry.Image(o3d.core.Tensor(rgb, device=device))
        depth_image = o3d.t.geometry.Image(o3d.core.Tensor(depth, device=device))
        extrinsic = o3d.core.Tensor(np.linalg.inv(pose), o3d.core.float64)
        blocks = grid.compute_unique_block_coordinates(
            depth_image, intrinsic, extrinsic, depth_scale, maximum_depth, truncation,
        )
        if len(blocks):
            grid.integrate(blocks, depth_image, color_image, intrinsic, extrinsic,
                           depth_scale, maximum_depth, truncation)
            count += 1
            if count % 200 == 0:
                print(f'Integrated {count} frames on {device}', flush=True)
    if not count:
        raise RuntimeError('No registered RGB-D frames could be fused')

    mesh = grid.extract_triangle_mesh(weight_threshold=3).to_legacy()
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    if not len(mesh.triangles) or not o3d.io.write_triangle_mesh(str(args.output), mesh):
        raise RuntimeError('Could not write a nonempty mesh')
    print(f'{count} frames · {len(mesh.vertices)} vertices · {len(mesh.triangles)} faces')
    print(args.output)


if __name__ == '__main__':
    main()
