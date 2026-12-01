"""Replay the saved RGB-D pairs with the installed ORB-SLAM3 package."""
import json
import shutil
import subprocess
import sys
import tarfile
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def main(dataset, output):
    share = Path(subprocess.check_output(['ros2', 'pkg', 'prefix', '--share', 'orbslam3'], text=True).strip())
    vocabulary = share / 'vocabulary' / 'ORBvoc.txt'
    if not vocabulary.is_file():
        with tarfile.open(vocabulary.with_suffix('.txt.tar.gz')) as archive:
            vocabulary = output / 'ORBvoc.txt'
            with archive.extractfile('ORBvoc.txt') as source, vocabulary.open('wb') as target:
                shutil.copyfileobj(source, target)
    calibration = json.loads((dataset / 'camera.json').read_text())
    fx, _, cx, _, fy, cy, *_ = calibration['k']
    settings = (share / 'config' / 'rgb-d' / 'RealSense_D435i.yaml').read_text()
    values = {'Camera1.fx': float(fx), 'Camera1.fy': float(fy), 'Camera1.cx': float(cx),
              'Camera1.cy': float(cy), 'Camera.width': int(calibration['width']),
              'Camera.height': int(calibration['height']), 'Camera.RGB': 0,
              'Stereo.b': 0.05,
              'RGBD.DepthMapFactor': float(calibration['depth_scale'])}
    config = output / 'orb-camera.yaml'
    settings_lines = []
    for line in settings.splitlines():
        key = line.split(':', 1)[0]
        settings_lines.append(f'{key}: {values[key]}' if key in values else line)
    config.write_text('\n'.join(settings_lines) + '\n')
    trajectory = output / 'orb-ns.txt'
    subprocess.run(['ros2', 'run', 'orbslam3', 'rgbd_replay', str(dataset),
                    str(vocabulary), str(config), str(trajectory)], check=True)
    rows = np.loadtxt(trajectory, ndmin=2)
    first_frame = min((dataset / 'rgb_sync').glob('*.png'))
    rows[:, 0] = rows[:, 0] * 1e-9 + float(first_frame.stem)

    # Orient the ORB reconstruction for the same Z-up viewer as RTAB-Map.
    # Use the first shared camera pose when available, with no change of scale.
    rotation = Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    translation = np.zeros(3)
    for path in (output / 'handheld_camera_poses.txt', output / 'rtab_camera_poses.txt'):
        if not path.is_file() or not path.stat().st_size:
            continue
        by_stamp = {round(row[0] * 1000): row for row in np.loadtxt(path, ndmin=2)}
        match = next(((row, by_stamp[key]) for row in rows
                      if (key := round(row[0] * 1000)) in by_stamp), None)
        if match:
            orb, reference = match
            rotation = Rotation.from_quat(reference[4:]) * Rotation.from_quat(orb[4:]).inv()
            translation = reference[1:4] - rotation.apply(orb[1:4])
            break
    rows[:, 1:4] = rotation.apply(rows[:, 1:4]) + translation
    rows[:, 4:] = (rotation * Rotation.from_quat(rows[:, 4:])).as_quat()
    np.savetxt(output / 'orb-camera-poses.txt', rows, fmt='%.9f')


if __name__ == '__main__':
    main(Path(sys.argv[1]), Path(sys.argv[2]))
