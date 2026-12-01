"""Record aligned RealSense color and depth for the offline handheld mapper."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class Recorder(Node):
    def __init__(self, output, camera):
        super().__init__('handheld_rgbd_recorder')
        self.output = output
        output.mkdir(parents=True)
        for folder in ('rgb_sync', 'depth_sync'):
            (output / folder).mkdir()
        self.count = 0
        self.first_stamp = None
        self.last_stamp = -1
        self.calibration = None
        self.rectification = None
        self.bridge = CvBridge()
        camera = camera.rstrip('/')
        self.create_subscription(CameraInfo, f'{camera}/color/camera_info',
                                 self.on_info, qos_profile_sensor_data)
        color = Subscriber(self, Image, f'{camera}/color/image_raw', qos_profile=qos_profile_sensor_data)
        depth = Subscriber(self, Image, f'{camera}/aligned_depth_to_color/image_raw',
                           qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([color, depth], queue_size=30, slop=0.015)
        self.sync.registerCallback(self.on_pair)

    def on_info(self, info):
        if self.calibration is not None:
            return
        size = (info.width, info.height)
        k = np.array(info.k).reshape(3, 3)
        if min(size) < 1 or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
            raise ValueError('Invalid color camera intrinsics')
        if any(info.d):
            if info.distortion_model not in ('plumb_bob', 'rational_polynomial'):
                raise ValueError(f'Unsupported color distortion model: {info.distortion_model}')
            self.rectification = cv2.initUndistortRectifyMap(
                k, np.array(info.d), None, k, size, cv2.CV_32FC1)
        self.calibration = dict(width=info.width, height=info.height, k=list(info.k), depth_scale=1000)
        (self.output / 'camera.json').write_text(json.dumps(self.calibration, indent=2) + '\n')

    def on_pair(self, color, depth):
        stamp = color.header.stamp
        nanoseconds = stamp.sec * 10**9 + stamp.nanosec
        if self.calibration is None or nanoseconds <= self.last_stamp:
            return
        rgb = self.bridge.imgmsg_to_cv2(color, 'bgr8')
        mm = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
        if depth.encoding == '32FC1':
            valid = np.isfinite(mm) & (mm > 0) & (mm < 65.535)
            mm = np.rint(np.where(valid, mm, 0) * 1000).astype(np.uint16)
        elif depth.encoding != '16UC1':
            raise ValueError(f'Unexpected aligned-depth encoding: {depth.encoding}')
        expected = self.calibration['height'], self.calibration['width']
        if rgb.shape[:2] != expected or mm.shape != expected:
            raise ValueError('Color, aligned depth, and color calibration must have the same dimensions')
        if self.rectification is not None:
            rgb = cv2.remap(rgb, *self.rectification, cv2.INTER_LINEAR)
            mm = cv2.remap(mm, *self.rectification, cv2.INTER_NEAREST)
        if self.first_stamp is None:
            self.first_stamp = nanoseconds
        elapsed_seconds, elapsed_ns = divmod(nanoseconds - self.first_stamp, 10**9)
        name = f'{elapsed_seconds:010d}.{elapsed_ns:09d}.png'
        for folder, data in (('rgb_sync', rgb), ('depth_sync', mm)):
            path = self.output / folder / name
            temporary = path.with_suffix('.tmp')
            ok, encoded = cv2.imencode('.png', data, [cv2.IMWRITE_PNG_COMPRESSION, 1])
            if not ok:
                raise OSError(f'Could not save {folder}/{name}')
            temporary.write_bytes(encoded.tobytes())
            temporary.replace(path)
        self.last_stamp = nanoseconds
        self.count += 1
        if self.count == 1 or self.count % 300 == 0:
            print(f'Saved {self.count} synchronized RGB-D pairs', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--camera', default='/camera/camera', help='RealSense topic prefix')
    args = parser.parse_args()
    rclpy.init()
    node = Recorder(args.output, args.camera)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print(f'Saved {node.count} synchronized pairs to {args.output}')
    return 0 if node.count else 1


if __name__ == '__main__':
    raise SystemExit(main())
