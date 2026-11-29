"""Project RGB-D frames and optionally fuse recent observations in wheel odometry."""

from collections import deque
import numpy as np
import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


def cloud_message(header, points):
    return PointCloud2(
        header=header, height=1, width=len(points), is_dense=True,
        point_step=16, row_step=16 * len(points), data=points.tobytes(),
        fields=[
            PointField(name=name, offset=4 * index, datatype=datatype, count=1)
            for index, (name, datatype) in enumerate(zip(
                points.dtype.names, [PointField.FLOAT32] * 3 + [PointField.UINT32]
            ))
        ],
    )


class RollingCloud:
    def __init__(self, node):
        self.buffer = Buffer(node=node)
        self.listener = TransformListener(self.buffer, node)
        self.frames = deque(maxlen=18)
        self.pending = None
        self.last_stamp = None
        self.publisher = node.create_publisher(
            PointCloud2, "/office_sim/d435i/rolling_cloud", qos_profile_sensor_data
        )
        self.timer = node.create_timer(0.05, self.update)

    def update(self):
        if self.pending is None:
            return
        header, points = self.pending
        stamp = Time.from_msg(header.stamp)
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.frames.clear()
            self.last_stamp = None
        if self.last_stamp is not None and (stamp - self.last_stamp).nanoseconds < 160_000_000:
            return
        try:
            tf = self.buffer.lookup_transform("office_odom", header.frame_id, stamp).transform
        except TransformException:
            return
        self.pending = None
        self.last_stamp = stamp
        points = points[::3].copy()
        xyz = np.column_stack([points[name] for name in ("x", "y", "z")])
        q = np.array([tf.rotation.x, tf.rotation.y, tf.rotation.z])
        t = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        cross = 2 * np.cross(q, xyz)
        xyz += tf.rotation.w * cross + np.cross(q, cross) + t
        points["x"], points["y"], points["z"] = xyz.T
        self.frames.append((stamp, points))
        while (stamp - self.frames[0][0]).nanoseconds > 3_000_000_000:
            self.frames.popleft()
        # Keep the newest color in each 2.5 cm voxel over the rolling window.
        combined = np.concatenate([frame for _, frame in reversed(self.frames)])
        if len(combined):
            coords = np.column_stack([combined[name] for name in ("x", "y", "z")])
            cells = np.floor(coords / 0.025).astype(int)
            cells -= cells.min(axis=0)
            keys = np.ravel_multi_index(cells.T, tuple(cells.max(axis=0) + 1))
            _, newest = np.unique(keys, return_index=True)
            combined = combined[newest]
        self.publisher.publish(cloud_message(Header(stamp=header.stamp, frame_id="office_odom"), combined))


class FrontView(Node):
    def __init__(self):
        super().__init__("office_front_view")
        camera = "/office_sim/d435i"
        rolling = self.declare_parameter("rolling", False).value
        self.rolling = RollingCloud(self) if rolling else None
        self.calibration = None
        self.info = self.create_subscription(
            CameraInfo, f"{camera}/camera_info", self.update_calibration, qos_profile_sensor_data
        )
        self.cloud = self.create_publisher(PointCloud2, f"{camera}/front_cloud", qos_profile_sensor_data)
        self.rgb = Subscriber(self, Image, f"{camera}/image", qos_profile=qos_profile_sensor_data)
        self.depth = Subscriber(self, Image, f"{camera}/depth_image", qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([self.rgb, self.depth], 6, 0.015)
        self.sync.registerCallback(self.project)

    def update_calibration(self, info):
        self.calibration = info

    def project(self, rgb, depth):
        info = self.calibration
        if info is None or info.k[0] <= 0 or info.k[4] <= 0:
            return
        if depth.encoding != "32FC1" or rgb.encoding not in ("rgb8", "bgr8"):
            return
        if (rgb.width, rgb.height) != (depth.width, depth.height) or (
            info.width, info.height
        ) != (depth.width, depth.height):
            return
        stride = 2
        shape = depth.height, depth.width
        dtype = ">f4" if depth.is_bigendian else "<f4"
        z = np.ndarray(shape, dtype=dtype, buffer=depth.data, strides=(depth.step, 4))[::stride, ::stride]
        pixels = np.ndarray((*shape, 3), dtype=np.uint8, buffer=rgb.data,
                            strides=(rgb.step, 3, 1))[::stride, ::stride]
        rows, cols = np.nonzero(np.isfinite(z) & (z > 0.25) & (z < 6.0))
        distance = z[rows, cols]
        color = pixels[rows, cols].astype(np.uint32)
        if rgb.encoding == "bgr8":
            color = color[:, ::-1]
        points = np.empty(len(rows), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
        points["x"] = (cols * stride - info.k[2]) * distance / info.k[0]
        points["y"] = (rows * stride - info.k[5]) * distance / info.k[4]
        points["z"] = distance
        points["rgb"] = (color[:, 0] << 16) | (color[:, 1] << 8) | color[:, 2]
        if self.cloud.get_subscription_count():
            self.cloud.publish(cloud_message(depth.header, points))
        if self.rolling is not None:
            self.rolling.pending = depth.header, points


def main():
    rclpy.init()
    node = FrontView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
