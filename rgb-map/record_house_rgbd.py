"""Drive the simulated Diffbot on a survey and save calibrated RGB-D pairs."""

import argparse
import heapq
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import CameraInfo, Image


# Stops look into recesses from drivable floor. The final stop closes the loop.
STOPS = (
    (3.5, 1.0, 1), (4.7, 4.1, 1), (0.1, 3.3, 1), (-0.8, 2.0, 0),
    (-4.0, 0.1, 1), (-7.8, 0.1, 1), (-8.0, -4.8, 1), (-4.1, -4.6, 1),
    (-1.0, -3.9, 1), (2.5, -4.2, 0), (5.9, -3.8, 1), (8.1, -1.7, 1),
    (6.5, 0.0, 0), (4.6, -1.2, 1), (3.5, 1.0, 0),
)


class SurveyMap:
    """Use the shipped floor plan only to drive the simulator during capture."""

    def __init__(self, config):
        data = yaml.safe_load(config.read_text())
        image = cv2.imread(str(config.parent / data['image']), cv2.IMREAD_GRAYSCALE)
        self.resolution = data['resolution']
        self.origin = np.asarray(data['origin'][:2])
        self.clearance = distance_transform_edt(image[::-1] > 250) * self.resolution
        self.cells = np.argwhere(self.clearance >= 0.48)

    def cell(self, xy):
        return np.rint((np.asarray(xy)[::-1] - self.origin[::-1]) / self.resolution).astype(int)

    def world(self, cell):
        return np.asarray(cell)[::-1] * self.resolution + self.origin

    def plan(self, start, goal):
        def nearest(xy):
            cell = self.cell(xy)
            return tuple(self.cells[np.argmin(np.sum((self.cells - cell) ** 2, axis=1))])

        src, dst = nearest(start), nearest(goal)
        queue = [(0.0, src)]
        costs = {src: 0.0}
        parent = {src: None}
        offsets = ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1))
        drivable = self.clearance >= 0.46

        def clear(a, b):
            samples = np.rint(np.linspace(a, b, max(2, math.ceil(math.dist(a, b)) * 2))).astype(int)
            return np.min(self.clearance[samples[:, 0], samples[:, 1]]) >= 0.46

        while queue:
            priority, cell = heapq.heappop(queue)
            if cell != src and priority > costs[cell] + math.dist(cell, dst):
                continue
            if cell == dst:
                break
            for di, dj in offsets:
                nxt = cell[0] + di, cell[1] + dj
                if not drivable[nxt] or not drivable[cell[0] + di, cell[1]] or not drivable[cell[0], cell[1] + dj]:
                    continue
                clearance_penalty = 1 + 0.35 / self.clearance[nxt] ** 2
                cost = costs[cell] + math.hypot(di, dj) * clearance_penalty
                if cost < costs.get(nxt, math.inf):
                    costs[nxt] = cost
                    parent[nxt] = cell
                    heapq.heappush(queue, (cost + math.dist(nxt, dst), nxt))
        if dst not in parent:
            target = self.cell(goal)
            dst = min(parent, key=lambda cell: math.dist(cell, target))
        path = [dst]
        while parent[path[-1]] is not None:
            path.append(parent[path[-1]])
        path.reverse()
        waypoints = []
        index = 0
        while index < len(path) - 1:
            candidate = min(index + 60, len(path) - 1)
            while not clear(path[index], path[candidate]):
                candidate -= 1
            waypoints.append(self.world(path[candidate]))
            index = candidate
        return waypoints or [self.world(dst)]


class Survey(Node):
    def __init__(self, output):
        super().__init__('diffbot_rgbd_survey')
        self.output = output
        self.output.mkdir(parents=True)
        for folder in ('rgb_sync', 'depth_sync'):
            (output / folder).mkdir()
        self.camera_info = None
        self.last_stamp = -1
        self.count = 0
        self.recording = False
        self.bridge = CvBridge()
        self.pose = None
        self.sim_time = 0.0
        self.commands = self.create_publisher(Twist, '/office_sim/cmd_vel', 10)
        self.create_subscription(Odometry, '/office_sim/ground_truth', self.on_pose, qos_profile_sensor_data)
        camera = '/office_sim/d435i'
        self.create_subscription(CameraInfo, f'{camera}/camera_info', self.on_info, qos_profile_sensor_data)
        rgb = Subscriber(self, Image, f'{camera}/image', qos_profile=qos_profile_sensor_data)
        depth = Subscriber(self, Image, f'{camera}/depth_image', qos_profile=qos_profile_sensor_data)
        self.sync = TimeSynchronizer([rgb, depth], 15)
        self.sync.registerCallback(self.on_pair)

    def on_info(self, info):
        if self.camera_info is None:
            self.camera_info = dict(width=info.width, height=info.height, k=list(info.k), depth_scale=1000)
            (self.output / 'camera.json').write_text(json.dumps(self.camera_info, indent=2) + '\n')

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z)))
        self.sim_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_pair(self, color, depth):
        stamp = color.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        if self.camera_info is None or ns <= self.last_stamp:
            return
        self.last_stamp = ns
        if not self.recording:
            return
        rgb = self.bridge.imgmsg_to_cv2(color, 'bgr8')
        meters = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
        if depth.encoding != '32FC1' or rgb.shape[:2] != meters.shape:
            raise ValueError('Expected aligned RGB and 32FC1 depth in meters')
        valid = np.isfinite(meters) & (meters > 0) & (meters < 65.535)
        mm = np.where(valid, np.rint(meters * 1000), 0).astype(np.uint16)
        name = f'{stamp.sec:06}.{stamp.nanosec:09}.png'
        for folder, frame in (('rgb_sync', rgb), ('depth_sync', mm)):
            if not cv2.imwrite(str(self.output / folder / name), frame, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                raise OSError(f'Could not save {folder}/{name}')
        self.count += 1

    def twist(self, linear=0.0, yaw=0.0):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(linear), float(yaw)
        self.commands.publish(msg)

    def move(self, xy):
        last_progress = self.sim_time
        best = math.inf
        watchdog = time.monotonic() + 60
        while time.monotonic() < watchdog:
            rclpy.spin_once(self, timeout_sec=0.05)
            x, y, yaw = self.pose
            d = math.dist((x, y), xy)
            if d < 0.17:
                self.twist()
                return
            if d < best - 0.06:
                best, last_progress = d, self.sim_time
            if self.sim_time - last_progress > 10:
                break
            angle = math.remainder(math.atan2(xy[1]-y, xy[0]-x) - yaw, math.tau)
            self.twist(min(0.36, 1.05*d) * max(0.0, math.cos(angle)) if abs(angle) < 0.50 else 0.0,
                       np.clip(1.8*angle, -0.62, 0.62))
        self.twist()
        raise RuntimeError(f'Blocked approaching {tuple(xy.round(2))} from {tuple(np.round(self.pose[:2], 2))}')

    def turn(self, angle):
        total = 0.0
        previous = self.pose[2]
        deadline = time.monotonic() + 30
        while total < angle and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            yaw = self.pose[2]
            total += math.remainder(yaw - previous, math.tau)
            previous = yaw
            self.twist(yaw=0.63)
        self.twist()
        if total < angle:
            raise RuntimeError('Diffbot could not turn at survey stop')

    def run(self, floor_plan, stops):
        deadline = time.monotonic() + 35
        while self.pose is None or self.last_stamp < 0:
            if time.monotonic() > deadline:
                raise RuntimeError('No synchronized camera frames and simulator drive pose')
            rclpy.spin_once(self, timeout_sec=0.1)
        self.recording = True
        results = []
        for x, y, panorama in stops:
            waypoints = floor_plan.plan(self.pose[:2], (x, y))
            try:
                for waypoint in waypoints:
                    self.move(waypoint)
                if panorama:
                    self.turn(math.tau)
                status = 'reached'
            except RuntimeError as error:
                status = str(error)
            report = dict(goal=[x, y], viewpoint=waypoints[-1].tolist(), actual=list(self.pose[:2]),
                          status=status, frame=self.count)
            print(json.dumps(report), flush=True)
            results.append(report)
            (self.output.parent / 'survey-route.json').write_text(json.dumps(results, indent=2) + '\n')
        print(f'Saved {self.count} synchronized RGB-D pairs to {self.output}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('floor_plan', type=Path)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Survey(args.output)
    try:
        node.run(SurveyMap(args.floor_plan), STOPS)
    finally:
        node.twist()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
