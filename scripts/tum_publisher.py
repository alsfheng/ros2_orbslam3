#!/usr/bin/env python3
# --- numpy/cv2 ABI guard -------------------------------------------------
# Ubuntu's python3-opencv and ROS 2's cv_bridge are compiled against apt's
# numpy 1.x. A pip "--user" numpy 2.x in ~/.local shadows that and makes
# `import cv2` die with "numpy.core.multiarray failed to import".
# This node needs nothing from user-site (rclpy, cv_bridge, cv2 and numpy all
# ship system-wide), so drop user-site from sys.path *before* importing them.
# Applied here rather than in the launch file so every entry point behaves the
# same: ros2 launch, `ros2 run orbslam3 tum_publisher.py`, and direct exec.
import sys as _sys
if not _sys.flags.no_user_site:
    import site as _site
    try:
        _usp = _site.getusersitepackages()
        _paths = [_usp] if isinstance(_usp, str) else list(_usp)
    except Exception:
        _paths = []
    for _p in _paths:
        while _p in _sys.path:
            _sys.path.remove(_p)
# -------------------------------------------------------------------------

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os
import sys
import numpy as np
import urllib.request
import tarfile
import time

class TUMPublisher(Node):
    def __init__(self):
        super().__init__('tum_publisher')
        
        self.declare_parameter('dataset_path', '')
        self.declare_parameter('mode', 'mono') # 'mono', 'rgbd', 'stereo' (stereo not fully impl for files yet)
        self.declare_parameter('playback_rate', 0.5)

        self.dataset_path = self.get_parameter('dataset_path').get_parameter_value().string_value
        self.mode = self.get_parameter('mode').get_parameter_value().string_value
        self.playback_rate = self.get_parameter('playback_rate').get_parameter_value().double_value

        if self.playback_rate <= 0.0:
            self.get_logger().warn("playback_rate must be > 0. Falling back to 0.5")
            self.playback_rate = 0.5
        
        if not self.dataset_path:
            self.get_logger().error("No dataset_path provided!")
            sys.exit(1)
            
        # Try to find the dataset folder in both install and source directories
        src_dataset_path = os.path.join(os.getcwd(), 'src', 'ORB_SLAM3_ROS2', 'datasets', 'tum_rgbd', os.path.basename(self.dataset_path))
        
        if os.path.exists(os.path.join(self.dataset_path, 'rgb')):
            self.get_logger().info(f"Using dataset from: {self.dataset_path}")
        elif os.path.exists(os.path.join(src_dataset_path, 'rgb')):
            self.dataset_path = src_dataset_path
            self.get_logger().info(f"Using dataset from source directory: {self.dataset_path}")
        else:
            if not os.path.exists(self.dataset_path):
                self.get_logger().warn(f"Dataset not found at {self.dataset_path}. Attempting to download...")
                self.download_dataset()
            
            if not os.path.exists(os.path.join(self.dataset_path, 'rgb')):
                self.get_logger().error(f"Dataset folder structure is incorrect at {self.dataset_path}. Expected 'rgb' folder.")
                sys.exit(1)
        
        self.bridge = CvBridge()
        
        # Validate dataset directory structure
        required_folders = ['rgb', 'depth'] if self.mode == 'rgbd' else ['rgb']
        for folder in required_folders:
            folder_path = os.path.join(self.dataset_path, folder)
            if not os.path.exists(folder_path):
                self.get_logger().error(f"Required folder '{folder}' not found in dataset path: {self.dataset_path}")
                sys.exit(1)

        # Initialize Publishers — use RELIABLE QoS to match subscriber and
        # prevent silent frame drops in the middleware.
        # RELIABLE only guarantees delivery of samples still held in the writer's
        # history. With KEEP_LAST depth=2 the writer evicts unacknowledged samples
        # as soon as a third is published, silently dropping exactly the frames
        # this QoS is meant to protect. Keep enough depth to cover subscriber
        # scheduling jitter.
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=100
        )
        if self.mode == 'rgbd':
            # RGB-D Mode: Publish synchronised RGB and Depth
            self.rgb_pub = self.create_publisher(Image, '/camera/rgb', qos)
            self.depth_pub = self.create_publisher(Image, '/camera/depth', qos)
            self.get_logger().info("Publishing to /camera/rgb and /camera/depth")
        else:
            # Mono Mode
            self.rgb_pub = self.create_publisher(Image, '/camera', qos)
            self.get_logger().info("Publishing to /camera")

        self.rgb_file = os.path.join(self.dataset_path, "rgb.txt")
        self.depth_file = os.path.join(self.dataset_path, "depth.txt")
        
        self.data_pairs = [] # List of (timestamp, rgb_file, depth_file)
        self.load_data()
        
        self.get_logger().info(f"Loaded {len(self.data_pairs)} frames in {self.mode} mode from {self.dataset_path}")
        self.get_logger().info(f"Playback rate: {self.playback_rate:.2f}x")
        
        if self.data_pairs:
            # Wait for SLAM node to finish loading vocabulary before publishing.
            # ORB_SLAM3 vocabulary loading takes several seconds; frames sent
            # before it is ready would pile up and be dropped, creating gaps
            # that cause tracking failures and map resets.
            self.declare_parameter('startup_delay', 8.0)
            startup_delay = self.get_parameter('startup_delay').get_parameter_value().double_value
            self.get_logger().info(f"Waiting {startup_delay:.1f}s for SLAM vocabulary to load...")
            self._startup_timer = self.create_timer(startup_delay, self._start_publishing)
            self.current_idx = 0
            self._last_wall_pub_time = None
            self._last_data_pub_time = None
        else:
            self.get_logger().error(f"No images found for mode {self.mode}. Check your dataset path.")

    def _start_publishing(self):
        """Called once after startup delay. Starts the actual frame publishing timer."""
        self._startup_timer.cancel()
        self.get_logger().info("Starting dataset playback...")
        self.timer = self.create_timer(0.001, self.publish_frame)

    def load_data(self):
        rgb_list = self.read_file_list(self.rgb_file)

        if self.mode == 'rgbd':
            depth_list = self.read_file_list(self.depth_file)
            if not rgb_list or not depth_list:
                self.get_logger().warn("rgb.txt or depth.txt not found. Attempting to generate dynamically.")
                self.generate_file_list('rgb')
                self.generate_file_list('depth')
                rgb_list = self.read_file_list(self.rgb_file)
                depth_list = self.read_file_list(self.depth_file)
            self.associate_data(rgb_list, depth_list)
        else:
            # In Mono mode, we just need the RGB images
            if not rgb_list:
                self.get_logger().warn("rgb.txt not found. Attempting to generate dynamically.")
                self.generate_file_list('rgb')
                rgb_list = self.read_file_list(self.rgb_file)
            self.data_pairs = [(t, f, None) for t, f in rgb_list]

        # Fallback if text files don't exist
        if not self.data_pairs and self.mode == 'mono': 
             self.load_from_folder_mono()

    def read_file_list(self, filename):
        file_list = []
        if os.path.exists(filename):
            with open(filename, 'r') as f:
                for line in f:
                    if line.startswith('#') or not line.strip():
                        continue
                    parts = line.split()
                    if len(parts) >= 2:
                        timestamp = float(parts[0])
                        fname = parts[1]
                        file_list.append((timestamp, fname))
        return file_list

    def associate_data(self, rgb_list, depth_list):
        """ Synchronize RGB and Depth based on timestamps """
        self.data_pairs = []
        depth_dict = {t: f for t, f in depth_list}
        depth_timestamps = np.array(sorted(depth_dict.keys()))
        
        for t_rgb, f_rgb in rgb_list:
            # Find nearest depth timestamp
            idx = np.searchsorted(depth_timestamps, t_rgb)
            
            candidates = []
            if idx < len(depth_timestamps):
                candidates.append(depth_timestamps[idx])
            if idx > 0:
                candidates.append(depth_timestamps[idx-1])
            
            if not candidates:
                continue
                
            best_t_depth = min(candidates, key=lambda t: abs(t - t_rgb))
            
            # Max time difference 0.02s (20ms)
            if abs(best_t_depth - t_rgb) < 0.02: 
                self.data_pairs.append((t_rgb, f_rgb, depth_dict[best_t_depth]))

    def generate_file_list(self, folder_name):
        folder_path = os.path.join(self.dataset_path, folder_name)
        file_list_path = os.path.join(self.dataset_path, f"{folder_name}.txt")
        if os.path.exists(folder_path):
            with open(file_list_path, 'w') as f:
                for file_name in sorted(os.listdir(folder_path)):
                    if file_name.endswith('.png') or file_name.endswith('.jpg'):
                        timestamp = os.path.splitext(file_name)[0]  # Use filename as timestamp
                        f.write(f"{timestamp} {folder_name}/{file_name}\n")
            self.get_logger().info(f"Generated {folder_name}.txt dynamically.")
        else:
            self.get_logger().error(f"Folder {folder_name} does not exist in dataset path.")

    def load_from_folder_mono(self):
        image_folder = os.path.join(self.dataset_path, "rgb")
        if os.path.exists(image_folder):
             files = sorted([f for f in os.listdir(image_folder) if f.endswith('.png')])
             for f in files:
                 self.data_pairs.append((0.0, f"rgb/{f}", None))

    def publish_frame(self):
        if self.current_idx >= len(self.data_pairs):
            self.get_logger().info("Finished publishing dataset")
            self.timer.cancel()
            return
            
        t_rgb, f_rgb, f_depth = self.data_pairs[self.current_idx]

        now_wall = time.monotonic()
        if self._last_wall_pub_time is not None and self._last_data_pub_time is not None:
            data_dt = t_rgb - self._last_data_pub_time
            if data_dt < 0.0:
                data_dt = 0.0
            target_dt = data_dt / self.playback_rate
            if (now_wall - self._last_wall_pub_time) < target_dt:
                return
        
        # Create Timestamp
        # Use the original dataset timestamp to ensure ORB_SLAM3 works correctly
        msg_stamp = rclpy.time.Time(seconds=t_rgb).to_msg()

        # 1. Publish RGB
        rgb_path = os.path.join(self.dataset_path, f_rgb)
        if os.path.exists(rgb_path):
            cv_img = cv2.imread(rgb_path)
            if cv_img is not None:
                cv_img_rgb = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
                msg = self.bridge.cv2_to_imgmsg(cv_img_rgb, encoding="rgb8")
                msg.header.stamp = msg_stamp
                msg.header.frame_id = "camera_optical_frame"
                self.rgb_pub.publish(msg)

        # 2. Publish Depth (if RGB-D)
        if self.mode == 'rgbd' and f_depth:
            depth_path = os.path.join(self.dataset_path, f_depth)
            if os.path.exists(depth_path):
                # Load as 16-bit unsigned (millimeters usually in TUM)
                cv_depth = cv2.imread(depth_path, cv2.IMREAD_UNCHANGED)
                if cv_depth is not None:
                    msg_d = self.bridge.cv2_to_imgmsg(cv_depth, encoding="mono16")
                    msg_d.header.stamp = msg_stamp # Must match RGB timestamp for sync
                    msg_d.header.frame_id = "camera_optical_frame"
                    self.depth_pub.publish(msg_d)

        # Always update timing after publishing a frame (all modes)
        self._last_wall_pub_time = now_wall
        self._last_data_pub_time = t_rgb
        
        self.current_idx += 1

    def download_dataset(self):
        import urllib.request
        import tarfile

        dataset_url = "https://vision.in.tum.de/rgbd/dataset/freiburg3/rgbd_dataset_freiburg3_long_office_household.tgz"
        dataset_tar = os.path.join(os.path.dirname(self.dataset_path), "rgbd_dataset_freiburg3_long_office_household.tgz")

        os.makedirs(os.path.dirname(self.dataset_path), exist_ok=True)
        try:
            self.get_logger().info(f"Downloading dataset from {dataset_url}...")
            urllib.request.urlretrieve(dataset_url, dataset_tar)

            self.get_logger().info("Extracting dataset...")
            with tarfile.open(dataset_tar, "r:gz") as tar:
                tar.extractall(path=os.path.dirname(self.dataset_path))

            os.remove(dataset_tar)
            self.get_logger().info("Dataset downloaded and extracted successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to download or extract dataset: {e}")
            sys.exit(1)

def main(args=None):
    rclpy.init(args=args)
    node = TUMPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
