#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os
import sys
import numpy as np

class TUMPublisher(Node):
    def __init__(self):
        super().__init__('tum_publisher')
        
        self.declare_parameter('dataset_path', '')
        self.declare_parameter('mode', 'mono') # 'mono', 'rgbd', 'stereo' (stereo not fully impl for files yet)

        self.dataset_path = self.get_parameter('dataset_path').get_parameter_value().string_value
        self.mode = self.get_parameter('mode').get_parameter_value().string_value
        
        if not self.dataset_path:
            self.get_logger().error("No dataset_path provided!")
            sys.exit(1)
            
        self.bridge = CvBridge()
        
        # Initialize Publishers
        if self.mode == 'rgbd':
            # RGB-D Mode: Publish synchronised RGB and Depth
            self.rgb_pub = self.create_publisher(Image, '/camera/rgb', 10)
            self.depth_pub = self.create_publisher(Image, '/camera/depth', 10)
            self.get_logger().info("Publishing to /camera/rgb and /camera/depth")
        else:
            # Mono Mode
            self.rgb_pub = self.create_publisher(Image, '/camera', 10)
            self.get_logger().info("Publishing to /camera")

        self.rgb_file = os.path.join(self.dataset_path, "rgb.txt")
        self.depth_file = os.path.join(self.dataset_path, "depth.txt")
        
        self.data_pairs = [] # List of (timestamp, rgb_file, depth_file)
        self.load_data()
        
        self.get_logger().info(f"Loaded {len(self.data_pairs)} frames in {self.mode} mode from {self.dataset_path}")
        
        if self.data_pairs:
            self.timer = self.create_timer(1.0/30.0, self.publish_frame) # Approx 30 FPS
            self.current_idx = 0
        else:
            self.get_logger().error(f"No images found for mode {self.mode}. Check your dataset path.")

    def load_data(self):
        rgb_list = self.read_file_list(self.rgb_file)
        
        if self.mode == 'rgbd':
            depth_list = self.read_file_list(self.depth_file)
            self.associate_data(rgb_list, depth_list)
        else:
            # In Mono mode, we just need the RGB images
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
        
        # Create Timestamp
        # Use ROS Time 'now' to ensure smooth playback in Rviz without setting /use_sim_time everywhere
        msg_stamp = self.get_clock().now().to_msg() 

        # 1. Publish RGB
        rgb_path = os.path.join(self.dataset_path, f_rgb)
        if os.path.exists(rgb_path):
            cv_img = cv2.imread(rgb_path)
            if cv_img is not None:
                msg = self.bridge.cv2_to_imgmsg(cv_img, encoding="bgr8")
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
        
        self.current_idx += 1

def main(args=None):
    rclpy.init(args=args)
    node = TUMPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
