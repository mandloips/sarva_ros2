#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from scipy.spatial.transform import Rotation as R
import numpy as np

class PoseNoiseFilter(Node):
    def __init__(self):
        super().__init__('pose_noise_filter')

        # --- CONFIGURATION ---
        # RMS = Standard Deviation (sigma)
        self.declare_parameter('rms_pos', 0.1)  # 5cm RMS
        self.declare_parameter('rms_rot', 0.03)  # ~0.5 deg RMS (in radians)
        
        self.rms_pos = self.get_parameter('rms_pos').value
        self.rms_rot = self.get_parameter('rms_rot').value

        # Subscriber: Listen to the clean data
        self.subscription = self.create_subscription(
            PoseArray,
            '/emts/trackers_pose',
            self.listener_callback,
            10)

        # Publisher: Send out the noisy data
        self.publisher = self.create_publisher(
            PoseArray, 
            '/emts/trackers_pose_noisy', 
            10)

        self.get_logger().info(f"Noise Filter Node started. RMS Pos: {self.rms_pos}m, RMS Rot: {self.rms_rot}rad")

    def listener_callback(self, msg):
        noisy_msg = PoseArray()
        noisy_msg.header = msg.header  # Keep original timestamp and frame

        for pose in msg.poses:
            # 1. Add Position Noise
            # Each axis gets independent Gaussian noise with std_dev = RMS
            pose.position.x += np.random.normal(0, self.rms_pos)
            pose.position.y += np.random.normal(0, self.rms_pos)
            pose.position.z += np.random.normal(0, self.rms_pos)

            # 2. Add Orientation Noise
            # Generate a random small rotation vector where magnitude ~ RMS_ROT
            noise_vec = np.random.normal(0, self.rms_rot, 3)
            noise_rotation = R.from_rotvec(noise_vec)
            
            # Current orientation as quaternion
            current_q = [pose.orientation.x, pose.orientation.y, 
                         pose.orientation.z, pose.orientation.w]
            
            # Apply noise (post-multiplication adds noise in the local frame)
            noisy_q = (noise_rotation * R.from_quat(current_q)).as_quat()
            
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = noisy_q
            
            noisy_msg.poses.append(pose)

        self.publisher.publish(noisy_msg)
        self.get_logger().info(f"here 01")

def main(args=None):
    rclpy.init(args=args)
    node = PoseNoiseFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
