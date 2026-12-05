#!/usr/bin/env python3
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray, Pose
from scipy.spatial.transform import Rotation as R

import csv
import os
from ament_index_python.packages import get_package_share_directory

class DataReceiverNode(Node):
    def __init__(self):
        super().__init__('data_receiver_node')

        # Publishers
        self.tracked_poses_pub = self.create_publisher(
            PoseArray,
            '/emts/trackers_pose',
            10
        )

        self.truth_poses_pub = self.create_publisher(
            PoseArray,
            '/emts/truth_pose',
            10
        )

        # File path
        pkg_share = get_package_share_directory('my_robot_controller')
        self.file_path = os.path.join(pkg_share, 'data', 'sstest02.csv')

        if not os.path.exists(self.file_path):
            self.get_logger().error(f"File not found: {self.file_path}")
            return

        # Load CSV
        self.data = []
        with open(self.file_path, 'r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                self.data.append(row)

        self.get_logger().info(f"Loaded {len(self.data)} rows from CSV")

        self.index = 0

        # Timer (adjust playback speed here)
        self.timer = self.create_timer(0.025, self.publish_next)

    def publish_next(self):
        if self.index >= len(self.data):
            self.get_logger().info("Finished publishing all data")
            self.timer.cancel()
            return

        row = self.data[self.index]

        tracked_pose_array = PoseArray()
        tracked_pose_array.header.stamp = self.get_clock().now().to_msg()
        tracked_pose_array.header.frame_id = "map"

        truth_pose_array = PoseArray()
        truth_pose_array.header.stamp = tracked_pose_array.header.stamp
        truth_pose_array.header.frame_id = "map"

        # -------- Sensor 1 (Tracked) --------
        pose1 = Pose()
        # pose1.position.x = float(row['s1_x'])
        # pose1.position.y = float(row['s1_y'])
        # pose1.position.z = float(row['s1_z'])
        pose1.position.x = float(0)
        pose1.position.y = float(0)
        pose1.position.z = float(0)

        q1 = [
            float(row['s1_qx']),
            float(row['s1_qy']),
            float(row['s1_qz']),
            float(row['s1_qw'])
        ]

        q_curve = R.from_quat(q1)
        q_fix = R.from_euler('y', -90, degrees=True)
        q_flip = R.from_euler('z', 180, degrees=True)
        q_ros = q_curve * q_fix

        pose1.orientation.x, pose1.orientation.y, pose1.orientation.z, pose1.orientation.w = q_ros.as_quat()

        tracked_pose_array.poses.append(pose1)

        # -------- Sensor 2 (Truth) --------
        pose2 = Pose()
        pose2.position.x = float(row['s2_x']) - float(row['s1_x'])
        pose2.position.y = float(row['s2_y']) - float(row['s1_y'])
        pose2.position.z = float(row['s2_z']) - float(row['s1_z'])

        q2 = [
            float(row['s2_qx']) * -1,
            float(row['s2_qy']) * -1,
            float(row['s2_qz']) * -1,
            float(row['s2_qw'])
        ]

        # s1_qx_inv = float(row['s1_qx']) * -1
        # s1_qy_inv = float(row['s1_qy']) * -1
        # s1_qz_inv = float(row['s1_qz']) * -1

        # q2 = [
        #     float(row['s1_qx']),
        #     float(row['s1_qy']),
        #     float(row['s1_qz']),
        #     float(row['s1_qw'])
        # ]

        q_curve = R.from_quat(q2)
        q_ros = q_curve * q_fix * q_flip

        pose2.orientation.x, pose2.orientation.y, pose2.orientation.z, pose2.orientation.w = q_ros.as_quat()

        tracked_pose_array.poses.append(pose2)

        # Publish
        self.tracked_poses_pub.publish(tracked_pose_array)
        # self.truth_poses_pub.publish(truth_pose_array)

        self.get_logger().info(
            f"Published step {self.index} | tracked: 1 | truth: 1"
        )

        self.index += 1


def main(args=None):
    rclpy.init(args=args)
    node = DataReceiverNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()