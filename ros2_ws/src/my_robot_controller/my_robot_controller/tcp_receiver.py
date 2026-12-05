#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray, Pose
# from scipy.spatial.transform import Rotation as R

import socket
import json


class BlenderReceiverNode(Node):
    def __init__(self):
        super().__init__('blender_receiver_node')

        # Publisher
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

        # TCP server
        self.host = 'localhost'
        self.port = 65431
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_socket.bind((self.host, self.port))
        self.server_socket.listen(1)
        self.server_socket.settimeout(1.0)

        self.get_logger().info(
            f"ROS 2 Foxy node listening on {self.host}:{self.port}"
        )

        self.run_server()

    def run_server(self):
        self.get_logger().info(f"here 01")
        while rclpy.ok():
            self.get_logger().info(f"here 02")
            try:
                self.get_logger().info(f"here 03")
                conn, addr = self.server_socket.accept()
                self.get_logger().info(f"here 04")
                self.get_logger().info(f"Blender connected from {addr}")

                with conn:
                    f = conn.makefile('r', encoding='utf-8')
                    while rclpy.ok():
                        line = f.readline()
                        if not line:
                            self.get_logger().info("Blender disconnected")
                            break

                        try:
                            payload = json.loads(line)
                            self.process_and_publish(payload)
                        except json.JSONDecodeError as e:
                            self.get_logger().error(f"JSON error: {e}")

            except socket.timeout:
                continue
            except Exception as e:
                self.get_logger().error(f"Socket error: {e}")
                break

    def process_and_publish(self, payload):
        positions = payload.get("positions", [])
        rotations = payload.get("rotations", [])
        type = payload.get("type", [])

        if len(positions) != len(rotations):
            self.get_logger().error(
                "positions and rotations length mismatch"
            )
            return

        tracked_pose_array = PoseArray()
        tracked_pose_array.header.stamp = self.get_clock().now().to_msg()
        tracked_pose_array.header.frame_id = "map"  # change if needed

        truth_pose_array = PoseArray()
        truth_pose_array.header.stamp = self.get_clock().now().to_msg()
        truth_pose_array.header.frame_id = "map"  # change if needed

        for pos, rot, typ in zip(positions, rotations, type):
            print(f"type: {typ}")
            pose = Pose()

            # Position
            pose.position.x = float(pos[0])
            pose.position.y = float(pos[1])
            pose.position.z = float(pos[2])

            # Euler → Quaternion (Blender gives radians)
            qx, qy, qz, qw = rot

            # q_curve = R.from_quat([qx, qy, qz, qw])     # your existing quaternion
            # q_fix   = R.from_euler('y', -90, degrees=True)

            # q_ros = q_curve * q_fix                    # post-multiply = local frame rotation
            # qx, qy, qz, qw = q_ros.as_quat()

            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw

            if typ == "tracked":
                tracked_pose_array.poses.append(pose)
            elif typ == "truth":
                truth_pose_array.poses.append(pose)
            else:
                self.get_logger().error("type not identified")

        self.tracked_poses_pub.publish(tracked_pose_array)
        self.truth_poses_pub.publish(truth_pose_array)

        self.get_logger().info(
            f"Published PoseArray with {len(tracked_pose_array.poses)} poses \n {tracked_pose_array.poses}"
        )
        self.get_logger().info(
            f"Published PoseArray with {len(truth_pose_array.poses)} poses \n {truth_pose_array.poses}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = BlenderReceiverNode()
    rclpy.shutdown()


if __name__ == '__main__':
    main()