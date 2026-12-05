#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray, Pose

import socket
import json


class FiducialReceiverNode(Node):

    def __init__(self):

        super().__init__('fiducial_receiver_node')

        # ------------------------------------------------------
        # Publisher
        # ------------------------------------------------------

        self.tracked_poses_pub = self.create_publisher(
            PoseArray,
            '/emts/fiducial_pose',
            10
        )

        # ------------------------------------------------------
        # TCP server
        # ------------------------------------------------------

        self.host = 'localhost'
        self.port = 65432

        self.server_socket = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM
        )

        self.server_socket.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1
        )

        self.server_socket.bind(
            (self.host, self.port)
        )

        self.server_socket.listen(1)

        self.server_socket.settimeout(1.0)

        self.get_logger().info(
            f"Fiducial receiver listening on "
            f"{self.host}:{self.port}"
        )

        self.run_server()


    def run_server(self):

        while rclpy.ok():

            try:

                conn, addr = self.server_socket.accept()

                self.get_logger().info(
                    f"Fiducial receiver connected from {addr}"
                )

                with conn:

                    f = conn.makefile(
                        'r',
                        encoding='utf-8'
                    )

                    while rclpy.ok():

                        line = f.readline()

                        if not line:

                            self.get_logger().info(
                                "Fiducial receiver disconnected"
                            )

                            break

                        try:

                            payload = json.loads(line)

                            self.process_and_publish(
                                payload
                            )

                        except json.JSONDecodeError as e:

                            self.get_logger().error(
                                f"JSON error: {e}"
                            )

            except socket.timeout:

                continue

            except Exception as e:

                self.get_logger().error(
                    f"Socket error: {e}"
                )

                break


    def process_and_publish(self, payload):

        positions = payload.get(
            "positions",
            []
        )

        rotations = payload.get(
            "rotations",
            []
        )

        types = payload.get(
            "type",
            []
        )

        # ------------------------------------------------------
        # Check received data
        # ------------------------------------------------------

        if len(positions) != len(rotations):

            self.get_logger().error(
                "Positions and rotations length mismatch"
            )

            return

        if len(positions) != len(types):

            self.get_logger().error(
                "Positions and type length mismatch"
            )

            return

        # ------------------------------------------------------
        # Create PoseArray
        # ------------------------------------------------------

        tracked_pose_array = PoseArray()

        tracked_pose_array.header.stamp = (
            self.get_clock().now().to_msg()
        )

        # All poses are relative to AprilTag 3

        tracked_pose_array.header.frame_id = "map"

        # ------------------------------------------------------
        # Convert received data to ROS Pose
        # ------------------------------------------------------

        for pos, rot, typ in zip(
            positions,
            rotations,
            types
        ):

            if typ != "tracked":
                continue

            pose = Pose()

            # --------------------------------------------------
            # Position of 51 mm offset rigid point
            # --------------------------------------------------

            pose.position.x = float(pos[0])
            pose.position.y = float(pos[1])
            pose.position.z = float(pos[2])

            # --------------------------------------------------
            # Quaternion received directly from AprilTag code
            #
            # ROS quaternion order:
            # x, y, z, w
            # --------------------------------------------------

            qx, qy, qz, qw = rot

            pose.orientation.x = float(qx)
            pose.orientation.y = float(qy)
            pose.orientation.z = float(qz)
            pose.orientation.w = float(qw)

            tracked_pose_array.poses.append(
                pose
            )

        # ------------------------------------------------------
        # Publish
        # ------------------------------------------------------

        self.tracked_poses_pub.publish(
            tracked_pose_array
        )

        self.get_logger().info(
            f"Published {len(tracked_pose_array.poses)} "
            f"Fiducial tracked poses"
        )


def main(args=None):

    rclpy.init(args=args)

    node = FiducialReceiverNode()

    try:

        pass

    except KeyboardInterrupt:

        pass

    finally:

        node.server_socket.close()

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()