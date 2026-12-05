#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray, Pose

import numpy as np


class KalmanFilter:
    def __init__(self, state_size, measurement_noise, process_noise):

        self.x = np.zeros(state_size)
        self.P = np.eye(state_size)

        self.Q = np.eye(state_size) * process_noise
        self.R = np.eye(state_size) * measurement_noise

        self.initialized = False


    def update(self, measurement):

        measurement = np.array(
            measurement,
            dtype=float
        )

        # First measurement initializes the filter

        if not self.initialized:

            self.x = measurement.copy()
            self.initialized = True

            return self.x

        # Prediction

        x_pred = self.x
        P_pred = self.P + self.Q

        # Kalman gain

        K = P_pred @ np.linalg.inv(
            P_pred + self.R
        )

        # Update

        self.x = (
            x_pred
            + K @ (measurement - x_pred)
        )

        self.P = (
            np.eye(len(self.x)) - K
        ) @ P_pred

        return self.x


class PoseFilterNode(Node):

    def __init__(self):

        super().__init__(
            'pose_filter_node'
        )

        # ------------------------------------------------------
        # Subscribe to existing AprilTag pose topic
        # ------------------------------------------------------

        self.subscription = self.create_subscription(
            PoseArray,
            '/emts/trackers_pose_a',
            self.pose_callback,
            10
        )

        # ------------------------------------------------------
        # Publish filtered pose data
        # ------------------------------------------------------

        self.publisher = self.create_publisher(
            PoseArray,
            '/emts/trackers_pose_filtered',
            10
        )

        # ------------------------------------------------------
        # One position and quaternion filter per pose
        # ------------------------------------------------------

        self.position_filters = [
            KalmanFilter(
                state_size=3,
                measurement_noise=0.0005,
                process_noise=0.0001
            )
            for _ in range(3)
        ]

        self.orientation_filters = [
            KalmanFilter(
                state_size=4,
                measurement_noise=0.05,
                process_noise=0.0001
            )
            for _ in range(3)
        ]

        self.get_logger().info(
            "Pose noise filter started"
        )

        self.get_logger().info(
            "Input:  /emts/trackers_pose"
        )

        self.get_logger().info(
            "Output: /emts/trackers_pose_filtered"
        )


    def pose_callback(self, msg):

        # ------------------------------------------------------
        # We expect exactly 3 poses
        # ------------------------------------------------------

        if len(msg.poses) != 3:

            self.get_logger().warn(
                f"Expected 3 poses, "
                f"received {len(msg.poses)}"
            )

            return

        filtered_msg = PoseArray()

        filtered_msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        filtered_msg.header.frame_id = (
            msg.header.frame_id
        )

        # ------------------------------------------------------
        # Filter each pose
        # ------------------------------------------------------

        for i, pose in enumerate(msg.poses):

            # Position measurement

            position = np.array([
                pose.position.x,
                pose.position.y,
                pose.position.z
            ])

            # Quaternion measurement: x y z w

            quaternion = np.array([
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w
            ])

            # --------------------------------------------------
            # Quaternion normalization
            # --------------------------------------------------

            quaternion = (
                quaternion
                / np.linalg.norm(quaternion)
            )

            # --------------------------------------------------
            # Quaternion sign correction
            #
            # q and -q represent the same orientation.
            # --------------------------------------------------

            if self.orientation_filters[i].initialized:

                previous_q = (
                    self.orientation_filters[i].x
                )

                if np.dot(
                    previous_q,
                    quaternion
                ) < 0:

                    quaternion = -quaternion

            # --------------------------------------------------
            # Kalman filtering
            # --------------------------------------------------

            filtered_position = (
                self.position_filters[i].update(
                    position
                )
            )

            filtered_quaternion = (
                self.orientation_filters[i].update(
                    quaternion
                )
            )

            # Normalize filtered quaternion

            filtered_quaternion = (
                filtered_quaternion
                / np.linalg.norm(
                    filtered_quaternion
                )
            )

            # Keep normalized quaternion in filter state

            self.orientation_filters[i].x = (
                filtered_quaternion
            )

            # --------------------------------------------------
            # Create filtered Pose
            # --------------------------------------------------

            filtered_pose = Pose()

            filtered_pose.position.x = float(
                filtered_position[0]
            )

            filtered_pose.position.y = float(
                filtered_position[1]
            )

            filtered_pose.position.z = float(
                filtered_position[2]
            )

            filtered_pose.orientation.x = float(
                filtered_quaternion[0]
            )

            filtered_pose.orientation.y = float(
                filtered_quaternion[1]
            )

            filtered_pose.orientation.z = float(
                filtered_quaternion[2]
            )

            filtered_pose.orientation.w = float(
                filtered_quaternion[3]
            )

            filtered_msg.poses.append(
                filtered_pose
            )

        # ------------------------------------------------------
        # Publish filtered poses
        # ------------------------------------------------------

        self.publisher.publish(
            filtered_msg
        )


def main(args=None):

    rclpy.init(args=args)

    node = PoseFilterNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()