#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray, Pose

import numpy as np


class SensorPoseTransformer(Node):

    def __init__(self):
        super().__init__('sensor_pose_transformer')

        # ==========================================================
        # Configuration
        # ==========================================================

        # Scale applied to ALL positional transformations.
        #
        # This means:
        #
        #   Tag 01 -> Tag 02 position: x10
        #   NDI sensor position:       x10
        #
        # Rotations are NOT scaled.
        self.position_scale = 10.0

        self.final_position_offset = np.array([
            -0.000*10,  # X offset
            0.0,  # Y offset
            0.0   # Z offset
        ], dtype=float)

        # ==========================================================
        # Subscribers
        # ==========================================================

        self.sensor_sub = self.create_subscription(
            PoseArray,
            '/emts/trackers_pose',
            self.sensor_callback,
            10
        )

        self.fiducial_sub = self.create_subscription(
            PoseArray,
            '/emts/fiducial_pose',
            self.fiducial_callback,
            10
        )

        # ==========================================================
        # Publisher
        # ==========================================================

        self.transformed_pub = self.create_publisher(
            PoseArray,
            '/emts/trackers_pose_a',
            10
        )

        # ==========================================================
        # Latest messages
        # ==========================================================

        self.sensor_msg = None
        self.fiducial_msg = None

        # ==========================================================
        # Startup information
        # ==========================================================

        self.get_logger().info(
            'Sensor pose transformer started'
        )

        self.get_logger().info(
            'Frame definitions:'
        )

        self.get_logger().info(
            '  A = Tag 01 / ID 3'
        )

        self.get_logger().info(
            '  B = Tag 01 / ID 3'
        )

        self.get_logger().info(
            '  C = Tag 02 / ID 13'
        )

        self.get_logger().info(
            '  D = NDI frame'
        )

        self.get_logger().info(
            f'  Position scale = {self.position_scale:.3f}'
        )

        self.get_logger().info(
            '  Tag 01 A axes: X right, Y up, Z out'
        )

        self.get_logger().info(
            '  D/NDI axes: X down, Y left, Z into Tag 02'
        )

        self.get_logger().info(
            'Subscribed: /emts/trackers_pose'
        )

        self.get_logger().info(
            'Subscribed: /emts/fiducial_pose'
        )

        self.get_logger().info(
            'Publishing: /emts/trackers_pose_a'
        )

    # ==========================================================
    # NDI sensor callback
    # ==========================================================

    def sensor_callback(self, msg):

        self.sensor_msg = msg

        self.transform_and_publish()

    # ==========================================================
    # AprilTag callback
    # ==========================================================

    def fiducial_callback(self, msg):

        self.fiducial_msg = msg

        self.transform_and_publish()

    # ==========================================================
    # Main transformation
    # ==========================================================

    def transform_and_publish(self):

        # ----------------------------------------------------------
        # Need both messages
        # ----------------------------------------------------------

        if self.sensor_msg is None:
            return

        if self.fiducial_msg is None:
            return

        # ----------------------------------------------------------
        # Your AprilTag detector sends:
        #
        # poses[0] = ID 3  = Tag 01
        # poses[1] = ID 13 = Tag 02
        # ----------------------------------------------------------

        if len(self.fiducial_msg.poses) < 2:

            self.get_logger().warn(
                'Waiting for both AprilTags '
                '(ID 3 and ID 13)'
            )

            return

        # ==========================================================
        # 1. Tag 01 -> Tag 02
        # ==========================================================

        tag02_pose = self.fiducial_msg.poses[1]

        #
        # T_B_C:
        #
        # Tag 02 relative to Tag 01.
        #
        # The AprilTag detector already calculated:
        #
        # R_relative = R3.T @ R13
        #
        # t_relative = R3.T @ (t13 - t3)
        #

        T_B_C = self.pose_to_matrix(
            tag02_pose
        )

        # ==========================================================
        # 2. Native Tag 01 -> A
        # ==========================================================
        #
        # Your A frame:
        #
        #   +X = right
        #   +Y = up
        #   +Z = OUT of Tag 01
        #
        # Native AprilTag frame:
        #
        #   +X = right
        #   +Y = down
        #   +Z = INTO tag
        #
        # Therefore:
        #
        #   X_A = +X_tag
        #   Y_A = -Y_tag
        #   Z_A = -Z_tag
        #
        # ==========================================================

        R_A_B = np.array([
            [1.0,  0.0,  0.0],
            [0.0, -1.0,  0.0],
            [0.0,  0.0, -1.0]
        ])

        T_A_B = np.eye(4)

        T_A_B[:3, :3] = R_A_B

        # ==========================================================
        # 3. Tag 02 relative to A
        # ==========================================================

        T_A_C = T_A_B @ T_B_C

        # ==========================================================
        # 4. Convert Tag 02 axes -> D/NDI axes
        # ==========================================================
        #
        # Native Tag 02:
        #
        #   +X = right
        #   +Y = down
        #   +Z = into tag
        #
        # D:
        #
        #   +X = down
        #   +Y = left
        #   +Z = into tag
        #
        # Therefore:
        #
        #   X_D = +Y_C
        #   Y_D = -X_C
        #   Z_D = +Z_C
        #
        # ==========================================================

        R_C_D = np.array([
            [0.0, -1.0, 0.0],
            [1.0,  0.0, 0.0],
            [0.0,  0.0, 1.0]
        ])

        T_C_D = np.eye(4)

        T_C_D[:3, :3] = R_C_D

        # ==========================================================
        # 5. A -> D / NDI transform
        # ==========================================================

        T_A_D = T_A_C @ T_C_D

        # ==========================================================
        # 6. SCALE TAG 01 -> TAG 02 POSITION BY 10
        # ==========================================================
        #
        # IMPORTANT:
        #
        # We scale ONLY the translation.
        #
        # Rotation remains unchanged.
        #
        # Example:
        #
        #   Tag 02 original:
        #       [-0.11698, -0.04448, -0.15448]
        #
        # becomes:
        #
        #       [-1.16983, -0.44475, -1.54483]
        #
        # before the coordinate-frame transformations are
        # used downstream.
        #
        # ==========================================================

        T_A_D[:3, 3] *= self.position_scale

        # ==========================================================
        # 7. Create output message
        # ==========================================================

        output = PoseArray()

        output.header.stamp = (
            self.get_clock().now().to_msg()
        )

        # ----------------------------------------------------------
        # The output pose is expressed in A.
        #
        # "map" is being used as the ROS name for A.
        # ----------------------------------------------------------

        output.header.frame_id = 'map'

        # ==========================================================
        # 8. Transform every NDI sensor
        # ==========================================================

        for sensor_index, sensor_pose in enumerate(
            self.sensor_msg.poses
        ):

            # ------------------------------------------------------
            # Sensor pose in D / NDI
            # ------------------------------------------------------

            T_D_S = self.pose_to_matrix(
                sensor_pose
            )

            # ------------------------------------------------------
            # SCALE NDI SENSOR POSITION BY 10
            #
            # Rotation is NOT scaled.
            # ------------------------------------------------------

            T_D_S[:3, 3] *= self.position_scale

            # ------------------------------------------------------
            # D -> A
            #
            # T_A_S = T_A_D @ T_D_S
            # ------------------------------------------------------

            T_A_S = T_A_D @ T_D_S

            # Apply final position offset in A/map coordinates
            T_A_S[:3, 3] += self.final_position_offset

            # ==========================================================
            # Rotate every sensor orientation so that:
            #
            #   sensor +X -> A -Z
            #
            # This is a +90 degree rotation about the sensor's local Y.
            #
            # Positions are NOT changed.
            # ==========================================================

            R_sensor_adjust = np.array([
                [0.0,  0.0, 1.0],
                [0.0,  1.0, 0.0],
                [-1.0, 0.0, 0.0]
            ])

            T_A_S[:3, :3] = (
                T_A_S[:3, :3] @ R_sensor_adjust
            )

            # ------------------------------------------------------
            # Convert to ROS Pose
            # ------------------------------------------------------

            transformed_pose = self.matrix_to_pose(
                T_A_S
            )

            output.poses.append(
                transformed_pose
            )

        # ==========================================================
        # 9. Publish
        # ==========================================================

        self.transformed_pub.publish(output)

    # ==========================================================
    # Pose -> homogeneous transformation matrix
    # ==========================================================

    def pose_to_matrix(self, pose):

        # ----------------------------------------------------------
        # Position
        # ----------------------------------------------------------

        px = float(pose.position.x)
        py = float(pose.position.y)
        pz = float(pose.position.z)

        # ----------------------------------------------------------
        # Quaternion
        #
        # ROS ordering:
        #
        #   x, y, z, w
        # ----------------------------------------------------------

        qx = float(pose.orientation.x)
        qy = float(pose.orientation.y)
        qz = float(pose.orientation.z)
        qw = float(pose.orientation.w)

        # ----------------------------------------------------------
        # Normalize quaternion
        # ----------------------------------------------------------

        norm = np.sqrt(
            qx * qx +
            qy * qy +
            qz * qz +
            qw * qw
        )

        if norm < 1e-12:

            self.get_logger().warn(
                'Invalid quaternion received. '
                'Using identity rotation.'
            )

            qx = 0.0
            qy = 0.0
            qz = 0.0
            qw = 1.0

        else:

            qx /= norm
            qy /= norm
            qz /= norm
            qw /= norm

        # ----------------------------------------------------------
        # Quaternion -> rotation matrix
        # ----------------------------------------------------------

        R = np.array([
            [
                1.0 - 2.0 * (qy*qy + qz*qz),
                2.0 * (qx*qy - qz*qw),
                2.0 * (qx*qz + qy*qw)
            ],
            [
                2.0 * (qx*qy + qz*qw),
                1.0 - 2.0 * (qx*qx + qz*qz),
                2.0 * (qy*qz - qx*qw)
            ],
            [
                2.0 * (qx*qz - qy*qw),
                2.0 * (qy*qz + qx*qw),
                1.0 - 2.0 * (qx*qx + qy*qy)
            ]
        ])

        # ----------------------------------------------------------
        # Homogeneous matrix
        # ----------------------------------------------------------

        T = np.eye(4)

        T[:3, :3] = R

        T[:3, 3] = [
            px,
            py,
            pz
        ]

        return T

    # ==========================================================
    # Homogeneous transformation matrix -> ROS Pose
    # ==========================================================

    def matrix_to_pose(self, T):

        pose = Pose()

        # ----------------------------------------------------------
        # Position
        # ----------------------------------------------------------

        pose.position.x = float(T[0, 3])
        pose.position.y = float(T[1, 3])
        pose.position.z = float(T[2, 3])

        # ----------------------------------------------------------
        # Rotation matrix
        # ----------------------------------------------------------

        R = T[:3, :3]

        # ----------------------------------------------------------
        # Rotation matrix -> quaternion
        # ----------------------------------------------------------

        trace = (
            R[0, 0] +
            R[1, 1] +
            R[2, 2]
        )

        if trace > 0.0:

            s = 0.5 / np.sqrt(
                trace + 1.0
            )

            qw = 0.25 / s

            qx = (
                R[2, 1] -
                R[1, 2]
            ) * s

            qy = (
                R[0, 2] -
                R[2, 0]
            ) * s

            qz = (
                R[1, 0] -
                R[0, 1]
            ) * s

        elif (
            R[0, 0] > R[1, 1]
            and
            R[0, 0] > R[2, 2]
        ):

            s = 2.0 * np.sqrt(
                1.0 +
                R[0, 0] -
                R[1, 1] -
                R[2, 2]
            )

            qw = (
                R[2, 1] -
                R[1, 2]
            ) / s

            qx = 0.25 * s

            qy = (
                R[0, 1] +
                R[1, 0]
            ) / s

            qz = (
                R[0, 2] +
                R[2, 0]
            ) / s

        elif R[1, 1] > R[2, 2]:

            s = 2.0 * np.sqrt(
                1.0 +
                R[1, 1] -
                R[0, 0] -
                R[2, 2]
            )

            qw = (
                R[0, 2] -
                R[2, 0]
            ) / s

            qx = (
                R[0, 1] +
                R[1, 0]
            ) / s

            qy = 0.25 * s

            qz = (
                R[1, 2] +
                R[2, 1]
            ) / s

        else:

            s = 2.0 * np.sqrt(
                1.0 +
                R[2, 2] -
                R[0, 0] -
                R[1, 1]
            )

            qw = (
                R[1, 0] -
                R[0, 1]
            ) / s

            qx = (
                R[0, 2] +
                R[2, 0]
            ) / s

            qy = (
                R[1, 2] +
                R[2, 1]
            ) / s

            qz = 0.25 * s

        # ----------------------------------------------------------
        # Normalize quaternion
        # ----------------------------------------------------------

        norm = np.sqrt(
            qx*qx +
            qy*qy +
            qz*qz +
            qw*qw
        )

        if norm < 1e-12:

            qx = 0.0
            qy = 0.0
            qz = 0.0
            qw = 1.0

        else:

            qx /= norm
            qy /= norm
            qz /= norm
            qw /= norm

        # ----------------------------------------------------------
        # ROS quaternion
        # ----------------------------------------------------------

        pose.orientation.x = float(qx)
        pose.orientation.y = float(qy)
        pose.orientation.z = float(qz)
        pose.orientation.w = float(qw)

        return pose


# ==============================================================
# Main
# ==============================================================

def main(args=None):

    rclpy.init(args=args)

    node = SensorPoseTransformer()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        node.get_logger().info(
            'Sensor pose transformer stopped'
        )

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()