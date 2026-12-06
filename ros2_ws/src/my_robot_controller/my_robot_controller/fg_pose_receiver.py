#!/usr/bin/env python3
"""Receive the field-generator pose from fg_pose_tracker.py (FoundationPose).

TCP server (default localhost:65433), one JSON object per line:
    {"type": "fg_pose", "stamp": <s>,
     "cam_to_fg":  {"p": [x, y, z], "q": [qx, qy, qz, qw]},
     "cam_to_ndi": {"p": [x, y, z], "q": [qx, qy, qz, qw]}}

Publishes
    TF  <camera_frame> -> fg    (FG CAD frame, 'planar fg.obj')
    TF  <camera_frame> -> ndi   (NDI Aurora measurement frame)
    /fg_model  visualization_msgs/Marker  (FG mesh in the 'fg' frame)
"""

import json
import socket
import threading

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker


class FGPoseReceiver(Node):

    def __init__(self):
        super().__init__('fg_pose_receiver')

        self.declare_parameter('host', 'localhost')
        self.declare_parameter('port', 65433)
        self.declare_parameter('camera_frame', 'camera_color_optical_frame')
        self.declare_parameter(
            'mesh_resource',
            'package://my_robot_controller/meshes/planar_fg.stl')

        self.host = self.get_parameter('host').value
        self.port = int(self.get_parameter('port').value)
        self.camera_frame = self.get_parameter('camera_frame').value

        self.tf_pub = TransformBroadcaster(self)
        self.marker_pub = self.create_publisher(Marker, '/fg_model', 10)

        self.marker = Marker()
        self.marker.header.frame_id = 'fg'
        self.marker.ns = 'field_generator'
        self.marker.id = 0
        self.marker.type = Marker.MESH_RESOURCE
        self.marker.mesh_resource = self.get_parameter('mesh_resource').value
        self.marker.action = Marker.ADD
        self.marker.pose.orientation.w = 1.0
        self.marker.scale.x = self.marker.scale.y = self.marker.scale.z = 1.0
        self.marker.color.r, self.marker.color.g = 0.2, 0.6
        self.marker.color.b, self.marker.color.a = 1.0, 0.6

        self.have_pose = False
        self.create_timer(0.1, self.publish_marker)

        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind((self.host, self.port))
        self.server.listen(1)
        self.server.settimeout(1.0)
        self.get_logger().info(
            f'FG pose receiver listening on {self.host}:{self.port} '
            f'(camera frame: {self.camera_frame})')

        threading.Thread(target=self.serve, daemon=True).start()

    # --------------------------------------------------------------

    def serve(self):
        while rclpy.ok():
            try:
                conn, addr = self.server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self.get_logger().info(f'FG tracker connected from {addr}')
            with conn:
                f = conn.makefile('r', encoding='utf-8')
                for line in f:
                    try:
                        self.on_message(json.loads(line))
                    except (json.JSONDecodeError, KeyError, TypeError) as e:
                        self.get_logger().error(f'Bad FG pose message: {e}')
            self.get_logger().info('FG tracker disconnected')

    def on_message(self, msg):
        stamp = self.get_clock().now().to_msg()
        tfs = []
        for child, key in (('fg', 'cam_to_fg'), ('ndi', 'cam_to_ndi')):
            pose = msg[key]
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.camera_frame
            t.child_frame_id = child
            (t.transform.translation.x,
             t.transform.translation.y,
             t.transform.translation.z) = [float(v) for v in pose['p']]
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = \
                [float(v) for v in pose['q']]
            tfs.append(t)
        self.tf_pub.sendTransform(tfs)
        if not self.have_pose:
            self.have_pose = True
            self.get_logger().info('Receiving FG poses')

    def publish_marker(self):
        if not self.have_pose:
            return
        # stamp left at 0 = "use latest TF" so the mesh follows the newest pose
        self.marker_pub.publish(self.marker)


def main(args=None):
    rclpy.init(args=args)
    node = FGPoseReceiver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.server.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
