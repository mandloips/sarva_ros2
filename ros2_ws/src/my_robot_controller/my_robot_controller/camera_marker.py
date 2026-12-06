#!/usr/bin/env python3
"""Draw the RealSense camera in RViz: a small body and its viewing frustum.

Published in the camera's optical frame (z forward, x right, y down), so it
appears wherever TF places the camera, e.g. relative to the field generator
when RViz's fixed frame is 'ndi'.

    /camera_model  visualization_msgs/MarkerArray
"""

import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class CameraMarker(Node):

    def __init__(self):
        super().__init__('camera_marker')
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        # D405 colour FOV at 640x480 (fx=392, fy=391): ~78 x 63 deg
        self.declare_parameter('hfov_deg', 78.0)
        self.declare_parameter('vfov_deg', 63.0)
        self.declare_parameter('frustum_depth', 0.15)

        frame = self.get_parameter('frame_id').value
        hx = math.tan(math.radians(self.get_parameter('hfov_deg').value) / 2)
        hy = math.tan(math.radians(self.get_parameter('vfov_deg').value) / 2)
        d = self.get_parameter('frustum_depth').value

        # body: D405 is ~42 x 42 x 23 mm
        body = Marker()
        body.header.frame_id = frame
        body.ns, body.id, body.type = 'camera', 0, Marker.CUBE
        body.pose.position.z = -0.0115
        body.pose.orientation.w = 1.0
        body.scale.x, body.scale.y, body.scale.z = 0.042, 0.042, 0.023
        body.color.r, body.color.g, body.color.b, body.color.a = 0.15, 0.15, 0.15, 1.0

        # frustum: apex at the optical centre, rectangle at depth d
        fr = Marker()
        fr.header.frame_id = frame
        fr.ns, fr.id, fr.type = 'camera', 1, Marker.LINE_LIST
        fr.pose.orientation.w = 1.0
        fr.scale.x = 0.003
        fr.color.r, fr.color.g, fr.color.b, fr.color.a = 1.0, 0.8, 0.0, 1.0
        o = Point()
        corners = [Point(x=sx * hx * d, y=sy * hy * d, z=d)
                   for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        for i, c in enumerate(corners):
            fr.points += [o, c, c, corners[(i + 1) % 4]]

        label = Marker()
        label.header.frame_id = frame
        label.ns, label.id, label.type = 'camera', 2, Marker.TEXT_VIEW_FACING
        label.pose.position.y = -0.04
        label.pose.orientation.w = 1.0
        label.scale.z = 0.025
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = 'RealSense D405'

        self.msg = MarkerArray(markers=[body, fr, label])
        self.pub = self.create_publisher(MarkerArray, '/camera_model', 10)
        self.create_timer(0.2, lambda: self.pub.publish(self.msg))
        self.get_logger().info(f'Publishing camera marker in frame "{frame}"')


def main(args=None):
    rclpy.init(args=args)
    node = CameraMarker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
