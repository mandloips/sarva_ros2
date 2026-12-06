#!/usr/bin/env python3
"""Re-publish the raw NDI sensor poses in the 'ndi' TF frame.

emt_receiver stamps the raw Aurora poses with frame_id 'map', but they are
really expressed in the field generator's NDI measurement frame. This node
copies them unchanged with frame_id 'ndi', so RViz places them relative to
the FG pose tracked by the camera (TF <camera> -> ndi from fg_pose_receiver).

    /emts/trackers_pose  -->  /emts/trackers_pose_ndi
"""

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class NDIFrameRelay(Node):

    def __init__(self):
        super().__init__('ndi_frame_relay')
        self.declare_parameter('frame_id', 'ndi')
        self.frame_id = self.get_parameter('frame_id').value
        self.pub = self.create_publisher(PoseArray, '/emts/trackers_pose_ndi', 10)
        self.create_subscription(PoseArray, '/emts/trackers_pose', self.relay, 10)
        self.get_logger().info(
            f'/emts/trackers_pose -> /emts/trackers_pose_ndi (frame "{self.frame_id}")')

    def relay(self, msg):
        msg.header.frame_id = self.frame_id
        # stamp 0 = "use latest TF", so the sensors follow the most recent
        # camera FG pose instead of waiting for an exactly-timed transform
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NDIFrameRelay()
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
