#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA

class GroundTruth(Node):
    def __init__(self):
        super().__init__('ground_truth')
        self.get_logger().info("GroundTruth Node Started")
        
        # Subscription
        self.subscription = self.create_subscription(
            PoseArray,
            '/emts/truth_pose',
            self.pose_callback,
            10)
        
        # Publisher for the Marker
        self.truth_marker_pub = self.create_publisher(Marker, 'ground_truth_visual', 10)

    def pose_callback(self, msg):
        if not msg.poses:
            return

        marker = Marker()
        # Ensure frame_id matches your global frame (e.g., "map" or "world")
        marker.header.frame_id = msg.header.frame_id if msg.header.frame_id else "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        
        marker.ns = "truth_path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        
        # Scale: for LINE_STRIP, x is the line width
        marker.scale.x = 0.5
        
        # Color: Bright Green for "Truth"
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0 # Don't forget alpha!

        # Extract positions from PoseArray and add to marker points
        for pose in msg.poses:
            # We only need the position for a line strip
            marker.points.append(pose.position)

        # Publish the marker
        self.truth_marker_pub.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = GroundTruth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()