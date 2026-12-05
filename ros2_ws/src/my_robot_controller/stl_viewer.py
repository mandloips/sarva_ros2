import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker


class STLViewer(Node):

    def __init__(self):
        super().__init__('stl_viewer')

        self.publisher = self.create_publisher(
            Marker,
            '/exp_rig_model',
            10
        )

        self.marker = Marker()

        # Coordinate frame
        self.marker.header.frame_id = 'map'

        # STL mesh
        self.marker.type = Marker.MESH_RESOURCE
        self.marker.mesh_resource = (
            'file:///home/priyansh/ros2_ws/src/'
            'my_robot_controller/meshes/exp_rig_v03.stl'
        )

        self.marker.action = Marker.ADD

        # Position
        self.marker.pose.position.x = 0.0
        self.marker.pose.position.y = 0.0
        self.marker.pose.position.z = 0.0

        # Orientation
        self.marker.pose.orientation.x = 0.0
        self.marker.pose.orientation.y = 0.0
        self.marker.pose.orientation.z = 0.0
        self.marker.pose.orientation.w = 1.0

        # Scale
        self.marker.scale.x = 1.0
        self.marker.scale.y = 1.0
        self.marker.scale.z = 1.0

        # Color
        self.marker.color.r = 0.7
        self.marker.color.g = 0.7
        self.marker.color.b = 0.7
        self.marker.color.a = 0.3

        self.marker.id = 0
        self.marker.ns = 'exp_rig'

        self.timer = self.create_timer(
            0.1,
            self.publish_marker
        )

    def publish_marker(self):
        self.marker.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.marker)


def main():
    rclpy.init()

    node = STLViewer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
