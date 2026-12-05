#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Point
from scipy.spatial.transform import Rotation as R
import numpy as np
from scipy.optimize import minimize
from visualization_msgs.msg import Marker

from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

class CurveFitting(Node):
    def __init__(self):
        super().__init__('curve_fitting')
        self.get_logger().info(f"here 02")
        self.subscription = self.create_subscription(
            PoseArray,
            '/emts/trackers_pose_filtered',
            self.pose_callback,
            10)
        self.marker_pub = self.create_publisher(Marker, 'catheter_visual', 10)
        # Physical distance between sensors (e.g., 50mm)
        self.l_straight = 10
        self.get_logger().info(f"here 02a")

        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        make_map_frame = TransformStamped()
        make_map_frame.header.stamp = self.get_clock().now().to_msg()
        make_map_frame.header.frame_id = "world" # Parent
        make_map_frame.child_frame_id = "map"    # Child
        self.tf_static_broadcaster.sendTransform(make_map_frame)
        
    def pose_callback(self, msg):
        positions = []
        tangents = []
        self.get_logger().info(f"here 03")

        for pose in msg.poses:
            # 1. Extract Position p_i
            p = np.array([pose.position.x, pose.position.y, pose.position.z])
            positions.append(p)

            # 2. Extract Orientation and compute Tangent t_i
            q = [pose.orientation.x, pose.orientation.y, 
                 pose.orientation.z, pose.orientation.w]
            
            # Rotate the unit X-axis [1, 0, 0] by the quaternion
            # Note: Verify if your sensor's long axis is X, Y, or Z!
            rotation = R.from_quat(q)
            t_tilde = rotation.apply([1, 0, 0]) 
            tangents.append(t_tilde)
            self.get_logger().info(f"here 04")

        # 3. Solve Optimization for each segment i to i+1
        self.reconstruct_segments(positions, tangents)

    def get_bezier_point(self, t, p0, p1, p2, p3):
        return (1-t)**3*p0 + 3*(1-t)**2*t*p1 + 3*(1-t)*t**2*p2 + t**3*p3

    def objective(self, params, p0, p3, t_i, t_next, l_straight):
        l1, l2 = params
        
        # Define control points based on your Equation (4)
        p1 = p0 + l1 * t_i
        p2 = p3 - l2 * t_next
        
        # Calculate l_estimate (Equation 6)
        steps = 100
        t_vals = np.linspace(0, 1, steps)
        points = np.array([self.get_bezier_point(t, p0, p1, p2, p3) for t in t_vals])
        
        # Sum of distances between points
        dist_segments = np.sqrt(np.sum(np.diff(points, axis=0)**2, axis=1))
        l_estimate = np.sum(dist_segments)
        
        # Return squared error (Equation 5)
        return (l_straight - l_estimate)**2

    def reconstruct_segments(self, positions, tangents):
        self.get_logger().info(f"here 05")
        m = len(positions)
        segment_params = []
        for i in range(m - 1):
            p0 = positions[i]
            p3 = positions[i+1]
            t_i = tangents[i]
            t_next = tangents[i+1]

            # Example Usage
            # p0, p3: arrays [x, y, z]
            # t_i, t_next: unit tangent arrays [dx, dy, dz]
            # l_straight: float (physical wire length)

            if i == 0:
                res = minimize(self.objective, x0=[self.l_straight/3, self.l_straight/3], 
                        args=(p0, p3, t_i, t_next, self.l_straight),
                        bounds=[(0, self.l_straight), (0, self.l_straight)],
                        method='L-BFGS-B',
                        tol=1e-3,
                        options={
                            'maxiter': 20,                # Cap iterations to prevent ROS 2 lag
                            'disp': False                 # Set to True if you want to debug in terminal
                            }
                        )
            else:
                res = minimize(self.objective, x0=[l1_opt, l2_opt], 
                        args=(p0, p3, t_i, t_next, self.l_straight),
                        bounds=[(0, self.l_straight), (0, self.l_straight)],
                        method='L-BFGS-B',
                        tol=1e-3,
                        options={
                            'maxiter': 20,                # Cap iterations to prevent ROS 2 lag
                            'disp': False                 # Set to True if you want to debug in terminal
                            }
                        )

            segment_params.append(res.x)
            l1_opt, l2_opt = res.x
            self.get_logger().info(f"here 06")
            self.get_logger().info(f"result: {res.x}, success: {res.success} , final value: {res.fun} ")

        self.visualize_catheter(positions, tangents, segment_params)

    def visualize_catheter(self, positions, tangents, segment_params):
        self.get_logger().info(f"here 08")
        marker = Marker()
        marker.header.frame_id = "map" # Match your EMT frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "catheter"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        
        # Line appearance
        marker.scale.x = 0.1  # 1.5mm diameter
        marker.scale.z = 0.5
        marker.color.r = 0.2
        marker.color.g = 0.8
        marker.color.b = 1.0
        marker.color.a = 1.0

        # Number of points to draw per segment
        num_points = 100
        t_vals = np.linspace(0, 1, num_points)

        for i in range(len(segment_params)):
            self.get_logger().info(f"here 09")
            # 1. Reconstruct control points for this specific segment
            p0 = positions[i]
            p3 = positions[i+1]
            t_i = tangents[i]
            t_next = tangents[i+1]
            
            l1_opt, l2_opt = segment_params[i]
            p1 = p0 + l1_opt * t_i
            p2 = p3 - l2_opt * t_next

            # 2. Generate points for this segment
            for t in t_vals:
                # If this is not the first segment, skip t=0 to avoid 
                # duplicating the sensor point already added by the previous segment
                if i > 0 and t == 0:
                    continue
                    
                p = self.get_bezier_point(t, p0, p1, p2, p3)
                
                ros_point = Point()
                ros_point.x = float(p[0])
                ros_point.y = float(p[1])
                ros_point.z = float(p[2])
                marker.points.append(ros_point)

        self.marker_pub.publish(marker)
        self.get_logger().info(f"here 10")

def main(args=None):
    rclpy.init(args=args)
    node = CurveFitting()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

    
            