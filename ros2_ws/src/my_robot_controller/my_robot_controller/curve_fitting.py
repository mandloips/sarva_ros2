#!/usr/bin/env python3
"""Real-time guidewire shape from (Kalman-filtered) EMT sensor poses.

Per frame: order the sensors tip -> base (from the calibration), take each
sensor's +Z axis as the curve tangent, fit one cubic Bezier per segment whose
arc length equals the calibrated spacing, and resample the whole curve at
equidistant arc length (method of mandloips/shape_sensing_experiments).

Calibration: `calibration_file` (written by `sensor_calibration`) gives the
sensor order, spacings and tangent signs. The file is re-read automatically
when it changes. Without it, `fallback_spacing_m` and the input order are used.

Parameters keep the AprilTag pipeline's behaviour by default (input
/emts/trackers_pose_filtered, positions scaled x10, world->map TF).

Publishes
    <marker_topic> (default catheter_visual)  Marker LINE_STRIP: the guidewire
    /shape/sensors   MarkerArray: sensor spheres + labels (S1 tip ...)
    /shape/path      nav_msgs/Path: equidistant points along the guidewire
"""

import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseArray, PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from my_robot_controller.shape_reconstruction import (
    DEFAULT_CALIBRATION_FILE, load_calibration, order_tip_to_base, reconstruct,
    tangents_from_quats)

LABELS = ['S1 tip', 'S2 mid', 'S3 base']
SENSOR_RGB = [(1.0, 0.8, 0.0), (1.0, 0.0, 1.0), (0.0, 1.0, 0.0)]


class CurveFitting(Node):

    def __init__(self):
        super().__init__('curve_fitting')
        self.declare_parameter('input_topic', '/emts/trackers_pose_filtered')
        self.declare_parameter('calibration_file', DEFAULT_CALIBRATION_FILE)
        self.declare_parameter('fallback_spacing_m', [0.05986, 0.24215])
        self.declare_parameter('position_scale', 10.0)   # input units per metre
        self.declare_parameter('n_points', 300)
        self.declare_parameter('marker_topic', 'catheter_visual')
        self.declare_parameter('line_width', 0.01)       # input units
        self.declare_parameter('publish_map_tf', True)   # world -> map (AprilTag pipeline)
        g = self.get_parameter
        self.cal_path = os.path.expanduser(g('calibration_file').value)
        self.fallback = list(g('fallback_spacing_m').value)
        self.scale = float(g('position_scale').value)
        self.n_points = int(g('n_points').value)
        self.line_width = float(g('line_width').value)
        self.cal, self.cal_mtime = None, None
        self.auto_order = None
        self.load_cal(initial=True)

        self.marker_pub = self.create_publisher(Marker, g('marker_topic').value, 10)
        self.sensor_pub = self.create_publisher(MarkerArray, '/shape/sensors', 10)
        self.path_pub = self.create_publisher(Path, '/shape/path', 10)
        self.create_subscription(PoseArray, g('input_topic').value, self.pose_callback, 10)
        self.create_timer(1.0, self.load_cal)
        self.stats, self.t_log = [], time.time()

        if g('publish_map_tf').value:
            self.tf_static = StaticTransformBroadcaster(self)
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = 'world', 'map'
            t.transform.rotation.w = 1.0
            self.tf_static.sendTransform(t)
        self.get_logger().info(
            f'Shape sensing: {g("input_topic").value} -> {g("marker_topic").value}, '
            f'/shape/path (position scale {self.scale:g})')

    # ------------------------------------------------------------------

    def load_cal(self, initial=False):
        try:
            mtime = os.path.getmtime(self.cal_path)
        except OSError:
            if initial:
                self.get_logger().warn(
                    f'No calibration at {self.cal_path} - using fallback spacings '
                    f'{[round(s * 1000, 2) for s in self.fallback]} mm and input order. '
                    f'Run: ros2 run my_robot_controller sensor_calibration')
            return
        if mtime == self.cal_mtime:
            return
        try:
            self.cal = load_calibration(self.cal_path)
            self.cal_mtime = mtime
            self.get_logger().info(
                f'{"Loaded" if initial else "Reloaded"} calibration {self.cal_path}: '
                f'order {self.cal["order"]}, spacings '
                f'{[round(s * 1000, 2) for s in self.cal["spacing_m"]]} mm')
        except Exception as e:  # keep the previous calibration on a bad file
            self.get_logger().error(f'Bad calibration file: {e}')

    def pose_callback(self, msg):
        """Sensors that aren't tracked arrive as NaN in their slot:
        3 tracked -> full shape; 2 -> one segment between them (length = the
        calibrated spacing between them); 1 -> just that sensor; 0 -> clear."""
        t0 = time.perf_counter()
        n = len(msg.poses)
        P = [[p.position.x, p.position.y, p.position.z] for p in msg.poses]
        Q = [[p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
             for p in msg.poses]
        ok = [bool(np.all(np.isfinite(P[i] + Q[i]))) for i in range(n)]
        if self.cal and len(self.cal['order']) == n:
            order, spacing = self.cal['order'], self.cal['spacing_m']
            axis, signs = self.cal['tangent_axis'], self.cal['tangent_sign']
        elif len(self.fallback) == n - 1:
            # no calibration: order sensors once from the geometry (S1-S2 is
            # the short gap, as in the reference repo) and keep that order
            if self.auto_order is None or len(self.auto_order) != n:
                if not all(ok):
                    self.get_logger().warn('Uncalibrated and not all sensors tracked yet - '
                                           'waiting to determine the sensor order',
                                           throttle_duration_sec=5.0)
                    return
                self.auto_order = order_tip_to_base(P)
                self.get_logger().warn(
                    f'Uncalibrated: auto sensor order tip/mid/base = {self.auto_order}, '
                    f'fallback spacings {[round(s * 1000, 2) for s in self.fallback]} mm')
            order, spacing, axis, signs = self.auto_order, self.fallback, 'z', [1.0] * n
        else:
            self.get_logger().warn(f'{n} sensors but calibration/fallback is for '
                                   f'{len(self.fallback) + 1}', throttle_duration_sec=5.0)
            return

        # present sensors, as (rank along the wire, index in the message)
        present = [(k, i) for k, i in enumerate(order) if ok[i]]
        ranks = [k for k, _ in present]
        pos = [np.array(P[i]) for _, i in present]
        shape = None
        if len(present) >= 2:
            # wire length between consecutive present sensors = sum of the
            # calibrated spacings between their ranks (S1+S3 -> s12 + s23)
            seg = [sum(spacing[a:b]) * self.scale for a, b in zip(ranks, ranks[1:])]
            tangents = tangents_from_quats([Q[i] for _, i in present], axis,
                                           [signs[k] for k in ranks])
            shape = reconstruct(pos, tangents, seg, self.n_points)
        self.publish(msg.header, shape['points'] if shape else [], pos, ranks)
        self.log_stats(shape, ranks, n, (time.perf_counter() - t0) * 1000)

    # ------------------------------------------------------------------

    def publish(self, header, pts, sensor_pos, ranks):
        if not header.frame_id:
            header.frame_id = 'map'
        line = Marker()
        line.header = header
        line.ns, line.id, line.type = 'guidewire', 0, Marker.LINE_STRIP
        if len(pts) < 2:
            line.action = Marker.DELETE          # fewer than 2 sensors: no shape
        else:
            line.pose.orientation.w = 1.0
            line.scale.x = self.line_width
            line.color.r, line.color.g, line.color.b, line.color.a = 0.2, 0.8, 1.0, 1.0
            line.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
        self.marker_pub.publish(line)

        arr = MarkerArray()
        clear = Marker()                          # drop markers of missing sensors
        clear.header = header
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for k, p in zip(ranks, sensor_pos):
            rgb = SENSOR_RGB[k % 3]
            s = Marker()
            s.header = header
            s.ns, s.id, s.type = 'sensors', k, Marker.SPHERE
            s.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            s.pose.orientation.w = 1.0
            s.scale.x = s.scale.y = s.scale.z = self.line_width * 3
            s.color.r, s.color.g, s.color.b, s.color.a = *rgb, 1.0
            t = Marker()
            t.header = header
            t.ns, t.id, t.type = 'labels', k, Marker.TEXT_VIEW_FACING
            t.pose.position = Point(x=float(p[0]), y=float(p[1]),
                                    z=float(p[2]) + self.line_width * 5)
            t.pose.orientation.w = 1.0
            t.scale.z = self.line_width * 5
            t.color.r, t.color.g, t.color.b, t.color.a = *rgb, 1.0
            t.text = LABELS[k] if k < 3 else f'S{k + 1}'
            arr.markers += [s, t]
        self.sensor_pub.publish(arr)

        path = Path()
        path.header = header
        for p in pts:
            ps = PoseStamped()
            ps.header = header
            ps.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    def log_stats(self, shape, ranks, n, ms):
        self.stats.append(ms)
        state = (tuple(ranks), n)
        changed = state != getattr(self, '_last_state', None)
        self._last_state = state
        if changed and len(ranks) < n:
            names = ', '.join(LABELS[k] for k in ranks) or 'none'
            self.get_logger().warn(
                f'{len(ranks)}/{n} sensors tracked ({names}) - '
                + ('shape from the tracked pair' if len(ranks) == 2 else
                   'showing the sensor only, no shape' if len(ranks) == 1 else 'nothing to show'))
        elif changed and len(ranks) == n:
            self.get_logger().info(f'All {n} sensors tracked again')
        if time.time() - self.t_log < 2.0 or shape is None:
            return
        self.t_log = time.time()
        segs = ', '.join(f'{s["target"] / self.scale * 1000:.1f}mm (fit {s["residual"] / self.scale * 1000:+.2f})'
                         for s in shape['segments'])
        self.get_logger().info(
            f'shape length {shape["length"] / self.scale * 1000:.1f} mm '
            f'[{"+".join(LABELS[k].split()[0] for k in ranks)}] | segments {segs} | '
            f'{np.mean(self.stats):.1f} ms/frame')
        self.stats = []


def main(args=None):
    rclpy.init(args=args)
    node = CurveFitting()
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
