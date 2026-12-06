#!/usr/bin/env python3
"""Kalman filter for EMT sensor poses (any number of sensors).

Position: constant-velocity Kalman filter per sensor (state = position +
velocity), so the estimate follows a moving guidewire without the lag of a
pure smoothing filter. Orientation: random-walk Kalman filter on the
quaternion (with sign continuity), renormalised each step.

Topics (parameters):
    input_topic   default /emts/trackers_pose_a        (AprilTag pipeline)
    output_topic  default /emts/trackers_pose_filtered
Noise parameters are in the units of the input positions (the AprilTag
pipeline scales positions x10; the FG-tracking launch uses metres).
The output keeps the input header (frame and stamp).
"""

import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class ConstantVelocityKF:
    """3D constant-velocity Kalman filter (state: p, v)."""

    def __init__(self, meas_std, accel_std):
        self.r = meas_std ** 2
        self.q = accel_std ** 2
        self.x = None
        self.P = None

    def update(self, z, dt):
        z = np.asarray(z, float)
        if self.x is None:
            self.x = np.concatenate([z, np.zeros(3)])
            self.P = np.diag([self.r] * 3 + [1.0] * 3)
            return self.x[:3].copy()
        I3 = np.eye(3)
        F = np.block([[I3, dt * I3], [np.zeros((3, 3)), I3]])
        # white-noise acceleration model
        Q = self.q * np.block([[dt ** 4 / 4 * I3, dt ** 3 / 2 * I3],
                               [dt ** 3 / 2 * I3, dt ** 2 * I3]])
        x = F @ self.x
        P = F @ self.P @ F.T + Q
        H = np.hstack([I3, np.zeros((3, 3))])
        S = H @ P @ H.T + self.r * I3
        K = P @ H.T @ np.linalg.inv(S)
        self.x = x + K @ (z - H @ x)
        self.P = (np.eye(6) - K @ H) @ P
        return self.x[:3].copy()


class QuaternionKF:
    """Random-walk Kalman filter on a unit quaternion (x, y, z, w)."""

    def __init__(self, meas_std, process_std):
        self.r = meas_std ** 2
        self.q = process_std ** 2
        self.x = None
        self.p = None

    def update(self, q, dt):
        q = np.asarray(q, float)
        q = q / np.linalg.norm(q)
        if self.x is None:
            self.x, self.p = q, self.r
            return q.copy()
        if self.x @ q < 0:          # q and -q are the same rotation
            q = -q
        p = self.p + self.q * dt
        k = p / (p + self.r)
        x = self.x + k * (q - self.x)
        self.x = x / np.linalg.norm(x)
        self.p = (1 - k) * p
        return self.x.copy()


class PoseFilterNode(Node):

    def __init__(self):
        super().__init__('pose_filter_node')
        self.declare_parameter('input_topic', '/emts/trackers_pose_a')
        self.declare_parameter('output_topic', '/emts/trackers_pose_filtered')
        # position noise (input units): measurement std, acceleration std
        # defaults: measured Aurora noise (0.03 mm) and 0.1 m/s^2, both x10
        # for the AprilTag pipeline's scaled positions
        self.declare_parameter('position_meas_std', 0.0003)
        self.declare_parameter('position_accel_std', 1.0)
        # orientation noise (quaternion units)
        self.declare_parameter('orientation_meas_std', 0.0003)
        self.declare_parameter('orientation_process_std', 0.3)
        g = self.get_parameter
        self.pos_args = (g('position_meas_std').value, g('position_accel_std').value)
        self.rot_args = (g('orientation_meas_std').value, g('orientation_process_std').value)
        self.pos_filters, self.rot_filters = [], []
        self.t_prev = None

        inp, out = g('input_topic').value, g('output_topic').value
        self.publisher = self.create_publisher(PoseArray, out, 10)
        self.create_subscription(PoseArray, inp, self.pose_callback, 10)
        self.get_logger().info(
            f'Kalman filter: {inp} -> {out} | position meas_std={self.pos_args[0]:g}, '
            f'accel_std={self.pos_args[1]:g} | orientation meas_std={self.rot_args[0]:g}, '
            f'process_std={self.rot_args[1]:g}')

    def pose_callback(self, msg):
        now = time.monotonic()
        dt = 0.0 if self.t_prev is None else min(max(now - self.t_prev, 1e-3), 1.0)
        self.t_prev = now

        n = len(msg.poses)
        if n != len(self.pos_filters):          # (re)initialise on sensor count change
            if self.pos_filters:
                self.get_logger().warn(f'Sensor count changed to {n}; resetting filters')
            self.pos_filters = [ConstantVelocityKF(*self.pos_args) for _ in range(n)]
            self.rot_filters = [QuaternionKF(*self.rot_args) for _ in range(n)]
            self.last_seen = [None] * n

        out = PoseArray()
        out.header = msg.header                  # keep frame and stamp
        nan = float('nan')
        for i, pose in enumerate(msg.poses):
            z = [pose.position.x, pose.position.y, pose.position.z]
            qz = [pose.orientation.x, pose.orientation.y,
                  pose.orientation.z, pose.orientation.w]
            f = Pose()
            if not np.all(np.isfinite(z + qz)):
                # sensor not tracked: keep its slot as NaN (identity by index)
                f.position.x = f.position.y = f.position.z = nan
                f.orientation.x = f.orientation.y = f.orientation.z = f.orientation.w = nan
                out.poses.append(f)
                continue
            if self.last_seen[i] is not None and now - self.last_seen[i] > 0.5:
                # back after a gap: start this sensor's filter fresh
                self.pos_filters[i] = ConstantVelocityKF(*self.pos_args)
                self.rot_filters[i] = QuaternionKF(*self.rot_args)
            self.last_seen[i] = now
            p = self.pos_filters[i].update(z, dt)
            q = self.rot_filters[i].update(qz, dt)
            f.position.x, f.position.y, f.position.z = (float(v) for v in p)
            (f.orientation.x, f.orientation.y,
             f.orientation.z, f.orientation.w) = (float(v) for v in q)
            out.poses.append(f)
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PoseFilterNode()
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
