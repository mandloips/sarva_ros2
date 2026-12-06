#!/usr/bin/env python3
"""Calibrate EMT sensor spacing with the guidewire held STRAIGHT.

Collects the raw sensor poses for `duration` seconds, then:
  1. median position + Markley-average orientation per sensor
  2. sensor order tip (S1) -> middle (S2) -> base (S3): S1-S2 is the short gap
     (~60 mm), S2-S3 the long one (~242 mm)
  3. spacing = straight-line distance between neighbours (= wire length,
     because the wire is straight)
  4. checks: sensors held still, sensors collinear, sensor axes along the wire;
     records which way each sensor's +Z points (towards the base = +1)
  5. writes the calibration file used by curve_fitting and the 2D camera view

Run (guidewire straight and still):
    ros2 run my_robot_controller sensor_calibration
    ros2 run my_robot_controller sensor_calibration --ros-args -p duration:=10.0

Button mode (started by fg_tracking.launch.py): a CALIBRATE button in RViz
(click it with the Interact tool) and a service:
    ros2 run my_robot_controller sensor_calibration --ros-args -p mode:=button
    ros2 service call /shape/calibrate std_srvs/srv/Trigger
"""

import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from my_robot_controller.shape_reconstruction import (
    AXES, DEFAULT_CALIBRATION_FILE, markley_average, order_tip_to_base,
    quat_to_matrix, save_calibration)

# acceptance limits
MAX_STILL_STD_MM = 1.0      # per-sensor position std while collecting
MAX_OFFLINE_MM = 3.0        # middle sensor distance from the tip-base line
MAX_AXIS_ANGLE_DEG = 10.0   # sensor axis vs wire direction


class SensorCalibration(Node):

    def __init__(self):
        super().__init__('sensor_calibration')
        self.declare_parameter('input_topic', '/emts/trackers_pose')
        self.declare_parameter('duration', 5.0)
        self.declare_parameter('output', DEFAULT_CALIBRATION_FILE)
        self.declare_parameter('force', False)     # save even if checks fail
        self.declare_parameter('mode', 'once')     # 'once' | 'button'
        self.duration = float(self.get_parameter('duration').value)
        self.output = self.get_parameter('output').value
        topic = self.get_parameter('input_topic').value
        self.samples = []          # list of (n, 7) arrays: x y z qx qy qz qw
        self.t_start = None
        self.done = False
        self.ok = False
        self.create_subscription(PoseArray, topic, self.on_poses, 50)
        self.get_logger().info(
            f'Hold the guidewire STRAIGHT and still. Waiting for {topic} ...')

    def on_poses(self, msg):
        if self.done or not msg.poses:
            return
        if self.t_start is None:
            self.t_start = time.time()
            self.get_logger().info(
                f'Receiving {len(msg.poses)} sensors - collecting for {self.duration:g} s')
        a = np.array([[p.position.x, p.position.y, p.position.z, p.orientation.x,
                       p.orientation.y, p.orientation.z, p.orientation.w]
                      for p in msg.poses])
        if self.samples and a.shape != self.samples[0].shape:
            self.get_logger().warn('Sensor count changed - restarting collection')
            self.samples, self.t_start = [], time.time()
        self.samples.append(a)
        if time.time() - self.t_start >= self.duration:
            self.done = True
            self.ok, _ = self.compute()

    # ------------------------------------------------------------------

    def compute(self):
        S = np.stack(self.samples)                 # (frames, n, 7)
        n = S.shape[1]
        log = self.get_logger()
        full = np.all(np.isfinite(S), axis=(1, 2))   # frames with every sensor tracked
        if full.mean() < 0.8:
            missing = [i for i in range(n) if not np.all(np.isfinite(S[:, i]))]
            log.error(f'Sensor(s) {missing} not tracked in {(~full).sum()}/{len(S)} frames')
            return False, f'NOT saved: sensor(s) {missing} not tracked - all 3 must be visible'
        S = S[full]
        if n != 3:
            log.error(f'Need exactly 3 sensors, got {n}')
            return False, f'Need 3 sensors, got {n}'
        pos = np.median(S[:, :, :3], axis=0)
        quat = [markley_average(S[:, i, 3:]) for i in range(n)]
        still = [float(np.linalg.norm(S[:, i, :3].std(axis=0)) * 1000) for i in range(n)]

        order = order_tip_to_base(pos)
        P = [pos[i] for i in order]
        spacing = [float(np.linalg.norm(P[k + 1] - P[k])) for k in range(n - 1)]

        # straightness: middle sensor's distance from the tip-base line
        d = P[2] - P[0]
        d /= np.linalg.norm(d)
        offline = float(np.linalg.norm((P[1] - P[0]) - ((P[1] - P[0]) @ d) * d) * 1000)

        # sensor axis along the wire? pick the best axis, then its sign
        def angles(axis):
            return [float(np.degrees(np.arccos(abs(np.clip(
                (quat_to_matrix(quat[i]) @ AXES[axis]) @ d, -1, 1))))) for i in order]
        axis_err = {a: angles(a) for a in 'xyz'}
        best_axis = min(axis_err, key=lambda a: max(axis_err[a]))
        signs = [float(np.sign((quat_to_matrix(quat[i]) @ AXES['z']) @ d) or 1.0)
                 for i in order]

        # report
        names = ['S1 tip   ', 'S2 middle', 'S3 base  ']
        log.info('=' * 64)
        log.info(f'Frames: {len(S)}   sensors (index in /emts/trackers_pose): '
                 f'tip={order[0]}, middle={order[1]}, base={order[2]}')
        for k, i in enumerate(order):
            log.info(f'  {names[k]} idx {i}: pos ({P[k][0]*1000:+.1f}, {P[k][1]*1000:+.1f}, '
                     f'{P[k][2]*1000:+.1f}) mm | jitter {still[i]:.2f} mm | '
                     f'+Z vs wire {axis_err["z"][k]:.1f} deg | +Z points '
                     f'{"to base" if signs[k] > 0 else "to tip"}')
        log.info(f'  Spacing S1->S2: {spacing[0]*1000:.2f} mm')
        log.info(f'  Spacing S2->S3: {spacing[1]*1000:.2f} mm')
        log.info(f'  Total:          {sum(spacing)*1000:.2f} mm')
        log.info(f'  Straightness: middle sensor {offline:.2f} mm off the tip-base line')

        problems = []
        if max(still) > MAX_STILL_STD_MM:
            problems.append(f'sensors moved during collection (jitter up to {max(still):.2f} mm)')
        if offline > MAX_OFFLINE_MM:
            problems.append(f'wire not straight (middle sensor {offline:.1f} mm off line)')
        if max(axis_err['z']) > MAX_AXIS_ANGLE_DEG:
            problems.append(f'sensor +Z not along the wire (up to {max(axis_err["z"]):.1f} deg; '
                            f'best axis would be {best_axis})')
        if spacing[0] >= spacing[1]:
            problems.append('S1->S2 is not the shorter gap - check sensor layout')
        for p in problems:
            log.warn('CHECK FAILED: ' + p)
        log.info('=' * 64)

        if problems and not self.get_parameter('force').value:
            log.error('Calibration NOT saved. Fix the above and re-run '
                      '(or use -p force:=true to save anyway).')
            return False, 'NOT saved: ' + problems[0]

        save_calibration(self.output, {
            'order': [int(i) for i in order],
            'spacing_m': [round(s, 6) for s in spacing],
            'tangent_axis': 'z',
            'tangent_sign': signs,
            'frames': int(len(S)),
            'checks': {'max_jitter_mm': round(max(still), 3),
                       'straightness_mm': round(offline, 3),
                       'max_axis_angle_deg': round(max(axis_err['z']), 2),
                       'passed': not problems},
        })
        log.info(f'Saved calibration: {self.output}')
        return True, (f'Saved: S1-S2 {spacing[0]*1000:.1f} mm, '
                      f'S2-S3 {spacing[1]*1000:.1f} mm')


class CalibrationButton(SensorCalibration):
    """Persistent mode: a clickable CALIBRATE button in RViz (interactive
    marker, use RViz's Interact tool) and a /shape/calibrate Trigger service.
    The button shows a countdown while collecting and then the result."""

    COLOURS = {'idle': (0.15, 0.45, 0.9), 'busy': (0.95, 0.7, 0.0),
               'ok': (0.1, 0.7, 0.2), 'fail': (0.85, 0.15, 0.15)}

    def __init__(self):
        super().__init__()
        from interactive_markers import InteractiveMarkerServer
        from std_srvs.srv import Trigger
        self.declare_parameter('button_frame', 'fg_view')
        self.declare_parameter('button_position', [0.0, 0.0, 0.17])
        self.done = True                    # idle until clicked
        self.server = InteractiveMarkerServer(self, 'shape_calibration')
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, DurabilityPolicy
        # status for the calibration window: "<state>|<text>" (latched)
        self.status_pub = self.create_publisher(
            String, '/shape/calibration_status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(Trigger, '/shape/calibrate', self.on_service)
        self.create_timer(0.5, self.tick)
        self.set_button('idle', 'CALIBRATE  (hold guidewire straight, then click)')
        self.get_logger().info('Calibration button ready in RViz (Interact tool) '
                               'and service /shape/calibrate')

    def start(self):
        if not self.done:
            return False
        self.samples, self.t_start, self.done = [], None, False
        self.set_button('busy', 'Waiting for sensors... hold the wire straight')
        self.get_logger().info('Calibration started - hold the guidewire STRAIGHT and still')
        return True

    def on_poses(self, msg):
        if self.done:
            return
        super().on_poses(msg)
        if self.done:                       # just finished collecting
            ok, text = self.last
            self.set_button('ok' if ok else 'fail', text + '   (click to redo)')

    def compute(self):
        self.last = super().compute()
        return self.last

    def tick(self):
        if not self.done and self.t_start is not None:
            left = max(0.0, self.duration - (time.time() - self.t_start))
            self.set_button('busy', f'Collecting... {left:.0f} s  - keep the wire straight & still')

    def on_click(self, feedback):
        from visualization_msgs.msg import InteractiveMarkerFeedback
        if feedback.event_type == InteractiveMarkerFeedback.BUTTON_CLICK:
            self.start()

    def on_service(self, request, response):
        response.success = self.start()
        response.message = ('calibration started - result on the RViz button and in the log'
                            if response.success else 'calibration already running')
        return response

    def set_button(self, state, text):
        from visualization_msgs.msg import (InteractiveMarker, InteractiveMarkerControl,
                                            Marker)
        if getattr(self, '_shown', None) == (state, text):
            return
        self._shown = (state, text)
        from std_msgs.msg import String
        self.status_pub.publish(String(data=f'{state}|{text}'))
        r, g, b = self.COLOURS[state]
        im = InteractiveMarker()
        im.header.frame_id = self.get_parameter('button_frame').value
        x, y, z = self.get_parameter('button_position').value
        im.pose.position.x, im.pose.position.y, im.pose.position.z = x, y, z
        im.pose.orientation.w = 1.0
        im.name, im.description, im.scale = 'calibrate', '', 0.1
        box = Marker(type=Marker.CUBE)
        box.scale.x, box.scale.y, box.scale.z = 0.01, 0.26, 0.04
        box.color.r, box.color.g, box.color.b, box.color.a = r, g, b, 0.9
        label = Marker(type=Marker.TEXT_VIEW_FACING)
        label.pose.position.z = 0.035
        label.scale.z = 0.018
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = text
        ctrl = InteractiveMarkerControl()
        ctrl.interaction_mode = InteractiveMarkerControl.BUTTON
        ctrl.always_visible = True
        ctrl.markers = [box, label]
        im.controls.append(ctrl)
        self.server.insert(im, feedback_callback=self.on_click)
        self.server.applyChanges()


def main(args=None):
    rclpy.init(args=args)
    # `-p mode:=button` (used by the launch file) -> persistent RViz button;
    # default -> calibrate once and exit (exit code 0 = saved)
    probe = rclpy.create_node('sensor_calibration_mode',
                              automatically_declare_parameters_from_overrides=True)
    mode = probe.get_parameter('mode').value if probe.has_parameter('mode') else 'once'
    probe.destroy_node()
    if mode == 'button':
        node = CalibrationButton()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return
    node = SensorCalibration()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    ok = node.ok
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
