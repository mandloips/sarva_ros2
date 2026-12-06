#!/usr/bin/env python3
"""Camera image with the EMT sensors drawn on it.

Receives the colour image + intrinsics from fg_pose_tracker.py (TCP, default
localhost:65435), projects the raw NDI sensor poses into it using TF
(camera <- ndi, i.e. the FG pose tracked by FoundationPose), and publishes the
annotated image.

    in : TCP  b'IMGJ' + 9 float64 K + uint32 len + JPEG
         /emts/trackers_pose_ndi  geometry_msgs/PoseArray (frame 'ndi')
    out: /camera/image_annotated  sensor_msgs/Image (bgr8)

Drawn: each sensor as a numbered dot with its direction (sensor +X, the
catheter tangent) and its NDI position in mm; the NDI origin axes on the FG.
"""

import os
import socket
import struct
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener

from my_robot_controller.shape_reconstruction import (
    DEFAULT_CALIBRATION_FILE, load_calibration, order_tip_to_base)

# BGR, by position along the wire: S1 tip, S2 mid, S3 base (matches curve_fitting)
SENSOR_COLOURS = [(0, 200, 255), (255, 0, 255), (0, 255, 0), (255, 128, 0),
                  (0, 0, 255), (255, 255, 0)]
SENSOR_NAMES = ['tip', 'mid', 'base']


def quat_to_R(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def recv_exact(conn, n):
    buf = bytearray(n)
    view, got = memoryview(buf), 0
    while got < n:
        k = conn.recv_into(view[got:], n - got)
        if k == 0:
            raise ConnectionError('closed')
        got += k
    return bytes(buf)


class CamImageAnnotator(Node):

    def __init__(self):
        super().__init__('cam_image_annotator')
        self.declare_parameter('host', 'localhost')
        self.declare_parameter('port', 65435)
        self.declare_parameter('camera_frame', 'camera_color_optical_frame')
        self.declare_parameter('arrow_length', 0.025)   # m, sensor direction
        # cap the published rate: each bgr8 frame is ~0.9 MB, and a high rate
        # crowds out other large topics (e.g. /camera/points) in DDS
        self.declare_parameter('max_rate', 8.0)
        self.declare_parameter('max_width', 960)   # larger images are downscaled
        self.max_width = int(self.get_parameter('max_width').value)
        self.camera_frame = self.get_parameter('camera_frame').value
        self.arrow_len = float(self.get_parameter('arrow_length').value)
        self.min_period = 1.0 / float(self.get_parameter('max_rate').value)
        self.t_pub = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.sensors, self.sensors_frame, self.sensors_t = None, 'ndi', 0.0
        self.create_subscription(PoseArray, '/emts/trackers_pose_ndi', self.on_sensors, 10)
        # reconstructed guidewire (curve_fitting) and sensor order (calibration)
        self.path, self.path_frame, self.path_t = None, None, 0.0
        self.create_subscription(Path, '/shape/path', self.on_path, 10)
        self.declare_parameter('calibration_file', DEFAULT_CALIBRATION_FILE)
        self.cal_path = self.get_parameter('calibration_file').value
        self.rank, self.cal_mtime = None, None     # sensor index -> position along wire
        self.create_timer(1.0, self.load_cal)
        self.load_cal()
        self.pub = self.create_publisher(Image, '/camera/image_annotated', 2)
        # clean camera image + intrinsics (published only while subscribed)
        self.raw_pub = self.create_publisher(Image, '/camera/image_raw', 2)
        from sensor_msgs.msg import CameraInfo
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 2)

        host = self.get_parameter('host').value
        port = int(self.get_parameter('port').value)
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind((host, port))
        self.server.listen(1)
        self.server.settimeout(1.0)
        self.get_logger().info(f'Camera image receiver listening on {host}:{port}')
        threading.Thread(target=self.serve, daemon=True).start()

    # ---------------------------------------------------------------

    def load_cal(self):
        try:
            mtime = os.path.getmtime(os.path.expanduser(self.cal_path))
        except OSError:
            return
        if mtime != self.cal_mtime:
            try:
                order = load_calibration(self.cal_path)['order']
                self.rank = {idx: k for k, idx in enumerate(order)}
                self.cal_mtime = mtime
            except Exception as e:
                self.get_logger().warn(f'Calibration not usable for labels: {e}')

    def on_path(self, msg):
        self.path = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                              for p in msg.poses])
        self.path_frame = msg.header.frame_id or 'ndi'
        self.path_t = time.time()

    def on_sensors(self, msg):
        self.sensors = [(np.array([p.position.x, p.position.y, p.position.z]),
                         quat_to_R(p.orientation.x, p.orientation.y,
                                   p.orientation.z, p.orientation.w))
                        for p in msg.poses]
        self.sensors_frame = msg.header.frame_id or 'ndi'
        self.sensors_t = time.time()
        if self.rank is None and len(self.sensors) == 3 and all(
                np.all(np.isfinite(p)) for p, _ in self.sensors):
            # uncalibrated: same automatic tip/mid/base order as curve_fitting
            order = order_tip_to_base([p for p, _ in self.sensors])
            self.rank = {idx: k for k, idx in enumerate(order)}

    def serve(self):
        while rclpy.ok():
            try:
                conn, addr = self.server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self.get_logger().info(f'Camera image connected from {addr}')
            with conn:
                try:
                    while rclpy.ok():
                        if recv_exact(conn, 4) != b'IMGJ':
                            raise ConnectionError('bad header')
                        K = np.frombuffer(recv_exact(conn, 72), '<f8').reshape(3, 3)
                        n = struct.unpack('<I', recv_exact(conn, 4))[0]
                        jpg = np.frombuffer(recv_exact(conn, n), np.uint8)
                        now = time.time()
                        if now - self.t_pub < self.min_period:
                            continue          # drop frame (rate cap)
                        self.t_pub = now
                        img = cv2.imdecode(jpg, cv2.IMREAD_COLOR)
                        if img is not None and img.shape[1] > self.max_width:
                            # keep messages small for DDS: downscale image and K
                            s = self.max_width / img.shape[1]
                            img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
                            K = K.copy()
                            K[:2] *= s
                        if img is not None:
                            if self.raw_pub.get_subscription_count() > 0:
                                self.publish(img, self.raw_pub)
                                self.publish_info(K, img.shape)
                            self.publish(self.annotate(img, K))
                except (ConnectionError, OSError) as e:
                    self.get_logger().info(f'Camera image disconnected ({e})')

    # ---------------------------------------------------------------

    def lookup(self, frame):
        """(R, t) mapping points in `frame` into the camera optical frame."""
        try:
            tf = self.tf_buffer.lookup_transform(self.camera_frame, frame, Time())
        except TransformException:
            return None
        q, p = tf.transform.rotation, tf.transform.translation
        return quat_to_R(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z])

    @staticmethod
    def project(K, P):
        P = np.atleast_2d(P)
        if np.any(P[:, 2] <= 1e-3):
            return None
        uv = (P @ K.T)[:, :2] / P[:, 2:3]
        return [tuple(int(round(v)) for v in row) for row in uv]

    def annotate(self, img, K):
        h = img.shape[0]
        tf = self.lookup(self.sensors_frame)
        if tf is None:
            self.banner(img, 'Waiting for FG pose (camera -> ndi)...', (0, 165, 255))
            return img
        R, t = tf

        # NDI origin axes on the FG face (5 cm)
        axes = np.array([[0, 0, 0], [0.05, 0, 0], [0, 0.05, 0], [0, 0, 0.05]]) @ R.T + t
        uv = self.project(K, axes)
        if uv:
            for i, col in ((1, (0, 0, 255)), (2, (0, 255, 0)), (3, (255, 0, 0))):
                cv2.arrowedLine(img, uv[0], uv[i], col, 2, cv2.LINE_AA, tipLength=0.2)
            cv2.putText(img, 'NDI origin', (uv[0][0] + 6, uv[0][1] - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)

        # reconstructed guidewire (drawn under the sensors)
        if self.path is not None and len(self.path) > 1 and time.time() - self.path_t < 1.0:
            ptf = tf if self.path_frame == self.sensors_frame else self.lookup(self.path_frame)
            if ptf is not None:
                Pc = self.path @ ptf[0].T + ptf[1]
                Pc = Pc[Pc[:, 2] > 1e-3]
                if len(Pc) > 1:
                    uv = np.round((Pc @ K.T)[:, :2] / Pc[:, 2:3]).astype(np.int32)
                    cv2.polylines(img, [uv.reshape(-1, 1, 2)], False, (0, 0, 0), 5, cv2.LINE_AA)
                    cv2.polylines(img, [uv.reshape(-1, 1, 2)], False, (255, 220, 50), 3,
                                  cv2.LINE_AA)

        stale = self.sensors is None or time.time() - self.sensors_t > 1.0
        if self.sensors is None:
            self.banner(img, 'Waiting for EMT sensors (/emts/trackers_pose_ndi)...',
                        (0, 165, 255))
            return img

        placed = []   # label rectangles already drawn (to avoid overlaps)
        n_ok = 0
        for i, (p, Rs) in enumerate(self.sensors):
            if not (np.all(np.isfinite(p)) and np.all(np.isfinite(Rs))):
                continue                                 # sensor not tracked
            n_ok += 1
            k = self.rank.get(i, i) if self.rank else i   # position along the wire
            col = (128, 128, 128) if stale else SENSOR_COLOURS[k % len(SENSOR_COLOURS)]
            tip = p + Rs[:, 2] * self.arrow_len          # sensor +Z = wire tangent
            uv = self.project(K, np.array([p, tip]) @ R.T + t)
            if not uv:
                continue
            (u, v), tip_uv = uv
            cv2.arrowedLine(img, (u, v), tip_uv, col, 2, cv2.LINE_AA, tipLength=0.3)
            cv2.circle(img, (u, v), 8, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(img, (u, v), 6, col, -1, cv2.LINE_AA)
            cv2.putText(img, str(k + 1), (u - 4, v + 4), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, (0, 0, 0), 1, cv2.LINE_AA)
            name = f'S{k + 1} {SENSOR_NAMES[k]}' if self.rank and k < 3 else f'S{k + 1}'
            self.label(img, name, (u + 12, v - 6), col, placed, anchor=(u, v))

        self.banner(img, 'EMT sensors (stale > 1 s)' if stale else
                    f'{n_ok}/{len(self.sensors)} EMT sensors tracked',
                    (128, 128, 128) if stale else (0, 255, 0))
        cv2.putText(img, 'blue line: guidewire | arrows: sensor +Z | axes: NDI X red, Y green, Z blue',
                    (8, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1,
                    cv2.LINE_AA)
        return img

    @staticmethod
    def label(img, s, org, col, placed, anchor):
        """Text on a dark box; moved down until it doesn't overlap `placed`."""
        font, scale, th = cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1
        (w, h), base = cv2.getTextSize(s, font, scale, th)
        x, y = org
        x = min(max(x, 2), img.shape[1] - w - 6)
        pad = 3

        def rect(yy):
            return (x - pad, yy - h - pad, x + w + pad, yy + base + pad)

        def overlaps(r):
            return any(not (r[2] < q[0] or r[0] > q[2] or r[3] < q[1] or r[1] > q[3])
                       for q in placed)

        y = max(y, h + 28)
        while overlaps(rect(y)) and y < img.shape[0] - 30:
            y += h + 2 * pad + 2
        r = rect(y)
        placed.append(r)
        cv2.line(img, anchor, (r[0], (r[1] + r[3]) // 2), col, 1, cv2.LINE_AA)
        sub = img[max(r[1], 0):r[3], max(r[0], 0):r[2]]
        sub[:] = (sub * 0.3).astype(np.uint8)            # darken behind the text
        cv2.rectangle(img, (r[0], r[1]), (r[2], r[3]), col, 1)
        cv2.putText(img, s, (x, y), font, scale, col, th, cv2.LINE_AA)

    def banner(self, img, s, col):
        cv2.rectangle(img, (0, 0), (img.shape[1], 24), (0, 0, 0), -1)
        cv2.putText(img, s, (8, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)

    def publish_info(self, K, shape):
        from sensor_msgs.msg import CameraInfo
        info = CameraInfo()
        info.header.stamp = self.get_clock().now().to_msg()
        info.header.frame_id = self.camera_frame
        info.height, info.width = shape[:2]
        info.k = [float(v) for v in K.flatten()]
        info.p = [K[0, 0], 0.0, K[0, 2], 0.0, 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 0.0, 1.0, 0.0]
        info.p = [float(v) for v in info.p]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        self.info_pub.publish(info)

    def publish(self, img, pub=None):
        pub = pub or self.pub
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.camera_frame
        msg.height, msg.width = img.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = img.shape[1] * 3
        msg.data = img.tobytes()
        pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CamImageAnnotator()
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
