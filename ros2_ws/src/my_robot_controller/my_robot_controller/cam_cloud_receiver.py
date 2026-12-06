#!/usr/bin/env python3
"""Receive the RealSense point cloud from fg_pose_tracker.py and publish it.

TCP server (default localhost:65434). Each cloud:
    b'PCLD' + uint32 n + n*3 float32 xyz (camera optical frame, m) + n*3 uint8 rgb

Publishes
    /camera/points  sensor_msgs/PointCloud2  (frame: camera_color_optical_frame)
"""

import socket
import struct
import threading

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField

CLOUD_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
]


def recv_exact(conn, n):
    buf = bytearray(n)
    view, got = memoryview(buf), 0
    while got < n:
        k = conn.recv_into(view[got:], n - got)
        if k == 0:
            raise ConnectionError('closed')
        got += k
    return bytes(buf)


class CamCloudReceiver(Node):

    def __init__(self):
        super().__init__('cam_cloud_receiver')
        self.declare_parameter('host', 'localhost')
        self.declare_parameter('port', 65434)
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        self.frame_id = self.get_parameter('frame_id').value
        host = self.get_parameter('host').value
        port = int(self.get_parameter('port').value)

        self.pub = self.create_publisher(PointCloud2, '/camera/points', 2)

        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind((host, port))
        self.server.listen(1)
        self.server.settimeout(1.0)
        self.get_logger().info(f'Point cloud receiver listening on {host}:{port}')
        threading.Thread(target=self.serve, daemon=True).start()

    def serve(self):
        while rclpy.ok():
            try:
                conn, addr = self.server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self.get_logger().info(f'Camera cloud connected from {addr}')
            with conn:
                try:
                    while rclpy.ok():
                        if recv_exact(conn, 4) != b'PCLD':
                            raise ConnectionError('bad header')
                        n = struct.unpack('<I', recv_exact(conn, 4))[0]
                        xyz = np.frombuffer(recv_exact(conn, n * 12), '<f4').reshape(n, 3)
                        rgb = np.frombuffer(recv_exact(conn, n * 3), np.uint8).reshape(n, 3)
                        self.publish(xyz, rgb)
                except (ConnectionError, OSError) as e:
                    self.get_logger().info(f'Camera cloud disconnected ({e})')

    def publish(self, xyz, rgb):
        pts = np.empty(len(xyz), CLOUD_DTYPE)
        pts['x'], pts['y'], pts['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        rgb = rgb.astype(np.uint32)
        pts['rgb'] = (rgb[:, 0] << 16) | (rgb[:, 1] << 8) | rgb[:, 2]

        msg = PointCloud2()
        msg.header.frame_id = self.frame_id   # stamp 0 = use latest TF
        msg.height, msg.width = 1, len(pts)
        msg.fields = FIELDS
        msg.is_bigendian = False
        msg.point_step = CLOUD_DTYPE.itemsize
        msg.row_step = msg.point_step * len(pts)
        msg.is_dense = True
        msg.data = pts.tobytes()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CamCloudReceiver()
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
