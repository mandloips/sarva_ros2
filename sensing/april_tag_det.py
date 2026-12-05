#!/usr/bin/env python3

import argparse
import numpy as np
import cv2
import pyrealsense2 as rs

from pupil_apriltags import Detector

import socket
import json


# ==============================================================
# Rotation matrix → Euler angles
# ==============================================================

def rotation_matrix_to_euler(R):
    """
    Convert rotation matrix to roll, pitch, yaw in degrees.
    XYZ convention.
    """

    sy = np.sqrt(
        R[0, 0] ** 2 +
        R[1, 0] ** 2
    )

    singular = sy < 1e-6

    if not singular:

        roll = np.arctan2(
            R[2, 1],
            R[2, 2]
        )

        pitch = np.arctan2(
            -R[2, 0],
            sy
        )

        yaw = np.arctan2(
            R[1, 0],
            R[0, 0]
        )

    else:

        roll = np.arctan2(
            -R[1, 2],
            R[1, 1]
        )

        pitch = np.arctan2(
            -R[2, 0],
            sy
        )

        yaw = 0

    return np.degrees([
        roll,
        pitch,
        yaw
    ])


# ==============================================================
# Rotation matrix → ROS quaternion
# ==============================================================

def rotation_matrix_to_quaternion(R):
    """
    Convert rotation matrix to quaternion.

    ROS format:
        x, y, z, w
    """

    trace = np.trace(R)

    if trace > 0:

        s = 2.0 * np.sqrt(
            trace + 1.0
        )

        qw = 0.25 * s

        qx = (
            R[2, 1] -
            R[1, 2]
        ) / s

        qy = (
            R[0, 2] -
            R[2, 0]
        ) / s

        qz = (
            R[1, 0] -
            R[0, 1]
        ) / s

    elif (
        R[0, 0] > R[1, 1]
        and
        R[0, 0] > R[2, 2]
    ):

        s = 2.0 * np.sqrt(
            1.0 +
            R[0, 0] -
            R[1, 1] -
            R[2, 2]
        )

        qw = (
            R[2, 1] -
            R[1, 2]
        ) / s

        qx = 0.25 * s

        qy = (
            R[0, 1] +
            R[1, 0]
        ) / s

        qz = (
            R[0, 2] +
            R[2, 0]
        ) / s

    elif R[1, 1] > R[2, 2]:

        s = 2.0 * np.sqrt(
            1.0 +
            R[1, 1] -
            R[0, 0] -
            R[2, 2]
        )

        qw = (
            R[0, 2] -
            R[2, 0]
        ) / s

        qx = (
            R[0, 1] +
            R[1, 0]
        ) / s

        qy = 0.25 * s

        qz = (
            R[1, 2] +
            R[2, 1]
        ) / s

    else:

        s = 2.0 * np.sqrt(
            1.0 +
            R[2, 2] -
            R[0, 0] -
            R[1, 1]
        )

        qw = (
            R[1, 0] -
            R[0, 1]
        ) / s

        qx = (
            R[0, 2] +
            R[2, 0]
        ) / s

        qy = (
            R[1, 2] +
            R[2, 1]
        ) / s

        qz = 0.25 * s

    q = np.array([
        qx,
        qy,
        qz,
        qw
    ])

    # Normalize quaternion
    q = q / np.linalg.norm(q)

    return q


# ==============================================================
# Send data to ROS 2 TCP receiver
# ==============================================================

def send_to_ros(
    sock,
    positions,
    rotations,
    tag_ids
):
    """
    Send AprilTag poses to the ROS 2 TCP receiver.

    positions:
        list of [x, y, z] in meters

    rotations:
        list of [qx, qy, qz, qw]

    tag_ids:
        corresponding AprilTag IDs
    """

    payload = {
        "positions": positions,
        "rotations": rotations,
        "type": ["tracked"] * len(positions),
        "ids": tag_ids
    }

    message = json.dumps(payload) + "\n"

    sock.sendall(
        message.encode("utf-8")
    )


# ==============================================================
# Main
# ==============================================================

def main():

    parser = argparse.ArgumentParser(
        description=(
            "AprilTag pose estimation on RealSense D405"
        )
    )

    parser.add_argument(
        "--tag-size",
        type=float,
        required=True,
        help=(
            "Side length of the black square "
            "of the tag, in meters."
        )
    )

    parser.add_argument(
        "--family",
        type=str,
        default="tag36h11",
        help=(
            "AprilTag family "
            "(default: tag36h11)"
        )
    )

    parser.add_argument(
        "--width",
        type=int,
        default=640
    )

    parser.add_argument(
        "--height",
        type=int,
        default=480
    )

    parser.add_argument(
        "--fps",
        type=int,
        default=30
    )

    parser.add_argument(
        "--no-display",
        action="store_true",
        help=(
            "Run headless "
            "(no cv2 window), just print poses."
        )
    )

    args = parser.parse_args()

    # ==========================================================
    # Connect to ROS 2 TCP receiver
    # ==========================================================

    ros_socket = socket.socket(
        socket.AF_INET,
        socket.SOCK_STREAM
    )

    ros_socket.connect(
        ("localhost", 65432)
    )

    print(
        "Connected to ROS 2 receiver"
    )

    # ==========================================================
    # RealSense setup
    # ==========================================================

    pipeline = rs.pipeline()

    config = rs.config()

    config.enable_stream(
        rs.stream.color,
        args.width,
        args.height,
        rs.format.bgr8,
        args.fps
    )

    config.enable_stream(
        rs.stream.depth,
        args.width,
        args.height,
        rs.format.z16,
        args.fps
    )

    profile = pipeline.start(
        config
    )

    align = rs.align(
        rs.stream.color
    )

    # ==========================================================
    # Camera intrinsics
    # ==========================================================

    color_stream = (
        profile
        .get_stream(rs.stream.color)
        .as_video_stream_profile()
    )

    intr = color_stream.get_intrinsics()

    fx = intr.fx
    fy = intr.fy
    cx = intr.ppx
    cy = intr.ppy

    camera_params = (
        fx,
        fy,
        cx,
        cy
    )

    print(
        f"Color intrinsics: "
        f"fx={fx:.2f} "
        f"fy={fy:.2f} "
        f"cx={cx:.2f} "
        f"cy={cy:.2f}"
    )

    # ==========================================================
    # AprilTag detector
    # ==========================================================

    detector = Detector(
        families=args.family,
        nthreads=4,
        quad_decimate=1.0,
        quad_sigma=0.0,
        refine_edges=1,
        decode_sharpening=0.25,
        debug=0
    )

    # ==========================================================
    # Main loop
    # ==========================================================

    try:

        while True:

            # --------------------------------------------------
            # Get frames
            # --------------------------------------------------

            frames = pipeline.wait_for_frames()

            frames = align.process(
                frames
            )

            color_frame = (
                frames.get_color_frame()
            )

            depth_frame = (
                frames.get_depth_frame()
            )

            if (
                not color_frame
                or
                not depth_frame
            ):
                continue

            # --------------------------------------------------
            # Convert image to NumPy
            # --------------------------------------------------

            color_image = np.asanyarray(
                color_frame.get_data()
            )

            gray = cv2.cvtColor(
                color_image,
                cv2.COLOR_BGR2GRAY
            )

            # --------------------------------------------------
            # Detect AprilTags
            # --------------------------------------------------

            detections = detector.detect(
                gray,
                estimate_tag_pose=True,
                camera_params=camera_params,
                tag_size=args.tag_size
            )

            # --------------------------------------------------
            # Store poses of detected tags
            # --------------------------------------------------

            tag_poses = {}

            for det in detections:

                # ONLY track ID 3 and ID 13
                if det.tag_id not in [3, 13]:
                    continue

                t = (
                    det.pose_t.flatten()
                )

                R = det.pose_R

                tag_poses[det.tag_id] = (
                    R,
                    t
                )

            # ==================================================
            # ID 3 is the reference frame
            # ==================================================

            positions = []
            rotations = []
            tag_ids = []

            if 3 in tag_poses:

                R3, t3 = tag_poses[3]

                # Inverse rotation of ID 3
                R3_inv = R3.T

                # --------------------------------------------------
                # IMPORTANT:
                #
                # Always process ID 3 first, then ID 13.
                #
                # This allows the receiver to know:
                #
                #     poses[0] = ID 3
                #     poses[1] = ID 13
                #
                # --------------------------------------------------

                for tag_id in [3, 13]:

                    if tag_id not in tag_poses:
                        continue

                    Ri, ti = tag_poses[tag_id]

                    # --------------------------------------------------
                    # Pose of Tag i relative to Tag 3
                    #
                    # R_relative = R_3^T R_i
                    #
                    # t_relative = R_3^T (t_i - t_3)
                    # --------------------------------------------------

                    R_relative = (
                        R3_inv @ Ri
                    )

                    t_relative = (
                        R3_inv @ (ti - t3)
                    )

                    # --------------------------------------------------
                    # Convert rotation directly to quaternion
                    #
                    # NO additional rotation.
                    # --------------------------------------------------

                    qx, qy, qz, qw = (
                        rotation_matrix_to_quaternion(
                            R_relative
                        )
                    )

                    # --------------------------------------------------
                    # RAW RELATIVE POSITION
                    #
                    # det.pose_t is in meters.
                    #
                    # No 51 mm offset.
                    # No multiplication by 1000.
                    # No additional transformation.
                    # --------------------------------------------------

                    positions.append([
                        float(t_relative[0]),
                        float(t_relative[1]),
                        float(t_relative[2])
                    ])

                    rotations.append([
                        float(qx),
                        float(qy),
                        float(qz),
                        float(qw)
                    ])

                    tag_ids.append(
                        int(tag_id)
                    )

                    # --------------------------------------------------
                    # Debug output
                    # --------------------------------------------------

                    roll, pitch, yaw = (
                        rotation_matrix_to_euler(
                            R_relative
                        )
                    )

                    print(
                        f"Tag {tag_id} wrt Tag 3 | "
                        f"pos = "
                        f"("
                        f"{t_relative[0]:+.4f}, "
                        f"{t_relative[1]:+.4f}, "
                        f"{t_relative[2]:+.4f}"
                        f") m | "
                        f"rpy = "
                        f"("
                        f"{roll:+.1f}, "
                        f"{pitch:+.1f}, "
                        f"{yaw:+.1f}"
                        f") | "
                        f"quaternion = "
                        f"("
                        f"{qx:+.6f}, "
                        f"{qy:+.6f}, "
                        f"{qz:+.6f}, "
                        f"{qw:+.6f}"
                        f")"
                    )

                # --------------------------------------------------
                # Send data to ROS only if at least one tag exists
                # --------------------------------------------------

                if len(positions) > 0:

                    send_to_ros(
                        ros_socket,
                        positions,
                        rotations,
                        tag_ids
                    )

            else:

                print(
                    "Tag 3 not detected"
                )

            # ==================================================
            # Display
            # ==================================================

            if not args.no_display:

                for det in detections:

                    # Only display ID 3 and ID 13
                    if det.tag_id not in [3, 13]:
                        continue

                    corners = (
                        det.corners.astype(int)
                    )

                    # --------------------------------------------------
                    # Draw tag outline
                    # --------------------------------------------------

                    for i in range(4):

                        p1 = tuple(
                            corners[i]
                        )

                        p2 = tuple(
                            corners[
                                (i + 1) % 4
                            ]
                        )

                        cv2.line(
                            color_image,
                            p1,
                            p2,
                            (0, 255, 0),
                            2
                        )

                    # --------------------------------------------------
                    # Draw center
                    # --------------------------------------------------

                    cx_px = int(
                        det.center[0]
                    )

                    cy_px = int(
                        det.center[1]
                    )

                    cv2.circle(
                        color_image,
                        (cx_px, cy_px),
                        4,
                        (0, 0, 255),
                        -1
                    )

                    # --------------------------------------------------
                    # Draw ID
                    # --------------------------------------------------

                    cv2.putText(
                        color_image,
                        f"id:{det.tag_id}",
                        (
                            corners[0][0],
                            corners[0][1] - 10
                        ),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (255, 255, 0),
                        2
                    )

                cv2.imshow(
                    "AprilTag Pose - D405",
                    color_image
                )

                if (
                    cv2.waitKey(1) & 0xFF
                    == ord("q")
                ):
                    break

    finally:

        pipeline.stop()

        ros_socket.close()

        cv2.destroyAllWindows()


# ==============================================================
# Entry point
# ==============================================================

if __name__ == "__main__":
    main()