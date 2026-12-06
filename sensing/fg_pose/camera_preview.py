#!/usr/bin/env python3
"""Live RealSense preview (colour + depth side by side). Press q / ESC to quit.

Use it to position the field generator in view before running
fg_pose_tracker.py (only one program can use the camera at a time).
"""

import cv2
import numpy as np
import pyrealsense2 as rs

pipe = rs.pipeline()
cfg = rs.config()
cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
profile = pipe.start(cfg)
scale = profile.get_device().first_depth_sensor().get_depth_scale()
align = rs.align(rs.stream.color)
cv2.namedWindow('RealSense preview', cv2.WINDOW_NORMAL)

try:
    while True:
        f = align.process(pipe.wait_for_frames())
        c, d = f.get_color_frame(), f.get_depth_frame()
        if not c or not d:
            continue
        color = np.asanyarray(c.get_data())
        depth = np.asanyarray(d.get_data()).astype(np.float32) * scale
        # colour-map 0.1 - 1.0 m
        dn = np.clip((depth - 0.1) / 0.9, 0, 1)
        dvis = cv2.applyColorMap((255 * (1 - dn)).astype(np.uint8), cv2.COLORMAP_JET)
        dvis[depth <= 0] = 0
        h, w = depth.shape
        z = depth[h // 2, w // 2]
        cv2.drawMarker(color, (w // 2, h // 2), (0, 255, 0), cv2.MARKER_CROSS, 20, 2)
        cv2.putText(color, f'centre depth: {z:.3f} m   (q: quit)', (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imshow('RealSense preview', np.hstack([color, dvis]))
        if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
            break
finally:
    pipe.stop()
    cv2.destroyAllWindows()
