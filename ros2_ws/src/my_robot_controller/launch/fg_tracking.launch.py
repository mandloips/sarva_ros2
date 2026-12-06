"""Field generator tracked by the camera (FoundationPose) + raw NDI sensors.

    fg_pose_tracker.py (FoundationPose) --TCP :65433--> fg_pose_receiver
        TF camera_color_optical_frame -> fg, -> ndi ; /fg_model (FG mesh)
    ndi_sensor_det.py --TCP :64432--> emt_receiver --> /emts/trackers_pose
        ndi_frame_relay --> /emts/trackers_pose_ndi (frame 'ndi')

    /emts/trackers_pose_ndi -> kalman_filter -> curve_fitting
        -> /shape/guidewire, /shape/sensors, /shape/path  (real-time shape)
    Sensor spacing/order: ros2 run my_robot_controller sensor_calibration
    (guidewire held straight); curve_fitting reloads it automatically.

RViz is FG-centric: fixed frame 'ndi' (centre of the FG's visible face), so
the FG sits at the origin and the camera (camera_marker) and the raw sensors
are shown relative to it.

Usage:
    ros2 launch my_robot_controller fg_tracking.launch.py
Then start fg_pose_tracker.py and ndi_sensor_det.py.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'my_robot_controller'


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory(PKG), 'rviz', 'fg_tracking.rviz')

    def node(executable, **kwargs):
        return Node(package=PKG, executable=executable,
                    output='screen', emulate_tty=True, **kwargs)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz'),

        node('emt_receiver'),
        node('ndi_frame_relay'),
        node('fg_pose_receiver'),
        # Real-time shape sensing (metres, NDI frame):
        #   /emts/trackers_pose_ndi -> kalman_filter -> curve_fitting -> /shape/*
        node('kalman_filter', parameters=[{
            'input_topic': '/emts/trackers_pose_ndi',
            'output_topic': '/emts/trackers_pose_filtered',
            # tuned to the measured live noise: 0.003-0.04 mm position,
            # 0.004-0.014 deg axis (Aurora, still) -> <0.12 mm error at 50 mm/s
            'position_meas_std': 0.00003,    # m
            'position_accel_std': 0.1,       # m/s^2
            'orientation_meas_std': 0.0003,
            'orientation_process_std': 0.3}]),
        node('curve_fitting', parameters=[{
            'input_topic': '/emts/trackers_pose_filtered',
            'marker_topic': '/shape/guidewire',
            'position_scale': 1.0,           # metres
            'line_width': 0.003,             # m
            'publish_map_tf': False}]),

        # CALIBRATE button in RViz (+ /shape/calibrate service); writes the
        # calibration file that curve_fitting reloads automatically
        node('sensor_calibration', parameters=[{'mode': 'button'}]),
        node('calibration_gui'),      # on-screen CALIBRATE button window

        node('camera_marker'),
        node('cam_cloud_receiver'),   # camera 3D view -> /camera/points
        node('cam_image_annotator'),  # camera 2D view + sensors -> /camera/image_annotated

        # camera_link (x forward, z up) -> optical frame (z forward, y down)
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='camera_optical_tf',
             arguments=['--roll', '-1.5707963', '--yaw', '-1.5707963',
                        '--frame-id', 'camera_link',
                        '--child-frame-id', 'camera_color_optical_frame']),

        # Display frame for RViz: FG upright at the origin.
        #   +X = out of the FG face (towards the sensors/camera)
        #   +Z = up (opposite NDI +X, which points down in the camera image)
        #   +Y = completes the right-handed frame (= -NDI Y)
        # Rotation = 180 deg about (1, 0, -1)/sqrt(2) in the ndi frame.
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='fg_view_tf',
             arguments=['--qx', '0.70710678', '--qy', '0', '--qz', '-0.70710678',
                        '--qw', '0', '--frame-id', 'ndi',
                        '--child-frame-id', 'fg_view']),

        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', rviz_config], output='screen',
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
