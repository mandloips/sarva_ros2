"""Launch the live SARVA shape-sensing pipeline.

    emt_receiver   (TCP :64432) --> /emts/trackers_pose --+
                                                         +--> sensor_pose_transformer
    cam3d_receiver (TCP :65432) --> /emts/fiducial_pose --+            |
                                                          /emts/trackers_pose_a
                                                                       |
                                                                 kalman_filter
                                                                       |
                                                         /emts/trackers_pose_filtered
                                                                       |
                                                                 curve_fitting --> /catheter_visual

Usage:
    ros2 launch my_robot_controller sarva_pipeline.launch.py
    ros2 launch my_robot_controller sarva_pipeline.launch.py rviz:=false rig_model:=false

Start the NDI and 3D camera Python systems after this launch, so their TCP
clients find the receivers listening.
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
        get_package_share_directory(PKG), 'rviz', 'sarva.rviz')

    use_rviz = LaunchConfiguration('rviz')
    use_rig_model = LaunchConfiguration('rig_model')

    def node(executable, **kwargs):
        return Node(package=PKG, executable=executable,
                    output='screen', emulate_tty=True, **kwargs)

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz with the SARVA display config'),
        DeclareLaunchArgument(
            'rig_model', default_value='true',
            description='Publish the experimental rig STL (stl_viewer)'),

        # Sensor inputs
        node('emt_receiver'),
        node('cam3d_receiver'),

        # Processing
        node('sensor_pose_transformer'),
        node('kalman_filter'),
        node('curve_fitting'),

        # Visualization
        node('stl_viewer', condition=IfCondition(use_rig_model)),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', rviz_config], output='screen',
             condition=IfCondition(use_rviz)),
    ])
