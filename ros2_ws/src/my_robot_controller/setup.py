import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'my_robot_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    # stl_viewer.py lives at the package root (outside the Python module),
    # so it is installed as a top-level module to expose it via `ros2 run`.
    py_modules=['stl_viewer'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.stl')),
        (os.path.join('share', package_name, 'data'), glob('data/*.csv')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='priyansh',
    maintainer_email='priyansh@todo.todo',
    description='SARVA shape sensing: receives NDI EMT sensor and 3D camera '
                'poses, transforms and filters them, and reconstructs the '
                'catheter shape for visualization in RViz.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # --- Live sensing pipeline ---
            'emt_receiver = my_robot_controller.emt_receiver:main',
            'cam3d_receiver = my_robot_controller.cam3d_receiver:main',
            'sensor_pose_transformer = '
            'my_robot_controller.sensor_pose_transformer:main',
            'kalman_filter = my_robot_controller.kalman_filter:main',
            'curve_fitting = my_robot_controller.curve_fitting:main',
            'sensor_calibration = my_robot_controller.sensor_calibration:main',
            'calibration_gui = my_robot_controller.calibration_gui:main',
            'stl_viewer = stl_viewer:main',
            # --- Camera FG tracking (FoundationPose) ---
            'fg_pose_receiver = my_robot_controller.fg_pose_receiver:main',
            'ndi_frame_relay = my_robot_controller.ndi_frame_relay:main',
            'camera_marker = my_robot_controller.camera_marker:main',
            'cam_cloud_receiver = my_robot_controller.cam_cloud_receiver:main',
            'cam_image_annotator = my_robot_controller.cam_image_annotator:main',
            # --- Recorded / simulated data sources ---
            'data_receiver = my_robot_controller.data_receiver:main',
            'tcp_receiver = my_robot_controller.tcp_receiver:main',
            'noise_generator = my_robot_controller.noise_generator:main',
            'ground_truth = my_robot_controller.ground_truth:main',
            # --- Tutorial nodes ---
            'test_node = my_robot_controller.my_first_node:main',
            'draw_circle = my_robot_controller.draw_circle:main',
        ],
    },
)
