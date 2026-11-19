"""Inicia o rastreador e publica a pose manual do Kinect em base_link."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    calibration = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros2_kinect_openni'),
                'launch',
                'static_camera_to_robot_tf.launch.py',
            )
        )
    )
    tracker = Node(
        package='ros2_kinect_openni',
        executable='nite2_tracker',
        output='screen',
        on_exit=Shutdown(reason='Rastreador Kinect encerrado'),
    )
    return LaunchDescription([calibration, tracker])
