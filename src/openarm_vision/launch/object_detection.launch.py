#!/usr/bin/env python3
"""
Launch object detection system
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Declare arguments
    object_name_arg = DeclareLaunchArgument(
        'object_name',
        default_value='banana',
        description='Name of object to detect'
    )

    detection_method_arg = DeclareLaunchArgument(
        'detection_method',
        default_value='hsv',
        description='Detection method (hsv, template, yolo)'
    )

    use_camera_arg = DeclareLaunchArgument(
        'use_camera',
        default_value='true',
        description='Launch RealSense camera'
    )

    # Get config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('openarm_vision'),
        'config',
        'object_detection.yaml'
    ])

    # Optionally launch camera
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('openarm_vision'),
                'launch',
                'realsense.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('use_camera'))
    )

    # Object detector node
    detector_node = Node(
        package='openarm_vision',
        executable='object_detector',
        name='object_detector',
        output='screen',
        parameters=[
            config_file,
            {
                'object_name': LaunchConfiguration('object_name'),
                'detection_method': LaunchConfiguration('detection_method'),
            }
        ]
    )

    return LaunchDescription([
        object_name_arg,
        detection_method_arg,
        use_camera_arg,
        realsense_launch,
        detector_node,
    ])
