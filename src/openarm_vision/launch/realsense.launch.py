#!/usr/bin/env python3
"""
Launch RealSense D435 camera driver
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Declare arguments
    camera_frame_arg = DeclareLaunchArgument(
        'camera_frame',
        default_value='camera_link',
        description='Camera frame ID'
    )

    width_arg = DeclareLaunchArgument(
        'width',
        default_value='640',
        description='Image width'
    )

    height_arg = DeclareLaunchArgument(
        'height',
        default_value='480',
        description='Image height'
    )

    fps_arg = DeclareLaunchArgument(
        'fps',
        default_value='30',
        description='Frame rate'
    )

    # RealSense driver node
    realsense_node = Node(
        package='openarm_vision',
        executable='realsense_driver',
        name='realsense_driver',
        output='screen',
        parameters=[{
            'camera_frame': LaunchConfiguration('camera_frame'),
            'width': LaunchConfiguration('width'),
            'height': LaunchConfiguration('height'),
            'fps': LaunchConfiguration('fps'),
            'enable_depth': True,
            'enable_color': True,
            'enable_pointcloud': True,
            'publish_rate': 30.0,
        }]
    )

    return LaunchDescription([
        camera_frame_arg,
        width_arg,
        height_arg,
        fps_arg,
        realsense_node,
    ])
