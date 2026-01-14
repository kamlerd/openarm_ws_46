#!/usr/bin/env python3
"""
Automated calibration launch file
Runs complete calibration sequence automatically
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, TimerAction, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Arguments
    robot_arm_arg = DeclareLaunchArgument(
        'robot_arm',
        default_value='left',
        description='Which arm to use'
    )

    marker_size_arg = DeclareLaunchArgument(
        'marker_size',
        default_value='0.05',
        description='Marker size in meters'
    )

    # Hand-eye calibration node
    calibration_node = Node(
        package='openarm_vision',
        executable='hand_eye_calibration',
        name='hand_eye_calibration',
        output='screen',
        parameters=[{
            'marker_type': 'aruco',
            'marker_size': LaunchConfiguration('marker_size'),
            'marker_id': 0,
            'aruco_dict': 'DICT_6X6_250',
            'robot_base_frame': 'base_link',
            'end_effector_frame': 'openarm_left_hand_tcp',
            'camera_frame': 'camera_link',
            'min_samples': 5,
            'save_file': 'hand_eye_calibration.yaml',
        }]
    )

    # Calibration helper (delayed start to ensure calibration node is ready)
    calibration_helper = TimerAction(
        period=5.0,  # Wait 5 seconds
        actions=[
            Node(
                package='openarm_vision',
                executable='calibration_helper',
                name='calibration_helper',
                output='screen',
                parameters=[{
                    'robot_arm': LaunchConfiguration('robot_arm'),
                }]
            )
        ]
    )

    return LaunchDescription([
        robot_arm_arg,
        marker_size_arg,
        calibration_node,
        calibration_helper,
    ])
