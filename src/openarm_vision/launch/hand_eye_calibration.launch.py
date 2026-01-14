#!/usr/bin/env python3
"""
Launch hand-eye calibration system
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare arguments
    robot_arm_arg = DeclareLaunchArgument(
        'robot_arm',
        default_value='left',
        description='Which arm to use (left or right)'
    )

    marker_size_arg = DeclareLaunchArgument(
        'marker_size',
        default_value='0.05',
        description='ArUco marker size in meters'
    )

    marker_id_arg = DeclareLaunchArgument(
        'marker_id',
        default_value='0',
        description='ArUco marker ID to track'
    )

    # NOTE: Camera publishing is handled by joint_state_subscriber
    # The joint_state_subscriber node (from openarm_joint_state_pkg) publishes:
    # - /camera/color/image_raw
    # - /camera/depth/image_raw
    # - /camera/color/camera_info
    #
    # Make sure to run: ros2 run openarm_joint_state_pkg joint_state_subscriber
    # before launching this file.

    # Hand-eye calibration node
    calibration_node = Node(
        package='openarm_vision',
        executable='hand_eye_calibration',
        name='hand_eye_calibration',
        output='screen',
        parameters=[{
            'marker_type': 'aruco',
            'marker_size': LaunchConfiguration('marker_size'),
            'marker_id': LaunchConfiguration('marker_id'),
            'aruco_dict': 'DICT_6X6_250',
            'robot_base_frame': 'base_link',
            'end_effector_frame': 'openarm_left_hand_tcp',  # Will be set based on robot_arm
            'camera_frame': 'camera_link',
            'min_samples': 5,
            'save_file': 'hand_eye_calibration.yaml',
        }]
    )

    # RViz for visualization
    rviz_config = PathJoinSubstitution([
        FindPackageShare('openarm_vision'),
        'config',
        'calibration.rviz'
    ])

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )

    return LaunchDescription([
        robot_arm_arg,
        marker_size_arg,
        marker_id_arg,
        calibration_node,
        # rviz_node,  # Uncomment if you have RViz config
    ])
