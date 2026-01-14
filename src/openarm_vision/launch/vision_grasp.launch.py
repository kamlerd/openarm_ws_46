#!/usr/bin/env python3
"""
Launch complete vision-guided grasp pipeline
Includes camera, object detection, and grasp execution
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
import math


def generate_launch_description():
    # Declare arguments
    robot_arm_arg = DeclareLaunchArgument(
        'robot_arm',
        default_value='left',
        description='Which arm to use (left or right)'
    )

    object_name_arg = DeclareLaunchArgument(
        'object_name',
        default_value='banana',
        description='Name of object to grasp'
    )

    use_simulation_arg = DeclareLaunchArgument(
        'use_simulation',
        default_value='true',
        description='Use simulation camera or real RealSense'
    )

    # Get config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('openarm_vision'),
        'config',
        'object_detection.yaml'
    ])

    # NOTE: Camera publishing is handled by joint_state_subscriber
    # The joint_state_subscriber node (from openarm_joint_state_pkg) publishes:
    # - /camera/color/image_raw
    # - /camera/depth/image_raw
    # - /camera/color/camera_info
    # - /banana_pose (ground truth)
    #
    # Make sure to run: ros2 run openarm_joint_state_pkg joint_state_subscriber
    # before launching this file.
    #
    # Camera TF is automatically published by joint_state_subscriber based on
    # the MuJoCo scene definition (camera mounted on robot body)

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
                'detection_method': 'hsv',
            }
        ]
    )

    # Grasp pipeline node
    grasp_pipeline_node = Node(
        package='openarm_vision',
        executable='vision_grasp_pipeline',
        name='vision_grasp_pipeline',
        output='screen',
        parameters=[{
            'robot_arm': LaunchConfiguration('robot_arm'),
            'object_name': LaunchConfiguration('object_name'),
            'detection_pose_topic': '/banana_pose_vision',  # 使用视觉检测话题
            'base_frame': 'base_link',
            'camera_frame': 'camera_link',
            'detection_timeout': 5.0,
            'pre_grasp_offset': 0.10,
            'lift_height': 0.15,
            'place_position': [0.35, -0.25, 0.35],  # 更靠近桌子中心
            'gripper_open_pos': 0.035,
            'gripper_close_pos': 0.015,
            'approach_velocity': 0.05,
        }]
    )

    return LaunchDescription([
        robot_arm_arg,
        object_name_arg,
        use_simulation_arg,
        detector_node,
        grasp_pipeline_node,
    ])
