#!/usr/bin/env python3
"""
Complete Vision-Guided Grasp System Launch File
Launches all necessary nodes in a single command
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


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

    # Get config file path
    config_file = PathJoinSubstitution([
        FindPackageShare('openarm_vision'),
        'config',
        'object_detection.yaml'
    ])

    # 1. MuJoCo Simulation & Camera (joint_state_subscriber)
    # This node publishes:
    # - /joint_states
    # - /camera/color/image_raw
    # - /camera/depth/image_raw
    # - /camera/color/camera_info
    # - /banana_pose (ground truth)
    joint_state_node = Node(
        package='openarm_joint_state_pkg',
        executable='joint_state_subscriber',
        name='joint_state_subscriber',
        output='screen',
        emulate_tty=True,
    )

    # 2. Hand-Eye Calibration Node
    # Provides calibration services and loads existing calibration
    calibration_node = Node(
        package='openarm_vision',
        executable='hand_eye_calibration',
        name='hand_eye_calibration',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'marker_type': 'aruco',
            'marker_size': 0.05,
            'marker_id': 0,
            'aruco_dict': 'DICT_6X6_250',
            'robot_base_frame': 'base_link',
            'end_effector_frame': 'openarm_left_hand_tcp',
            'camera_frame': 'camera_link',
            'min_samples': 5,
            'save_file': 'hand_eye_calibration.yaml',
        }]
    )

    # 3. Object Detector Node
    # Detects objects using HSV color segmentation and depth
    detector_node = Node(
        package='openarm_vision',
        executable='object_detector',
        name='object_detector',
        output='screen',
        emulate_tty=True,
        parameters=[
            config_file,
            {
                'object_name': LaunchConfiguration('object_name'),
                'detection_method': 'hsv',
            }
        ]
    )

    # 4. Vision Grasp Pipeline Node
    # Executes vision-guided grasping
    grasp_pipeline_node = Node(
        package='openarm_vision',
        executable='vision_grasp_pipeline',
        name='vision_grasp_pipeline',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'robot_arm': LaunchConfiguration('robot_arm'),
            'object_name': LaunchConfiguration('object_name'),
            'detection_pose_topic': '/banana_pose_vision',
            'base_frame': 'base_link',
            'camera_frame': 'camera_link',
            'detection_timeout': 5.0,
            'pre_grasp_offset': 0.10,
            'lift_height': 0.15,
            'place_position': [0.35, -0.25, 0.35],
            'gripper_open_pos': 0.035,
            'gripper_close_pos': 0.015,
            'approach_velocity': 0.05,
        }]
    )

    return LaunchDescription([
        robot_arm_arg,
        object_name_arg,
        joint_state_node,
        calibration_node,
        detector_node,
        grasp_pipeline_node,
    ])
