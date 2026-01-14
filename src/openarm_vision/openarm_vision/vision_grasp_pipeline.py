#!/usr/bin/env python3
"""
Vision-Guided Grasp Pipeline
Integrates object detection, pose estimation, and MoveIt motion planning
for complete pick-and-place operations
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, Pose
from control_msgs.action import GripperCommand
from std_srvs.srv import Trigger
import tf2_ros
import tf2_geometry_msgs
from pymoveit2 import MoveIt2
import numpy as np
from enum import Enum
import time


class GraspState(Enum):
    """Grasp pipeline states"""
    IDLE = 0
    DETECTING = 1
    PLANNING = 2
    APPROACHING = 3
    GRASPING = 4
    LIFTING = 5
    PLACING = 6
    RELEASING = 7
    RETURNING = 8
    SUCCESS = 9
    FAILED = 10


class VisionGraspPipeline(Node):
    """
    Complete vision-guided grasp pipeline
    """

    def __init__(self):
        super().__init__('vision_grasp_pipeline')

        # Parameters
        self.declare_parameter('robot_arm', 'left')  # 'left' or 'right'
        self.declare_parameter('object_name', 'banana')
        self.declare_parameter('detection_pose_topic', '/banana_pose_vision')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('detection_timeout', 5.0)
        self.declare_parameter('pre_grasp_offset', 0.10)  # 10cm before object
        self.declare_parameter('lift_height', 0.15)  # Lift 15cm after grasp
        self.declare_parameter('place_position', [0.3, -0.3, 0.3])  # Place location
        self.declare_parameter('gripper_open_pos', 0.035)
        self.declare_parameter('gripper_close_pos', 0.015)
        self.declare_parameter('approach_velocity', 0.05)  # m/s for Cartesian approach

        # Get parameters
        self.robot_arm = self.get_parameter('robot_arm').value
        self.object_name = self.get_parameter('object_name').value
        self.detection_topic = self.get_parameter('detection_pose_topic').value
        self.base_frame = self.get_parameter('base_frame').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.detection_timeout = self.get_parameter('detection_timeout').value
        self.pre_grasp_offset = self.get_parameter('pre_grasp_offset').value
        self.lift_height = self.get_parameter('lift_height').value
        self.place_position = self.get_parameter('place_position').value
        self.gripper_open = self.get_parameter('gripper_open_pos').value
        self.gripper_close = self.get_parameter('gripper_close_pos').value
        self.approach_vel = self.get_parameter('approach_velocity').value

        # Setup arm and gripper names
        if self.robot_arm == 'left':
            self.arm_group = 'left_arm'
            self.hand_group = 'left_hand'
            self.ee_frame = 'openarm_left_hand_tcp'
            self.gripper_controller = '/left_hand_controller/gripper_cmd'
            self.joint_names = [f'openarm_left_joint{i}' for i in range(1, 8)]
            # Home position for left arm
            self.home_position = [-1.2497, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0]
        else:
            self.arm_group = 'right_arm'
            self.hand_group = 'right_hand'
            self.ee_frame = 'openarm_right_hand_tcp'
            self.gripper_controller = '/right_hand_controller/gripper_cmd'
            self.joint_names = [f'openarm_right_joint{i}' for i in range(1, 8)]
            # Home position for right arm
            self.home_position = [-1.2497, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0]

        # State
        self.state = GraspState.IDLE
        self.target_pose = None
        self.last_detection_time = None

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # MoveIt2 interface
        self.get_logger().info('Initializing MoveIt2 interface...')
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=self.joint_names,
            base_link_name=self.base_frame,
            end_effector_name=self.ee_frame,
            group_name=self.arm_group
        )

        # Gripper action client
        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            self.gripper_controller
        )

        # Services
        self.start_grasp_srv = self.create_service(
            Trigger,
            '/grasp/start',
            self.start_grasp_callback
        )
        self.stop_grasp_srv = self.create_service(
            Trigger,
            '/grasp/stop',
            self.stop_grasp_callback
        )

        # Subscriber for object pose
        self.pose_sub = self.create_subscription(
            PoseStamped,
            self.detection_topic,
            self.object_pose_callback,
            10
        )

        self.get_logger().info('Vision grasp pipeline initialized')
        self.get_logger().info(f'Robot arm: {self.robot_arm}')
        self.get_logger().info(f'Target object: {self.object_name}')
        self.get_logger().info('Services:')
        self.get_logger().info('  /grasp/start - Start grasp pipeline')
        self.get_logger().info('  /grasp/stop - Stop pipeline')

    def object_pose_callback(self, msg):
        """Receive detected object pose"""
        self.target_pose = msg
        self.last_detection_time = self.get_clock().now()

    def start_grasp_callback(self, request, response):
        """Service to start grasp pipeline"""
        if self.state != GraspState.IDLE:
            response.success = False
            response.message = f'Pipeline already running (state: {self.state.name})'
            return response

        self.get_logger().info('Starting grasp pipeline...')
        self.state = GraspState.DETECTING

        # Run pipeline in separate thread to avoid blocking
        # ROS 2 Humble 不支持 oneshot 参数，需要手动销毁定时器
        def run_once():
            self.run_pipeline()
            if hasattr(self, '_pipeline_timer'):
                self._pipeline_timer.cancel()

        self._pipeline_timer = self.create_timer(0.1, run_once)

        response.success = True
        response.message = 'Grasp pipeline started'
        return response

    def stop_grasp_callback(self, request, response):
        """Service to stop pipeline"""
        self.get_logger().info('Stopping pipeline...')
        self.state = GraspState.IDLE
        response.success = True
        response.message = 'Pipeline stopped'
        return response

    def run_pipeline(self):
        """
        主抓取流程执行 / Main Grasp Pipeline Execution

        完整抓取流程 / Complete Grasp Sequence:
        1. 检测物体 (等待视觉检测结果) / Detect object (wait for vision detection)
        2. 变换坐标 (相机坐标系 -> 基座坐标系) / Transform coordinates (camera frame -> base frame)
        3. 移动到Home位置 / Move to home position
        4. 打开夹爪 / Open gripper
        5. 移动到预抓取位置 (物体上方) / Move to pre-grasp position (above object)
        6. 笛卡尔线性接近物体 / Cartesian linear approach to object
        7. 闭合夹爪 / Close gripper
        8. 抬升物体 / Lift object
        9. 移动到放置位置 / Move to place position
        10. 释放物体 / Release object
        11. 返回Home / Return to home

        状态机 / State Machine:
        IDLE -> DETECTING -> PLANNING -> APPROACHING -> GRASPING ->
        LIFTING -> PLACING -> RELEASING -> RETURNING -> SUCCESS/FAILED -> IDLE
        """
        try:
            # ========== 步骤1: 检测物体 / Step 1: Detect Object ==========
            if not self.detect_object():
                self.state = GraspState.FAILED
                self.get_logger().error('Object detection failed')
                return

            # ========== 步骤2: 坐标变换到基座坐标系 / Step 2: Transform Pose to Base Frame ==========
            # 使用TF将物体位姿从相机坐标系变换到基座坐标系
            # Use TF to transform object pose from camera frame to base frame
            target_pose_base = self.transform_pose_to_base(self.target_pose)
            if target_pose_base is None:
                self.state = GraspState.FAILED
                self.get_logger().error('Failed to transform pose to base frame')
                return

            # ========== 步骤3: 移动到Home位置 / Step 3: Move to Home Position ==========
            self.get_logger().info('Moving to home position...')
            if not self.move_to_named_pose('home'):
                self.state = GraspState.FAILED
                return

            # ========== 步骤4: 打开夹爪 / Step 4: Open Gripper ==========
            self.get_logger().info('Opening gripper...')
            if not self.control_gripper(self.gripper_open):
                self.state = GraspState.FAILED
                return

            # ========== 步骤5: 移动到预抓取位置 / Step 5: Move to Pre-Grasp Position ==========
            self.state = GraspState.PLANNING
            pre_grasp_pose = self.compute_pre_grasp_pose(target_pose_base)
            self.get_logger().info('Moving to pre-grasp position...')
            if not self.move_to_pose(pre_grasp_pose):
                self.state = GraspState.FAILED
                return

            # ========== 步骤6: 笛卡尔接近物体 / Step 6: Cartesian Approach to Object ==========
            # 使用笛卡尔线性运动从预抓取位置接近物体
            # Use Cartesian linear motion to approach object from pre-grasp position
            self.state = GraspState.APPROACHING
            self.get_logger().info('Approaching object...')
            if not self.cartesian_approach(target_pose_base):
                self.state = GraspState.FAILED
                return

            # ========== 步骤7: 闭合夹爪 / Step 7: Close Gripper ==========
            self.state = GraspState.GRASPING
            self.get_logger().info('Closing gripper...')
            time.sleep(0.5)  # 抓取前短暂停顿 / Brief pause before grasping
            if not self.control_gripper(self.gripper_close):
                self.state = GraspState.FAILED
                return

            time.sleep(1.0)  # 等待抓取稳定 / Wait for grasp to stabilize

            # ========== 步骤8: 抬升物体 / Step 8: Lift Object ==========
            self.state = GraspState.LIFTING
            self.get_logger().info('Lifting object...')
            if not self.lift_object(self.lift_height):
                self.state = GraspState.FAILED
                return

            # ========== 步骤9: 移动到放置位置 / Step 9: Move to Place Position ==========
            self.state = GraspState.PLACING
            place_pose = self.create_place_pose()
            self.get_logger().info('Moving to place position...')
            if not self.move_to_pose(place_pose):
                self.state = GraspState.FAILED
                return

            # ========== 步骤10: 释放物体 / Step 10: Release Object ==========
            self.state = GraspState.RELEASING
            self.get_logger().info('Releasing object...')
            if not self.control_gripper(self.gripper_open):
                self.state = GraspState.FAILED
                return

            time.sleep(0.5)

            # ========== 步骤11: 返回Home / Step 11: Return to Home ==========
            self.state = GraspState.RETURNING
            self.get_logger().info('Returning to home...')
            if not self.move_to_named_pose('home'):
                self.state = GraspState.FAILED
                return

            # ========== 成功! / Success! ==========
            self.state = GraspState.SUCCESS
            self.get_logger().info('Grasp pipeline completed successfully!')

        except Exception as e:
            self.state = GraspState.FAILED
            self.get_logger().error(f'Pipeline error: {str(e)}')

        finally:
            # 重置为空闲状态 / Reset to idle state
            time.sleep(1.0)
            self.state = GraspState.IDLE

    def detect_object(self):
        """Wait for object detection"""
        self.get_logger().info(f'Waiting for {self.object_name} detection...')

        start_time = self.get_clock().now()
        while rclpy.ok():
            if self.target_pose is not None:
                # Check if detection is recent
                time_since_detection = (self.get_clock().now() - self.last_detection_time).nanoseconds / 1e9
                if time_since_detection < 1.0:  # Detection within last second
                    self.get_logger().info('Object detected!')
                    return True

            # Check timeout
            elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
            if elapsed > self.detection_timeout:
                self.get_logger().error('Detection timeout')
                return False

            time.sleep(0.1)

        return False

    def transform_pose_to_base(self, pose_stamped):
        """
        将位姿从相机坐标系变换到基座坐标系
        Transform Pose from Camera Frame to Base Frame

        TF坐标变换 / TF Coordinate Transformation:

        坐标系关系 / Frame Relationship:
        base_link <- (hand-eye calibration) <- camera_link <- (detection) <- object

        变换链 / Transform Chain:
        1. object在camera_link中的位姿 (来自物体检测)
           Object pose in camera_link (from object detection)
        2. camera_link到base_link的变换 (来自手眼标定)
           camera_link to base_link transform (from hand-eye calibration)
        3. 结果：object在base_link中的位姿 (用于运动规划)
           Result: Object pose in base_link (for motion planning)

        使用TF2库自动处理变换 / Use TF2 library to handle transform automatically
        """
        try:
            # 等待变换 / Wait for transform
            # 从基座坐标系到物体坐标系的变换
            # Transform from base frame to object's frame
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,              # 目标坐标系 / Target frame
                pose_stamped.header.frame_id, # 源坐标系 / Source frame
                rclpy.time.Time(),            # 最新时间 / Latest time
                timeout=rclpy.duration.Duration(seconds=2.0)
            )

            # 变换位姿 / Transform pose
            # TF2自动处理旋转和平移的组合
            # TF2 automatically handles rotation and translation composition
            pose_base = tf2_geometry_msgs.do_transform_pose_stamped(
                pose_stamped,  # 输入位姿（相机坐标系）/ Input pose (camera frame)
                transform      # 变换矩阵 / Transform matrix
            )

            self.get_logger().info(
                f'Object pose in base frame: '
                f'({pose_base.pose.position.x:.3f}, '
                f'{pose_base.pose.position.y:.3f}, '
                f'{pose_base.pose.position.z:.3f})'
            )

            return pose_base

        except Exception as e:
            self.get_logger().error(f'Transform error: {str(e)}')
            return None

    def compute_pre_grasp_pose(self, grasp_pose):
        """Compute pre-grasp pose (offset before object)"""
        pre_grasp = PoseStamped()
        pre_grasp.header = grasp_pose.header

        # Move back along approach direction (negative Z in gripper frame)
        # For simplicity, offset along Z-axis of base frame
        pre_grasp.pose.position.x = grasp_pose.pose.position.x
        pre_grasp.pose.position.y = grasp_pose.pose.position.y
        pre_grasp.pose.position.z = grasp_pose.pose.position.z + self.pre_grasp_offset

        # Keep same orientation
        pre_grasp.pose.orientation = grasp_pose.pose.orientation

        return pre_grasp

    def create_place_pose(self):
        """Create pose for placing object"""
        place_pose = PoseStamped()
        place_pose.header.frame_id = self.base_frame
        place_pose.header.stamp = self.get_clock().now().to_msg()

        place_pose.pose.position.x = self.place_position[0]
        place_pose.pose.position.y = self.place_position[1]
        place_pose.pose.position.z = self.place_position[2]

        # Default orientation (gripper pointing down)
        place_pose.pose.orientation.x = 0.0
        place_pose.pose.orientation.y = 1.0
        place_pose.pose.orientation.z = 0.0
        place_pose.pose.orientation.w = 0.0

        return place_pose

    def move_to_named_pose(self, pose_name):
        """Move to a named pose (e.g., 'home')"""
        try:
            # Currently only support 'home' pose
            if pose_name == 'home':
                joint_positions = self.home_position
            else:
                self.get_logger().error(f'Unknown pose: {pose_name}')
                return False

            self.moveit2.move_to_configuration(
                joint_positions=joint_positions,
                joint_names=self.joint_names,
                tolerance=0.01
            )
            self.moveit2.wait_until_executed()
            return True
        except Exception as e:
            self.get_logger().error(f'Failed to move to {pose_name}: {str(e)}')
            return False

    def move_to_pose(self, pose_stamped):
        """Move end-effector to target pose"""
        try:
            self.moveit2.move_to_pose(
                position=[
                    pose_stamped.pose.position.x,
                    pose_stamped.pose.position.y,
                    pose_stamped.pose.position.z
                ],
                quat_xyzw=[
                    pose_stamped.pose.orientation.x,
                    pose_stamped.pose.orientation.y,
                    pose_stamped.pose.orientation.z,
                    pose_stamped.pose.orientation.w
                ],
                tolerance_position=0.01,
                tolerance_orientation=0.1
            )
            self.moveit2.wait_until_executed()
            return True
        except Exception as e:
            self.get_logger().error(f'Failed to move to pose: {str(e)}')
            return False

    def cartesian_approach(self, target_pose):
        """Approach object with Cartesian linear motion"""
        try:
            # Get current pose
            current_transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.ee_frame,
                rclpy.time.Time()
            )

            # Create waypoints for Cartesian path
            waypoints = []

            # Start from current position
            start_pose = Pose()
            start_pose.position.x = current_transform.transform.translation.x
            start_pose.position.y = current_transform.transform.translation.y
            start_pose.position.z = current_transform.transform.translation.z
            start_pose.orientation = current_transform.transform.rotation
            waypoints.append(start_pose)

            # End at target position
            waypoints.append(target_pose.pose)

            # Execute Cartesian path
            self.moveit2.compute_cartesian_path(
                waypoints=waypoints,
                max_step=0.01,  # 1cm steps
                jump_threshold=0.0
            )
            self.moveit2.execute()
            self.moveit2.wait_until_executed()

            return True

        except Exception as e:
            self.get_logger().error(f'Cartesian approach failed: {str(e)}')
            return False

    def lift_object(self, height):
        """Lift object by specified height"""
        try:
            # Get current pose
            current_transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.ee_frame,
                rclpy.time.Time()
            )

            # Create lifted pose
            lifted_pose = PoseStamped()
            lifted_pose.header.frame_id = self.base_frame
            lifted_pose.header.stamp = self.get_clock().now().to_msg()

            lifted_pose.pose.position.x = current_transform.transform.translation.x
            lifted_pose.pose.position.y = current_transform.transform.translation.y
            lifted_pose.pose.position.z = current_transform.transform.translation.z + height

            lifted_pose.pose.orientation = current_transform.transform.rotation

            # Move to lifted pose
            return self.move_to_pose(lifted_pose)

        except Exception as e:
            self.get_logger().error(f'Failed to lift object: {str(e)}')
            return False

    def control_gripper(self, position):
        """Control gripper to specified position"""
        if not self.gripper_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Gripper action server not available')
            return False

        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = 50.0  # Newtons

        future = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if not future.result():
            self.get_logger().error('Gripper goal rejected')
            return False

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Gripper goal not accepted')
            return False

        # Wait for result
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=10.0)

        return True


def main(args=None):
    rclpy.init(args=args)
    node = VisionGraspPipeline()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
