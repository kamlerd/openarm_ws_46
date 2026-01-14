#!/usr/bin/env python3
"""
Automatic Hand-Eye Calibration Script - Using Cartesian Coordinates
直接使用末端坐标进行标定，而不是手动调整关节角度
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger
from pymoveit2 import MoveIt2
import numpy as np
import time
from threading import Thread


class AutoCalibration(Node):
    """Automatic hand-eye calibration using end-effector Cartesian positions"""

    def __init__(self):
        super().__init__('auto_calibration')

        # 标定目标位置（末端坐标）/ Calibration target positions (end-effector coordinates)
        #
        # 关键理解 / Key Understanding:
        #   - 桌面高度 / Table top: Z = 0.30m
        #   - 相机高度 / Camera height: Z = 0.62m，向下俯视约45度 / looking downward ~45°
        #   - 香蕉高度 / Banana height: Z = 0.31m（标定时为固定物体）
        #   - **标定高度 / Calibration height: Z = 0.38~0.42m（比香蕉高7-11cm，避免碰撞）**
        #   - ArUco标记在机械臂末端，需要在相机视野内 / ArUco marker on end-effector, must be visible
        #
        # 使用笛卡尔坐标 (x, y, z)，让MoveIt2自动计算关节角度
        # Use Cartesian coordinates (x, y, z), let MoveIt2 calculate joint angles automatically
        #
        self.calibration_positions = [
            # Pose 1: 左前方 / Left front
            [0.38, 0.10, 0.40],
            # Pose 2: 中前方 / Center front
            [0.39, 0.0, 0.39],
            # Pose 3: 左侧 / Left side
            [0.36, 0.12, 0.39],
            # Pose 4: 后中位置 / Back center
            [0.32, 0.0, 0.40],
            # Pose 5: 左后对角 / Left back diagonal
            [0.34, 0.08, 0.38],
            # Pose 6: 左后方 / Left back
            [0.33, 0.09, 0.41],
            # Pose 7: 前方中高 / Front center high
            [0.38, 0.0, 0.41],
            # Pose 8: 左前低 / Left front low
            [0.37, 0.11, 0.38],
            # 新增姿态：增加更多空间覆盖 / New poses: more spatial coverage
            # Pose 9: 左前高 / Left front high
            [0.37, 0.10, 0.42],
            # Pose 10: 中前中间 / Center front middle
            [0.38, 0.0, 0.40],
            # Pose 11: 左侧中间 / Left side middle
            [0.35, 0.10, 0.39],
            # Pose 12: 后左侧 / Back left side
            [0.33, 0.06, 0.40],
        ]

        # 固定方向（夹爪向下）/ Fixed orientation (gripper pointing down)
        # 四元数 [x, y, z, w] / Quaternion [x, y, z, w]
        # 这个方向让夹爪垂直向下，ArUco标记朝上对着相机
        # This orientation makes gripper point down, ArUco marker faces up toward camera
        self.fixed_orientation = [0.0, 1.0, 0.0, 0.0]  # Gripper pointing down

        # 机械臂配置 / Arm configuration
        self.arm_group = "left_arm"
        self.base_link = "base_link"
        self.ee_frame = "openarm_left_hand_tcp"
        self.joint_names = [f'openarm_left_joint{i}' for i in range(1, 8)]

        # Home位置（关节空间）/ Home position (joint space)
        self.home_position = [0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0]

        # MoveIt2初始化 / MoveIt2 initialization
        self.callback_group = ReentrantCallbackGroup()
        self.moveit2 = MoveIt2(
            node=self,
            group_name=self.arm_group,
            joint_names=self.joint_names,
            base_link_name=self.base_link,
            end_effector_name=self.ee_frame,
            callback_group=self.callback_group,
            use_move_group_action=True
        )

        # 规划参数 / Planning parameters
        self.moveit2.allowed_planning_time = 5.0
        self.moveit2.num_planning_attempts = 10
        self.moveit2.max_velocity = 0.3
        self.moveit2.max_acceleration = 0.3

        # Service clients
        self.capture_client = self.create_client(Trigger, '/calibration/capture_sample')
        self.compute_client = self.create_client(Trigger, '/calibration/compute')
        self.save_client = self.create_client(Trigger, '/calibration/save')

        self.get_logger().info('Auto calibration initialized (Cartesian mode)')
        self.get_logger().info(f'Will collect {len(self.calibration_positions)} samples')
        self.get_logger().info('Target positions: Z=0.38~0.42m (7-11cm above banana to avoid collision)')

    def move_to_position(self, position, orientation=None):
        """
        移动到笛卡尔位置 / Move to Cartesian position

        Args:
            position: [x, y, z] 末端坐标 / end-effector coordinates
            orientation: [qx, qy, qz, qw] 四元数方向 / quaternion orientation
        """
        if orientation is None:
            orientation = self.fixed_orientation

        self.get_logger().info(f'Moving to position: {position}')

        try:
            self.moveit2.move_to_pose(
                position=position,
                quat_xyzw=orientation,
                tolerance_position=0.01,
                tolerance_orientation=0.1
            )
            self.moveit2.wait_until_executed()

            # 等待运动稳定 / Wait for motion to settle
            time.sleep(1.0)

            self.get_logger().info('Movement complete')
            return True

        except Exception as e:
            self.get_logger().error(f'Failed to move to position: {str(e)}')
            return False

    def move_to_home(self):
        """移动到Home位置 / Move to home position"""
        self.get_logger().info('Moving to home position...')
        try:
            self.moveit2.move_to_configuration(self.home_position)
            self.moveit2.wait_until_executed()
            time.sleep(1.0)
            return True
        except Exception as e:
            self.get_logger().error(f'Failed to move to home: {str(e)}')
            return False

    def capture_sample(self):
        """Capture calibration sample at current pose"""
        if not self.capture_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Capture service not available')
            return False

        request = Trigger.Request()
        future = self.capture_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() is None:
            self.get_logger().error('Capture service call failed')
            return False

        response = future.result()
        if response.success:
            self.get_logger().info(f'✓ {response.message}')
        else:
            self.get_logger().error(f'✗ {response.message}')

        return response.success

    def compute_calibration(self):
        """Compute calibration from collected samples"""
        if not self.compute_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Compute service not available')
            return False

        self.get_logger().info('Computing calibration...')
        request = Trigger.Request()
        future = self.compute_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        if future.result() is None:
            self.get_logger().error('Compute service call failed')
            return False

        response = future.result()
        if response.success:
            self.get_logger().info('✓ Calibration computed successfully!')
            self.get_logger().info(response.message)
        else:
            self.get_logger().error(f'✗ {response.message}')

        return response.success

    def save_calibration(self):
        """Save calibration to file"""
        if not self.save_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Save service not available')
            return False

        self.get_logger().info('Saving calibration...')
        request = Trigger.Request()
        future = self.save_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() is None:
            self.get_logger().error('Save service call failed')
            return False

        response = future.result()
        if response.success:
            self.get_logger().info(f'✓ {response.message}')
        else:
            self.get_logger().error(f'✗ {response.message}')

        return response.success

    def run_calibration(self):
        """Run complete automatic calibration"""
        self.get_logger().info('='*60)
        self.get_logger().info('Starting Automatic Hand-Eye Calibration (Cartesian Mode)')
        self.get_logger().info('='*60)

        # Wait for services to be ready
        self.get_logger().info('Waiting for calibration services...')
        if not self.capture_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Calibration services not available')
            return False

        time.sleep(2.0)

        # Move to home first
        self.get_logger().info('Moving to home position...')
        if not self.move_to_home():
            self.get_logger().error('Failed to move to home')
            return False

        # Collect samples at each pose
        successful_samples = 0
        for i, position in enumerate(self.calibration_positions):
            self.get_logger().info(f'\n--- Sample {i+1}/{len(self.calibration_positions)} ---')

            # Move to calibration position
            if not self.move_to_position(position):
                self.get_logger().error(f'Failed to move to position {i+1}')
                continue

            # Capture sample
            if self.capture_sample():
                successful_samples += 1
            else:
                self.get_logger().warn(f'Failed to capture sample {i+1}')

            time.sleep(0.5)

        # Check if we have enough samples
        if successful_samples < 5:
            self.get_logger().error(f'Only collected {successful_samples} samples, need at least 5')
            return False

        self.get_logger().info(f'\n✓ Collected {successful_samples} samples')

        # Compute calibration
        if not self.compute_calibration():
            return False

        # Save calibration
        if not self.save_calibration():
            return False

        # Return to home
        self.move_to_home()

        self.get_logger().info('='*60)
        self.get_logger().info('✓ Automatic calibration completed successfully!')
        self.get_logger().info('='*60)

        return True


def main(args=None):
    rclpy.init(args=args)
    node = AutoCalibration()

    # 多线程执行器（MoveIt2需要）/ Multi-threaded executor (required for MoveIt2)
    executor = rclpy.executors.MultiThreadedExecutor(4)
    executor.add_node(node)
    spin_thread = Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        # Wait a bit for everything to initialize
        time.sleep(2.0)

        # Run calibration
        success = node.run_calibration()

        if success:
            node.get_logger().info('\nCalibration successful! You can now use the system.')
        else:
            node.get_logger().error('\nCalibration failed. Please check the logs.')

    except KeyboardInterrupt:
        node.get_logger().info('Calibration interrupted by user')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join()


if __name__ == '__main__':
    main()
