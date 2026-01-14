#!/usr/bin/env python3
"""
Automatic Hand-Eye Calibration Script
Moves robot through multiple poses and collects calibration samples
"""

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
import numpy as np
import time


class AutoCalibration(Node):
    """Automatic hand-eye calibration"""

    def __init__(self):
        super().__init__('auto_calibration')

        # Calibration poses (joint positions)
        # 修改后的标定姿态：机械臂末端接近桌面，在相机俯视视野中
        # Modified calibration poses: Keep end-effector CLOSE to table, in camera's downward view
        #
        # 重要参数说明 / Key Parameters:
        #   - 桌面高度 / Table top: Z = 0.30m
        #   - 相机高度 / Camera height: Z = 0.62m，俯视向下 / looking downward
        #   - 目标工作空间 / Target workspace:
        #     X: 0.30~0.40 (table center)
        #     Y: -0.15~0.15
        #     Z: 0.32~0.38 (CLOSE to table, within camera's best view)
        #   - Joint2 关键：更负的值 = 手臂更低 / More negative joint2 = lower arm
        #
        # 关键修正：joint4 控制末端高度，joint4 = -1.0 最佳
        # 所有姿态的 joint4 固定为 -1.0，确保末端在相机俯视范围内
        # 其他关节略微变化以覆盖不同角度
        self.calibration_poses = [
            # Pose 1: 中心 / Center
            [-1.25, -0.3, 0.0, -1.0, 0.0, 0.1, 0.0],
            # Pose 2: 略微左侧 / Slightly left
            [-1.1, -0.3, 0.2, -1.0, 0.15, 0.1, 0.1],
            # Pose 3: 略微右侧 / Slightly right
            [-1.4, -0.3, -0.2, -1.0, -0.15, 0.1, -0.1],
            # Pose 4: 前方 / Forward
            [-1.2, -0.35, 0.1, -1.0, 0.1, 0.05, 0.05],
            # Pose 5: 旋转变化 / Rotation variation
            [-1.3, -0.28, 0.15, -1.0, -0.1, 0.12, 0.15],
            # Pose 6: 另一个角度 / Another angle
            [-1.15, -0.32, -0.15, -1.0, 0.12, 0.08, -0.08],
            # Pose 7: 稍后位置 / Slightly back
            [-1.35, -0.3, 0.08, -1.0, 0.08, 0.11, 0.08],
            # Pose 8: 最后变化 / Final variation
            [-1.22, -0.31, -0.12, -1.0, -0.08, 0.09, -0.06],
        ]

        self.current_joint_positions = None
        self.joint_names = [f'openarm_left_joint{i}' for i in range(1, 8)]

        # Service clients
        self.capture_client = self.create_client(Trigger, '/calibration/capture_sample')
        self.compute_client = self.create_client(Trigger, '/calibration/compute')
        self.save_client = self.create_client(Trigger, '/calibration/save')

        # Joint state publisher
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Joint state subscriber (to verify movement)
        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.get_logger().info('Auto calibration initialized')
        self.get_logger().info(f'Will collect {len(self.calibration_poses)} samples')

    def joint_state_callback(self, msg):
        """Track current joint positions"""
        self.current_joint_positions = dict(zip(msg.name, msg.position))

    def move_to_joint_positions(self, positions, timeout=5.0):
        """Move robot to specified joint positions"""
        self.get_logger().info(f'Moving to position: {positions}')

        # Publish joint state command
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = positions

        # Publish repeatedly for smooth motion
        start_time = time.time()
        rate = self.create_rate(50)  # 50 Hz

        while time.time() - start_time < timeout:
            msg.header.stamp = self.get_clock().now().to_msg()
            self.joint_pub.publish(msg)
            rate.sleep()

        # Wait for motion to settle
        time.sleep(1.0)
        self.get_logger().info('Movement complete')
        return True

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
        self.get_logger().info('Starting Automatic Hand-Eye Calibration')
        self.get_logger().info('='*60)

        # Wait for services to be ready
        self.get_logger().info('Waiting for calibration services...')
        if not self.capture_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Calibration services not available')
            return False

        time.sleep(2.0)

        # Collect samples at each pose
        successful_samples = 0
        for i, pose in enumerate(self.calibration_poses):
            self.get_logger().info(f'\n--- Sample {i+1}/{len(self.calibration_poses)} ---')

            # Move to calibration pose
            if not self.move_to_joint_positions(pose):
                self.get_logger().error(f'Failed to move to pose {i+1}')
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

        self.get_logger().info('='*60)
        self.get_logger().info('✓ Automatic calibration completed successfully!')
        self.get_logger().info('='*60)

        return True


def main(args=None):
    rclpy.init(args=args)
    node = AutoCalibration()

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


if __name__ == '__main__':
    main()
