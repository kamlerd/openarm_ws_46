#!/usr/bin/env python3
"""
Hand-Eye Calibration Helper Script
Automates the calibration process by moving robot through predefined poses
"""

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from pymoveit2 import MoveIt2
import time


class CalibrationHelper(Node):
    """
    Automated calibration helper that moves robot through predefined poses
    and captures calibration samples
    """

    def __init__(self):
        super().__init__('calibration_helper')

        self.declare_parameter('robot_arm', 'left')
        robot_arm = self.get_parameter('robot_arm').value

        # Define joint names directly (instead of using pymoveit2.robots.openarm)
        self.joint_names = [f'openarm_{robot_arm}_joint{i}' for i in range(1, 8)]

        # MoveIt2 interface
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=self.joint_names,
            base_link_name='base_link',
            end_effector_name=f'openarm_{robot_arm}_hand_tcp',
            group_name=f'{robot_arm}_arm'
        )

        # Service clients
        self.capture_client = self.create_client(Trigger, '/calibration/capture_sample')
        self.compute_client = self.create_client(Trigger, '/calibration/compute')
        self.save_client = self.create_client(Trigger, '/calibration/save')

        # Predefined calibration poses (joint angles)
        # These poses ensure good coverage of the workspace
        self.calibration_poses = [
            # Pose 1: Center, moderate height
            [-1.2, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0],
            # Pose 2: Left side
            [-0.8, 0.5, 0.0, 1.8, 0.0, 0.5, 0.0],
            # Pose 3: Right side
            [-1.5, -0.5, 0.0, 2.2, 0.0, -0.5, 0.0],
            # Pose 4: High position
            [-1.0, 0.0, 0.5, 1.5, 0.0, 0.0, 0.0],
            # Pose 5: Low position
            [-1.4, 0.0, -0.3, 2.3, 0.0, 0.0, 0.0],
            # Pose 6: Rotated
            [-1.2, 0.3, 0.0, 2.0, 0.0, 0.0, 0.7],
            # Pose 7: Different orientation
            [-1.0, 0.0, 0.0, 2.0, 0.5, 0.0, 0.0],
            # Pose 8: Far position
            [-0.6, 0.0, 0.0, 1.6, 0.0, 0.0, 0.0],
        ]

        self.get_logger().info('Calibration helper initialized')

    def run_calibration(self):
        """Execute automated calibration sequence"""
        self.get_logger().info('Starting automated calibration...')
        self.get_logger().info(f'Will capture {len(self.calibration_poses)} samples')

        # Wait for services
        self.get_logger().info('Waiting for calibration services...')
        if not self.capture_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Calibration service not available')
            return False

        successful_captures = 0

        for i, pose in enumerate(self.calibration_poses):
            self.get_logger().info(f'\n--- Capturing sample {i+1}/{len(self.calibration_poses)} ---')

            # Move to pose
            self.get_logger().info('Moving to calibration pose...')
            try:
                self.moveit2.move_to_configuration(
                    joint_positions=pose,
                    joint_names=self.joint_names,
                    tolerance=0.01
                )
                self.moveit2.wait_until_executed()
            except Exception as e:
                self.get_logger().error(f'Failed to move to pose: {str(e)}')
                continue

            # Wait for motion to settle
            time.sleep(2.0)

            # Capture sample
            self.get_logger().info('Capturing calibration sample...')
            request = Trigger.Request()
            future = self.capture_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

            if future.result() and future.result().success:
                self.get_logger().info(f'✓ Sample {i+1} captured: {future.result().message}')
                successful_captures += 1
            else:
                msg = future.result().message if future.result() else 'Timeout'
                self.get_logger().warn(f'✗ Failed to capture sample {i+1}: {msg}')

            time.sleep(1.0)

        # Compute calibration
        self.get_logger().info(f'\n--- Computing calibration from {successful_captures} samples ---')
        if successful_captures < 5:
            self.get_logger().error('Not enough samples! Need at least 5.')
            return False

        request = Trigger.Request()
        future = self.compute_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        if future.result() and future.result().success:
            self.get_logger().info(f'✓ Calibration computed:\n{future.result().message}')
        else:
            self.get_logger().error('✗ Failed to compute calibration')
            return False

        # Save calibration
        self.get_logger().info('\n--- Saving calibration ---')
        future = self.save_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() and future.result().success:
            self.get_logger().info(f'✓ {future.result().message}')
            self.get_logger().info('\n=== Calibration completed successfully! ===')
            return True
        else:
            self.get_logger().error('✗ Failed to save calibration')
            return False


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationHelper()

    try:
        # Wait a bit for system to initialize
        time.sleep(2.0)

        # Run calibration
        success = node.run_calibration()

        if success:
            print('\n' + '='*60)
            print('CALIBRATION COMPLETED SUCCESSFULLY!')
            print('='*60)
            print('Next steps:')
            print('1. Check hand_eye_calibration.yaml for results')
            print('2. Verify calibration by running object detection')
            print('3. Test with vision grasp pipeline')
            print('='*60)
        else:
            print('\n' + '='*60)
            print('CALIBRATION FAILED')
            print('='*60)
            print('Please check:')
            print('- ArUco marker is visible and attached to end-effector')
            print('- Camera is working and publishing images')
            print('- Marker size parameter matches physical marker')
            print('='*60)

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
