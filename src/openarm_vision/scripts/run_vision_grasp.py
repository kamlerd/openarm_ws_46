#!/usr/bin/env python3
"""
Complete Vision-Guided Grasp Pipeline
Calibration → Detection → Grasping

This script orchestrates the entire workflow:
1. Hand-eye calibration (if needed)
2. Object detection
3. Vision-guided grasping
"""

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseStamped
import time
import os


class VisionGraspOrchestrator(Node):
    """Orchestrates the complete vision grasp pipeline"""

    def __init__(self):
        super().__init__('vision_grasp_orchestrator')

        # Parameters
        self.declare_parameter('skip_calibration', False)
        self.declare_parameter('calibration_file', '/home/fw/desktop/openarm_ws/hand_eye_calibration.yaml')
        self.declare_parameter('wait_for_detection_time', 5.0)

        self.skip_calibration = self.get_parameter('skip_calibration').value
        self.calibration_file = self.get_parameter('calibration_file').value
        self.wait_time = self.get_parameter('wait_for_detection_time').value

        # Service clients
        self.calibration_load_client = self.create_client(
            Trigger, '/calibration/load'
        )
        self.grasp_start_client = self.create_client(
            Trigger, '/grasp/start'
        )

        # Track detection
        self.detection_received = False
        self.detection_sub = self.create_subscription(
            PoseStamped,
            '/banana_pose_vision',
            self.detection_callback,
            10
        )

        self.get_logger().info('Vision grasp orchestrator initialized')

    def detection_callback(self, msg):
        """Track when object is detected"""
        if not self.detection_received:
            self.get_logger().info(f'✓ Detection callback received! Position: ({msg.pose.position.x:.3f}, {msg.pose.position.y:.3f}, {msg.pose.position.z:.3f})')
        self.detection_received = True

    def check_calibration(self):
        """Check if calibration file exists"""
        if os.path.exists(self.calibration_file):
            self.get_logger().info(f'✓ Calibration file found: {self.calibration_file}')
            return True
        else:
            self.get_logger().warn(f'✗ Calibration file not found: {self.calibration_file}')
            return False

    def load_calibration(self):
        """Load existing calibration"""
        if not self.calibration_load_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Calibration load service not available')
            return False

        self.get_logger().info('Loading calibration...')
        request = Trigger.Request()
        future = self.calibration_load_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() is None:
            self.get_logger().error('Failed to load calibration')
            return False

        response = future.result()
        if response.success:
            self.get_logger().info(f'✓ {response.message}')
        else:
            self.get_logger().error(f'✗ {response.message}')

        return response.success

    def wait_for_detection(self):
        """Wait for object to be detected"""
        self.get_logger().info('Waiting for object detection...')
        self.detection_received = False

        start_time = time.time()

        while time.time() - start_time < self.wait_time:
            # 先处理消息
            rclpy.spin_once(self, timeout_sec=0.1)

            # 检查是否收到检测
            if self.detection_received:
                self.get_logger().info('✓ Object detected!')
                return True

        self.get_logger().error('✗ Object detection timeout')
        return False

    def start_grasp(self):
        """Start grasp pipeline"""
        if not self.grasp_start_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Grasp service not available')
            return False

        self.get_logger().info('Starting grasp pipeline...')
        request = Trigger.Request()
        future = self.grasp_start_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() is None:
            self.get_logger().error('Failed to start grasp')
            return False

        response = future.result()
        if response.success:
            self.get_logger().info(f'✓ {response.message}')
        else:
            self.get_logger().error(f'✗ {response.message}')

        return response.success

    def run_pipeline(self):
        """Execute complete pipeline"""
        self.get_logger().info('='*70)
        self.get_logger().info('Vision-Guided Grasp Pipeline')
        self.get_logger().info('='*70)

        # Step 1: Calibration
        if not self.skip_calibration:
            self.get_logger().info('\n[Step 1/3] Hand-Eye Calibration')
            self.get_logger().info('-'*70)

            if self.check_calibration():
                if not self.load_calibration():
                    self.get_logger().error('Failed to load calibration')
                    self.get_logger().info('\nPlease run auto_calibration.py first:')
                    self.get_logger().info('  python3 auto_calibration.py')
                    return False
            else:
                self.get_logger().error('No calibration file found')
                self.get_logger().info('\nPlease run calibration first:')
                self.get_logger().info('  1. Launch calibration node:')
                self.get_logger().info('     ros2 run openarm_vision hand_eye_calibration')
                self.get_logger().info('  2. Run auto calibration:')
                self.get_logger().info('     python3 auto_calibration.py')
                return False
        else:
            self.get_logger().info('[Step 1/3] Skipping calibration (using fixed TF)')

        # Step 2: Object Detection
        self.get_logger().info('\n[Step 2/3] Object Detection')
        self.get_logger().info('-'*70)

        if not self.wait_for_detection():
            self.get_logger().error('Object detection failed')
            self.get_logger().info('\nMake sure:')
            self.get_logger().info('  1. Object detector is running')
            self.get_logger().info('  2. Object is visible to camera')
            self.get_logger().info('  3. HSV parameters are correct')
            return False

        # Step 3: Grasping
        self.get_logger().info('\n[Step 3/3] Vision-Guided Grasping')
        self.get_logger().info('-'*70)

        if not self.start_grasp():
            self.get_logger().error('Failed to start grasp pipeline')
            return False

        # Monitor grasp execution (blocks until complete)
        self.get_logger().info('Grasp pipeline is running...')
        self.get_logger().info('(Check grasp pipeline logs for progress)')

        # Wait for completion (you may want to add a more sophisticated monitoring)
        time.sleep(30.0)  # Typical grasp takes ~20-30 seconds

        self.get_logger().info('\n' + '='*70)
        self.get_logger().info('Pipeline execution complete!')
        self.get_logger().info('='*70)

        return True


def main(args=None):
    rclpy.init(args=args)
    node = VisionGraspOrchestrator()

    try:
        # Wait for nodes to initialize
        time.sleep(2.0)

        # Run pipeline
        success = node.run_pipeline()

        if success:
            node.get_logger().info('\n✓ Vision grasp pipeline completed successfully!')
        else:
            node.get_logger().error('\n✗ Pipeline failed. Check logs for details.')

    except KeyboardInterrupt:
        node.get_logger().info('\nPipeline interrupted by user')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
