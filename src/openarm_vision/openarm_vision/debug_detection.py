#!/usr/bin/env python3
"""
Debug tool for vision detection system
Helps diagnose why object detection is not working
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import numpy as np


class DetectionDebugger(Node):
    def __init__(self):
        super().__init__('detection_debugger')

        self.bridge = CvBridge()
        self.latest_image = None
        self.detection_received = False

        # Subscribe to camera image
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            10
        )

        # Subscribe to detection result
        self.detection_sub = self.create_subscription(
            PoseStamped,
            '/banana_pose_vision',  # 使用视觉检测话题
            self.detection_callback,
            10
        )

        # Create timer to print status
        self.timer = self.create_timer(2.0, self.status_callback)

        self.get_logger().info('=' * 60)
        self.get_logger().info('Detection Debugger Started')
        self.get_logger().info('=' * 60)

    def image_callback(self, msg):
        """Process incoming image"""
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')

    def detection_callback(self, msg):
        """Detection result received"""
        self.detection_received = True
        self.get_logger().info(f'✓ Detection received: [{msg.pose.position.x:.3f}, '
                              f'{msg.pose.position.y:.3f}, {msg.pose.position.z:.3f}]')

    def status_callback(self):
        """Print diagnostic status"""
        self.get_logger().info('--- Status Check ---')

        # Check if image is being received
        if self.latest_image is None:
            self.get_logger().error('✗ NO IMAGE RECEIVED from /camera/color/image_raw')
            self.get_logger().info('  → Check if mujoco_camera_bridge is running')
            self.get_logger().info('  → Run: ros2 topic hz /camera/color/image_raw')
            return
        else:
            h, w = self.latest_image.shape[:2]
            self.get_logger().info(f'✓ Image received: {w}x{h}')

        # Check detection
        if not self.detection_received:
            self.get_logger().warn('✗ NO DETECTION from /banana_pose_vision')
            self.get_logger().info('  → Analyzing image for yellow banana...')
            self.analyze_image()
        else:
            self.get_logger().info('✓ Detection working!')
            self.detection_received = False  # Reset for next check

    def analyze_image(self):
        """Analyze image for banana-colored regions"""
        if self.latest_image is None:
            return

        # Convert to HSV
        hsv = cv2.cvtColor(self.latest_image, cv2.COLOR_BGR2HSV)

        # Yellow banana range
        lower_yellow = np.array([20, 100, 100])
        upper_yellow = np.array([30, 255, 255])

        # Create mask
        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)
        yellow_pixels = np.sum(mask > 0)
        total_pixels = mask.shape[0] * mask.shape[1]
        yellow_percent = (yellow_pixels / total_pixels) * 100

        self.get_logger().info(f'  Yellow pixels: {yellow_pixels} ({yellow_percent:.2f}%)')

        if yellow_pixels < 100:
            self.get_logger().error('  ✗ Almost no yellow detected!')
            self.get_logger().info('  → Banana might not be in camera view')
            self.get_logger().info('  → Or banana texture is not yellow in simulation')
            self.sample_colors()
        elif yellow_pixels < 1000:
            self.get_logger().warn('  ⚠ Very little yellow detected (need >1000 pixels)')
            self.get_logger().info('  → Banana might be too far or too small')
            self.sample_colors()
        else:
            self.get_logger().info('  ✓ Sufficient yellow detected')

            # Find contours
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                largest = max(contours, key=cv2.contourArea)
                area = cv2.contourArea(largest)
                self.get_logger().info(f'  Largest contour area: {area:.0f} pixels')

                if area < 1000:
                    self.get_logger().warn('  ⚠ Contour too small (need >1000)')
                else:
                    self.get_logger().info('  ✓ Contour size OK')
            else:
                self.get_logger().warn('  ✗ No contours found in mask')

    def sample_colors(self):
        """Sample colors from center of image to see what we're looking at"""
        if self.latest_image is None:
            return

        h, w = self.latest_image.shape[:2]
        cx, cy = w // 2, h // 2

        # Sample 10x10 region in center
        region = self.latest_image[cy-5:cy+5, cx-5:cx+5]
        hsv_region = cv2.cvtColor(region, cv2.COLOR_BGR2HSV)

        avg_h = np.mean(hsv_region[:, :, 0])
        avg_s = np.mean(hsv_region[:, :, 1])
        avg_v = np.mean(hsv_region[:, :, 2])

        self.get_logger().info(f'  Center HSV: H={avg_h:.0f}, S={avg_s:.0f}, V={avg_v:.0f}')

        # Interpret color
        if avg_h < 10 or avg_h > 170:
            color = 'Red'
        elif 10 <= avg_h < 30:
            color = 'Yellow/Orange'
        elif 30 <= avg_h < 85:
            color = 'Green'
        elif 85 <= avg_h < 130:
            color = 'Blue/Cyan'
        else:
            color = 'Purple/Magenta'

        self.get_logger().info(f'  Detected color at center: {color}')


def main(args=None):
    rclpy.init(args=args)
    debugger = DetectionDebugger()

    try:
        rclpy.spin(debugger)
    except KeyboardInterrupt:
        pass
    finally:
        debugger.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
