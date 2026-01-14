#!/usr/bin/env python3
"""
RealSense D435 Camera Driver Node
Publishes RGB images, depth images, and point clouds for OpenArm vision system
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs.msg import PointField
from std_msgs.msg import Header
import numpy as np
import cv2
from cv_bridge import CvBridge
import struct

try:
    import pyrealsense2 as rs
    REALSENSE_AVAILABLE = True
except ImportError:
    REALSENSE_AVAILABLE = False


class RealSenseDriver(Node):
    """
    RealSense D435 camera driver for ROS 2
    Provides RGB, depth, and point cloud streams
    """

    def __init__(self):
        super().__init__('realsense_driver')

        # Check if RealSense library is available
        if not REALSENSE_AVAILABLE:
            self.get_logger().error(
                'pyrealsense2 not installed! Install with: pip install pyrealsense2'
            )
            return

        # Declare parameters
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 30)
        self.declare_parameter('enable_depth', True)
        self.declare_parameter('enable_color', True)
        self.declare_parameter('enable_pointcloud', True)
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('publish_rate', 30.0)

        # Get parameters
        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.fps = self.get_parameter('fps').value
        self.enable_depth = self.get_parameter('enable_depth').value
        self.enable_color = self.get_parameter('enable_color').value
        self.enable_pointcloud = self.get_parameter('enable_pointcloud').value
        self.camera_frame = self.get_parameter('camera_frame').value
        publish_rate = self.get_parameter('publish_rate').value

        # Publishers
        self.color_pub = self.create_publisher(
            Image, '/camera/color/image_raw', 10
        )
        self.depth_pub = self.create_publisher(
            Image, '/camera/depth/image_raw', 10
        )
        self.depth_color_pub = self.create_publisher(
            Image, '/camera/depth/image_color', 10
        )
        self.pointcloud_pub = self.create_publisher(
            PointCloud2, '/camera/depth/points', 10
        )
        self.camera_info_pub = self.create_publisher(
            CameraInfo, '/camera/color/camera_info', 10
        )

        # CV Bridge for image conversion
        self.bridge = CvBridge()

        # Initialize RealSense pipeline
        self.pipeline = None
        self.align = None
        self.intrinsics = None

        # Initialize camera
        if not self.init_camera():
            self.get_logger().error('Failed to initialize RealSense camera')
            return

        # Create timer for publishing
        self.timer = self.create_timer(1.0 / publish_rate, self.timer_callback)

        self.get_logger().info('RealSense driver initialized successfully')
        self.get_logger().info(f'Publishing at {publish_rate} Hz')
        self.get_logger().info(f'Resolution: {self.width}x{self.height}')

    def init_camera(self):
        """Initialize RealSense camera"""
        try:
            # Create pipeline
            self.pipeline = rs.pipeline()
            config = rs.config()

            # Configure streams
            if self.enable_color:
                config.enable_stream(
                    rs.stream.color,
                    self.width,
                    self.height,
                    rs.format.bgr8,
                    self.fps
                )

            if self.enable_depth:
                config.enable_stream(
                    rs.stream.depth,
                    self.width,
                    self.height,
                    rs.format.z16,
                    self.fps
                )

            # Start pipeline
            profile = self.pipeline.start(config)

            # Get camera intrinsics
            if self.enable_color:
                color_profile = profile.get_stream(rs.stream.color)
                self.intrinsics = color_profile.as_video_stream_profile().get_intrinsics()

            # Create align object (align depth to color)
            if self.enable_depth and self.enable_color:
                self.align = rs.align(rs.stream.color)

            # Wait for frames to stabilize
            self.get_logger().info('Waiting for camera to stabilize...')
            for _ in range(30):
                self.pipeline.wait_for_frames()

            return True

        except Exception as e:
            self.get_logger().error(f'Failed to initialize camera: {str(e)}')
            return False

    def timer_callback(self):
        """Main callback to capture and publish frames"""
        if not self.pipeline:
            return

        try:
            # Wait for frames
            frames = self.pipeline.wait_for_frames(timeout_ms=1000)

            # Align depth to color if both enabled
            if self.align:
                frames = self.align.process(frames)

            timestamp = self.get_clock().now().to_msg()

            # Publish color image
            if self.enable_color:
                color_frame = frames.get_color_frame()
                if color_frame:
                    self.publish_color_image(color_frame, timestamp)
                    self.publish_camera_info(timestamp)

            # Publish depth images
            if self.enable_depth:
                depth_frame = frames.get_depth_frame()
                if depth_frame:
                    self.publish_depth_image(depth_frame, timestamp)

                    # Publish colored depth for visualization
                    self.publish_depth_colormap(depth_frame, timestamp)

                    # Publish point cloud if enabled
                    if self.enable_pointcloud and color_frame:
                        self.publish_pointcloud(
                            depth_frame,
                            color_frame,
                            timestamp
                        )

        except Exception as e:
            self.get_logger().warn(f'Error in capture: {str(e)}')

    def publish_color_image(self, frame, timestamp):
        """Publish RGB color image"""
        color_image = np.asanyarray(frame.get_data())
        msg = self.bridge.cv2_to_imgmsg(color_image, encoding='bgr8')
        msg.header.stamp = timestamp
        msg.header.frame_id = self.camera_frame
        self.color_pub.publish(msg)

    def publish_depth_image(self, frame, timestamp):
        """Publish raw depth image (16-bit)"""
        depth_image = np.asanyarray(frame.get_data())
        msg = self.bridge.cv2_to_imgmsg(depth_image, encoding='16UC1')
        msg.header.stamp = timestamp
        msg.header.frame_id = self.camera_frame
        self.depth_pub.publish(msg)

    def publish_depth_colormap(self, frame, timestamp):
        """Publish colorized depth image for visualization"""
        depth_image = np.asanyarray(frame.get_data())

        # Apply colormap
        depth_colormap = cv2.applyColorMap(
            cv2.convertScaleAbs(depth_image, alpha=0.03),
            cv2.COLORMAP_JET
        )

        msg = self.bridge.cv2_to_imgmsg(depth_colormap, encoding='bgr8')
        msg.header.stamp = timestamp
        msg.header.frame_id = self.camera_frame
        self.depth_color_pub.publish(msg)

    def publish_pointcloud(self, depth_frame, color_frame, timestamp):
        """Publish colored point cloud"""
        if not self.intrinsics:
            return

        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())

        # Get depth scale
        depth_sensor = self.pipeline.get_active_profile().get_device().first_depth_sensor()
        depth_scale = depth_sensor.get_depth_scale()

        # Create point cloud
        points = []

        # Sample every N pixels to reduce computation
        step = 2
        for v in range(0, self.height, step):
            for u in range(0, self.width, step):
                depth = depth_image[v, u] * depth_scale

                # Skip invalid depths
                if depth == 0 or depth > 3.0:  # Max 3 meters
                    continue

                # Deproject pixel to 3D point
                x = (u - self.intrinsics.ppx) / self.intrinsics.fx * depth
                y = (v - self.intrinsics.ppy) / self.intrinsics.fy * depth
                z = depth

                # Get color
                b, g, r = color_image[v, u]

                # Pack RGB into float
                rgb = struct.unpack('f', struct.pack('i', (r << 16) | (g << 8) | b))[0]

                points.append([x, y, z, rgb])

        if not points:
            return

        # Create PointCloud2 message
        msg = PointCloud2()
        msg.header.stamp = timestamp
        msg.header.frame_id = self.camera_frame

        msg.height = 1
        msg.width = len(points)

        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = msg.point_step * len(points)
        msg.is_dense = True
        msg.data = np.array(points, dtype=np.float32).tobytes()

        self.pointcloud_pub.publish(msg)

    def publish_camera_info(self, timestamp):
        """Publish camera calibration info"""
        if not self.intrinsics:
            return

        msg = CameraInfo()
        msg.header.stamp = timestamp
        msg.header.frame_id = self.camera_frame

        msg.width = self.intrinsics.width
        msg.height = self.intrinsics.height

        # Intrinsic camera matrix
        msg.k = [
            self.intrinsics.fx, 0.0, self.intrinsics.ppx,
            0.0, self.intrinsics.fy, self.intrinsics.ppy,
            0.0, 0.0, 1.0
        ]

        # Distortion parameters
        msg.d = list(self.intrinsics.coeffs)

        # Rectification matrix (identity for monocular)
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]

        # Projection matrix
        msg.p = [
            self.intrinsics.fx, 0.0, self.intrinsics.ppx, 0.0,
            0.0, self.intrinsics.fy, self.intrinsics.ppy, 0.0,
            0.0, 0.0, 1.0, 0.0
        ]

        self.camera_info_pub.publish(msg)

    def destroy_node(self):
        """Clean up resources"""
        if self.pipeline:
            self.pipeline.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = RealSenseDriver()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
