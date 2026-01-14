#!/usr/bin/env python3
"""
Object Detection and Pose Estimation Node
Detects objects using color/depth images and estimates their 3D pose
Supports multiple detection methods: HSV color segmentation, template matching, etc.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import tf2_ros
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import numpy as np
import cv2
from cv_bridge import CvBridge
from scipy.spatial.transform import Rotation


class ObjectDetector(Node):
    """
    Detects objects and estimates their 3D pose using RGB-D data
    """

    def __init__(self):
        super().__init__('object_detector')

        # Parameters
        self.declare_parameter('detection_method', 'hsv')  # 'hsv', 'template', 'yolo'
        self.declare_parameter('object_name', 'banana')
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_rate', 10.0)

        # Topic names
        self.declare_parameter('detection_pose_topic', '/banana_pose_vision')
        self.declare_parameter('debug_image_topic', '/detection/debug_image')

        # HSV color detection parameters
        self.declare_parameter('hsv_lower', [20, 100, 100])  # Yellow for banana
        self.declare_parameter('hsv_upper', [30, 255, 255])
        self.declare_parameter('min_area', 1000)  # Minimum contour area in pixels

        # Object size parameters (for pose estimation)
        self.declare_parameter('object_length', 0.15)  # Length in meters
        self.declare_parameter('object_width', 0.05)   # Width in meters

        # Get parameters
        self.detection_method = self.get_parameter('detection_method').value
        self.object_name = self.get_parameter('object_name').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        publish_rate = self.get_parameter('publish_rate').value

        self.detection_pose_topic = self.get_parameter('detection_pose_topic').value
        self.debug_image_topic = self.get_parameter('debug_image_topic').value

        self.hsv_lower = np.array(self.get_parameter('hsv_lower').value)
        self.hsv_upper = np.array(self.get_parameter('hsv_upper').value)
        self.min_area = self.get_parameter('min_area').value

        self.object_length = self.get_parameter('object_length').value
        self.object_width = self.get_parameter('object_width').value

        # State variables
        self.camera_matrix = None
        self.dist_coeffs = None
        self.color_image = None
        self.depth_image = None
        self.bridge = CvBridge()
        self.detected_pose = None
        self.latest_contour = None  # 保存最新检测到的轮廓用于可视化
        self.banana_ground_truth = None  # 香蕉的真实位置（从MuJoCo）

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Subscribers
        self.color_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.color_callback,
            10
        )
        self.depth_sub = self.create_subscription(
            Image,
            '/camera/depth/image_raw',
            self.depth_callback,
            10
        )
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera/color/camera_info',
            self.camera_info_callback,
            10
        )
        # 订阅香蕉真实位置（从MuJoCo）
        self.banana_gt_sub = self.create_subscription(
            PoseStamped,
            '/banana_pose',
            self.banana_gt_callback,
            10
        )

        # Publishers
        self.pose_pub = self.create_publisher(
            PoseStamped,
            self.detection_pose_topic,
            10
        )
        self.marker_pub = self.create_publisher(
            Marker,
            '/detected_objects_markers',
            10
        )
        self.debug_image_pub = self.create_publisher(
            Image,
            self.debug_image_topic,
            10
        )
        self.mask_pub = self.create_publisher(
            Image,
            '/detection/mask',
            10
        )

        # Processing timer
        self.timer = self.create_timer(1.0 / publish_rate, self.process_callback)

        self.get_logger().info(f'Object detector initialized')
        self.get_logger().info(f'Method: {self.detection_method}')
        self.get_logger().info(f'Object: {self.object_name}')
        self.get_logger().info(f'HSV range: {self.hsv_lower} to {self.hsv_upper}')

        # 创建OpenCV可视化窗口
        cv2.namedWindow('Banana Detection', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Banana Detection', 800, 600)

    def camera_info_callback(self, msg):
        """Receive camera calibration"""
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info('Camera calibration received')

    def color_callback(self, msg):
        """Receive color image"""
        try:
            self.color_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Color image error: {str(e)}')

    def depth_callback(self, msg):
        """Receive depth image"""
        try:
            self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')
        except Exception as e:
            self.get_logger().error(f'Depth image error: {str(e)}')

    def banana_gt_callback(self, msg):
        """Receive ground truth banana pose from MuJoCo"""
        self.banana_ground_truth = msg

    def process_callback(self):
        """Main processing loop"""
        # 需要颜色图像、深度图和相机参数才能工作
        if self.color_image is None:
            return

        if self.depth_image is None or self.camera_matrix is None:
            self.get_logger().warn(
                'Waiting for depth image and camera info...',
                throttle_duration_sec=5.0
            )
            return

        try:
            # Detect object
            if self.detection_method == 'hsv':
                detection_result = self.detect_by_hsv()
            else:
                self.get_logger().warn(f'Unknown detection method: {self.detection_method}')
                return

            if detection_result is not None:
                centroid, bbox, mask = detection_result

                # Estimate 3D pose (如果有深度图和相机参数会更准确)
                pose = self.estimate_pose(centroid, bbox, mask)

                if pose is not None:
                    self.detected_pose = pose

                    # Publish pose
                    self.publish_pose(pose)

                    # Publish TF
                    self.publish_tf(pose)

                    # Publish visualization marker
                    self.publish_marker(pose)

                    # Publish debug visualization
                    self.publish_debug_image(centroid, bbox, pose)

        except Exception as e:
            self.get_logger().error(f'Processing error: {str(e)}')

    def detect_by_hsv(self):
        """
        使用HSV颜色分割检测物体 / Detect Object Using HSV Color Segmentation

        HSV颜色空间 / HSV Color Space:
        - H (色调/Hue): 0-180 (OpenCV中), 代表颜色类型 / Represents color type
        - S (饱和度/Saturation): 0-255, 代表颜色纯度 / Represents color purity
        - V (明度/Value): 0-255, 代表颜色亮度 / Represents color brightness

        优点 / Advantages:
        - 对光照变化更鲁棒 / More robust to lighting changes
        - 颜色范围直观 / Intuitive color range definition

        检测流程 / Detection Pipeline:
        1. BGR转HSV / Convert BGR to HSV
        2. 颜色阈值化 / Color thresholding
        3. 形态学操作（去噪） / Morphological operations (denoising)
        4. 轮廓检测 / Contour detection
        5. 计算质心和边界框 / Compute centroid and bounding box
        """
        # ========== 1. 转换到HSV色彩空间 / Convert to HSV Color Space ==========
        hsv = cv2.cvtColor(self.color_image, cv2.COLOR_BGR2HSV)

        # ========== 2. 颜色阈值化 / Color Thresholding ==========
        # 创建掩码：只保留HSV范围内的像素 / Create mask: keep only pixels in HSV range
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)

        # ========== 3. 形态学操作清理掩码 / Morphological Operations to Clean Mask ==========
        # 去除小噪声和填充小孔洞 / Remove small noise and fill small holes
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)   # 开运算：先腐蚀后膨胀，去除小噪声 / Opening: erode then dilate, remove small noise
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # 闭运算：先膨胀后腐蚀，填充小孔洞 / Closing: dilate then erode, fill small holes

        # 发布掩码用于调试 / Publish mask for debugging
        mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
        self.mask_pub.publish(mask_msg)

        # ========== 4. 查找轮廓 / Find Contours ==========
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if len(contours) == 0:
            return None  # 未检测到物体 / No object detected

        # ========== 5. 选择最大轮廓 / Select Largest Contour ==========
        largest_contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest_contour)

        # 面积过滤：忽略太小的检测 / Area filtering: ignore too small detections
        if area < self.min_area:
            return None

        # ========== 6. 计算质心 / Compute Centroid ==========
        # 使用图像矩计算质心 / Use image moments to compute centroid
        M = cv2.moments(largest_contour)
        if M['m00'] == 0:  # 避免除零 / Avoid division by zero
            return None

        cx = int(M['m10'] / M['m00'])  # 质心X坐标 / Centroid X
        cy = int(M['m01'] / M['m00'])  # 质心Y坐标 / Centroid Y
        centroid = (cx, cy)

        # ========== 7. 获取边界框 / Get Bounding Box ==========
        bbox = cv2.boundingRect(largest_contour)

        # 保存轮廓用于可视化
        self.latest_contour = largest_contour

        return centroid, bbox, mask

    def estimate_pose(self, centroid, bbox, mask):
        """
        从2D检测和深度估计3D位姿 / Estimate 3D Pose from 2D Detection and Depth

        位姿估计流程 / Pose Estimation Pipeline:
        1. 从深度图获取物体中心的深度值 / Get depth at object centroid from depth image
        2. 使用相机内参将2D像素坐标反投影到3D空间 / Deproject 2D pixel to 3D using camera intrinsics
        3. 根据边界框估计物体方向 / Estimate object orientation from bounding box

        相机模型 / Camera Model:
        针孔相机模型 / Pinhole camera model
        u = fx * X/Z + cx
        v = fy * Y/Z + cy

        反投影公式 / Deprojection formula:
        X = (u - cx) * Z / fx
        Y = (v - cy) * Z / fy
        Z = depth
        """
        cx, cy = centroid  # 物体质心的像素坐标 / Object centroid pixel coordinates
        x, y, w, h = bbox  # 边界框 / Bounding box

        # ========== 1. 获取深度值 / Get Depth Value ==========
        # 为了稳定性，在质心周围取小区域求中位数
        # For stability, take median over small region around centroid
        region_size = 5
        cx_min = max(0, cx - region_size)
        cx_max = min(self.depth_image.shape[1], cx + region_size)
        cy_min = max(0, cy - region_size)
        cy_max = min(self.depth_image.shape[0], cy + region_size)

        depth_region = self.depth_image[cy_min:cy_max, cx_min:cx_max]
        valid_depths = depth_region[depth_region > 0]  # 过滤无效深度值 / Filter invalid depth values

        if len(valid_depths) == 0:
            self.get_logger().warn('No valid depth at detection centroid')
            return None

        # 将深度从毫米转换为米 / Convert depth from mm to meters
        depth = np.median(valid_depths) / 1000.0

        # 健全性检查 / Sanity check
        if depth <= 0 or depth > 2.0:
            self.get_logger().warn(f'Invalid depth value: {depth:.3f}m')
            return None

        # ========== 2. 像素反投影到3D点 / Deproject Pixel to 3D Point ==========
        # 使用相机内参进行反投影 / Use camera intrinsics for deprojection
        fx = self.camera_matrix[0, 0]  # 水平焦距 / Horizontal focal length
        fy = self.camera_matrix[1, 1]  # 垂直焦距 / Vertical focal length
        ppx = self.camera_matrix[0, 2]  # 主点X坐标 / Principal point X
        ppy = self.camera_matrix[1, 2]  # 主点Y坐标 / Principal point Y

        # 反投影公式 / Deprojection formula
        x_3d = (cx - ppx) / fx * depth  # X坐标（相机坐标系）/ X in camera frame
        y_3d = (cy - ppy) / fy * depth  # Y坐标（相机坐标系）/ Y in camera frame
        z_3d = depth                     # Z坐标（深度）/ Z (depth)

        # ========== 3. 估计物体方向 / Estimate Object Orientation ==========
        # 简化假设：根据边界框长宽比估计方向 / Simplified: estimate from bbox aspect ratio
        if w > h:
            angle = 0.0  # 水平方向 / Horizontal orientation
        else:
            angle = np.pi / 2  # 垂直方向 / Vertical orientation

        # 转换为四元数 / Convert to quaternion
        quat = Rotation.from_euler('z', angle).as_quat()

        pose = {
            'position': np.array([x_3d, y_3d, z_3d]),
            'orientation': quat,
            'frame': self.camera_frame
        }

        self.get_logger().info(
            f'Detected {self.object_name} at pixel ({cx}, {cy}), depth={depth:.3f}m -> '
            f'3D position ({x_3d:.3f}, {y_3d:.3f}, {z_3d:.3f})',
            throttle_duration_sec=2.0
        )

        return pose

    def publish_pose(self, pose):
        """Publish detected object pose"""
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = pose['frame']

        msg.pose.position.x = float(pose['position'][0])
        msg.pose.position.y = float(pose['position'][1])
        msg.pose.position.z = float(pose['position'][2])

        msg.pose.orientation.x = float(pose['orientation'][0])
        msg.pose.orientation.y = float(pose['orientation'][1])
        msg.pose.orientation.z = float(pose['orientation'][2])
        msg.pose.orientation.w = float(pose['orientation'][3])

        self.pose_pub.publish(msg)

    def publish_tf(self, pose):
        """Publish TF for detected object"""
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = pose['frame']
        transform.child_frame_id = self.object_name

        transform.transform.translation.x = float(pose['position'][0])
        transform.transform.translation.y = float(pose['position'][1])
        transform.transform.translation.z = float(pose['position'][2])

        transform.transform.rotation.x = float(pose['orientation'][0])
        transform.transform.rotation.y = float(pose['orientation'][1])
        transform.transform.rotation.z = float(pose['orientation'][2])
        transform.transform.rotation.w = float(pose['orientation'][3])

        self.tf_broadcaster.sendTransform(transform)

    def publish_marker(self, pose):
        """Publish RViz marker for visualization"""
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = pose['frame']
        marker.ns = 'detected_objects'
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.x = float(pose['position'][0])
        marker.pose.position.y = float(pose['position'][1])
        marker.pose.position.z = float(pose['position'][2])

        marker.pose.orientation.x = float(pose['orientation'][0])
        marker.pose.orientation.y = float(pose['orientation'][1])
        marker.pose.orientation.z = float(pose['orientation'][2])
        marker.pose.orientation.w = float(pose['orientation'][3])

        marker.scale.x = self.object_length
        marker.scale.y = self.object_width
        marker.scale.z = self.object_width

        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.7

        marker.lifetime = rclpy.duration.Duration(seconds=0.5).to_msg()

        self.marker_pub.publish(marker)

    def publish_debug_image(self, centroid, bbox, pose):
        """Publish annotated debug image and display in OpenCV window"""
        debug_image = self.color_image.copy()

        # ========== 1. Draw Contour ==========
        if self.latest_contour is not None:
            cv2.drawContours(debug_image, [self.latest_contour], -1, (0, 255, 0), 2)

        # ========== 2. Draw Bounding Box ==========
        x, y, w, h = bbox
        cv2.rectangle(debug_image, (x, y), (x + w, y + h), (255, 0, 0), 2)

        # ========== 3. Draw Centroid ==========
        cv2.circle(debug_image, centroid, 8, (0, 0, 255), -1)  # Filled circle
        cv2.circle(debug_image, centroid, 12, (0, 0, 255), 2)  # Outer ring

        # Draw crosshair
        cross_size = 15
        cx, cy = centroid
        cv2.line(debug_image, (cx - cross_size, cy), (cx + cross_size, cy), (0, 255, 255), 2)
        cv2.line(debug_image, (cx, cy - cross_size), (cx, cy + cross_size), (0, 255, 255), 2)

        # ========== 4. Add Text Labels ==========
        # Use ground truth position if available, otherwise use detected position
        if self.banana_ground_truth is not None:
            gt_pos = self.banana_ground_truth.pose.position
            pos_text = f'Position: ({gt_pos.x:.3f}, {gt_pos.y:.3f}, {gt_pos.z:.3f})m'
            source_text = '(Ground Truth)'
        else:
            pos_text = f'Position: ({pose["position"][0]:.3f}, {pose["position"][1]:.3f}, {pose["position"][2]:.3f})m'
            source_text = '(Vision Estimated)'

        # Object name
        cv2.putText(debug_image, self.object_name.upper(), (x, y - 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)

        # Position text
        cv2.putText(debug_image, pos_text, (x, y - 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

        # Source text
        cv2.putText(debug_image, source_text, (x, y - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)

        # Pixel coordinates at centroid
        pixel_text = f'Pixel: ({cx}, {cy})'
        cv2.putText(debug_image, pixel_text, (cx + 15, cy - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        # ========== 5. Draw Coordinate Axes ==========
        if self.camera_matrix is not None:
            self.draw_axes(debug_image, pose)

        # ========== 6. Publish to ROS Topic ==========
        debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding='bgr8')
        self.debug_image_pub.publish(debug_msg)

        # ========== 7. Display in OpenCV Window ==========
        cv2.imshow('Banana Detection', debug_image)
        cv2.waitKey(1)

    def draw_axes(self, image, pose):
        """Draw 3D coordinate axes on image"""
        # Project 3D axes to 2D
        axis_length = 0.05  # 5cm axes

        # Define axes in object frame
        axes_3d = np.float32([
            [0, 0, 0],  # Origin
            [axis_length, 0, 0],  # X axis (red)
            [0, axis_length, 0],  # Y axis (green)
            [0, 0, axis_length]   # Z axis (blue)
        ])

        # Transform to camera frame
        R = Rotation.from_quat(pose['orientation']).as_matrix()
        t = pose['position'].reshape(3, 1)

        axes_cam = (R @ axes_3d.T + t).T

        # Project to image
        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        ppx = self.camera_matrix[0, 2]
        ppy = self.camera_matrix[1, 2]

        image_points = []
        for point in axes_cam:
            u = int(fx * point[0] / point[2] + ppx)
            v = int(fy * point[1] / point[2] + ppy)
            image_points.append((u, v))

        # Draw axes
        origin = image_points[0]
        cv2.line(image, origin, image_points[1], (0, 0, 255), 2)  # X - Red
        cv2.line(image, origin, image_points[2], (0, 255, 0), 2)  # Y - Green
        cv2.line(image, origin, image_points[3], (255, 0, 0), 2)  # Z - Blue


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
