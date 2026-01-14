#!/usr/bin/env python3
"""
Hand-Eye Calibration Node (Eye-to-Hand Configuration)
Performs calibration to find the transform from camera to robot base
Uses AprilTag/ArUco markers attached to robot end-effector
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped, PoseStamped
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker
import tf2_ros
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
import numpy as np
import cv2
from cv_bridge import CvBridge
import yaml
import os


class HandEyeCalibration(Node):
    """
    Hand-eye calibration for eye-to-hand setup

    Calibration procedure:
    1. Attach AprilTag/ArUco marker to robot end-effector
    2. Move robot to multiple poses (at least 5-10 different poses)
    3. At each pose, capture: marker pose (in camera frame) + end-effector pose (in base frame)
    4. Solve for camera-to-base transform using hand-eye calibration equations
    """

    def __init__(self):
        super().__init__('hand_eye_calibration')

        # Parameters
        self.declare_parameter('marker_type', 'aruco')  # 'aruco' or 'apriltag'
        self.declare_parameter('marker_size', 0.10)  # Marker size in meters (increased to 10cm for better detection)
        self.declare_parameter('marker_id', 0)
        self.declare_parameter('aruco_dict', 'DICT_6X6_250')
        self.declare_parameter('robot_base_frame', 'base_link')
        self.declare_parameter('end_effector_frame', 'openarm_left_hand_tcp')
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('min_samples', 5)
        self.declare_parameter('save_file', 'hand_eye_calibration.yaml')

        # Get parameters
        self.marker_type = self.get_parameter('marker_type').value
        self.marker_size = self.get_parameter('marker_size').value
        self.marker_id = self.get_parameter('marker_id').value
        self.aruco_dict_name = self.get_parameter('aruco_dict').value
        self.base_frame = self.get_parameter('robot_base_frame').value
        self.ee_frame = self.get_parameter('end_effector_frame').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.min_samples = self.get_parameter('min_samples').value
        self.save_file = self.get_parameter('save_file').value

        # Initialize ArUco detector
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, self.aruco_dict_name)
        )
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.aruco_detector = cv2.aruco.ArucoDetector(
            self.aruco_dict,
            self.aruco_params
        )

        # Data storage
        self.camera_matrix = None
        self.dist_coeffs = None
        self.R_gripper2base_samples = []  # End-effector rotation in base frame
        self.t_gripper2base_samples = []  # End-effector translation in base frame
        self.R_marker2cam_samples = []    # Marker rotation in camera frame
        self.t_marker2cam_samples = []    # Marker translation in camera frame

        # CV Bridge
        self.bridge = CvBridge()

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = StaticTransformBroadcaster(self)

        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            10
        )
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera/color/camera_info',
            self.camera_info_callback,
            10
        )

        # Publishers
        self.marker_vis_pub = self.create_publisher(
            Marker,
            '/calibration/detected_marker',
            10
        )
        self.debug_image_pub = self.create_publisher(
            Image,
            '/calibration/debug_image',
            10
        )

        # Services
        self.capture_srv = self.create_service(
            Trigger,
            '/calibration/capture_sample',
            self.capture_sample_callback
        )
        self.compute_srv = self.create_service(
            Trigger,
            '/calibration/compute',
            self.compute_calibration_callback
        )
        self.save_srv = self.create_service(
            Trigger,
            '/calibration/save',
            self.save_calibration_callback
        )
        self.load_srv = self.create_service(
            Trigger,
            '/calibration/load',
            self.load_calibration_callback
        )

        # State
        self.current_marker_pose = None
        self.calibration_result = None

        self.get_logger().info('Hand-eye calibration node initialized')
        self.get_logger().info(f'Marker type: {self.marker_type}, Size: {self.marker_size}m')
        self.get_logger().info(f'Robot frames: {self.base_frame} -> {self.ee_frame}')
        self.get_logger().info(f'Camera frame: {self.camera_frame}')
        self.get_logger().info('Services:')
        self.get_logger().info('  /calibration/capture_sample - Capture current pose pair')
        self.get_logger().info('  /calibration/compute - Compute calibration from samples')
        self.get_logger().info('  /calibration/save - Save calibration to file')
        self.get_logger().info('  /calibration/load - Load calibration from file')

    def camera_info_callback(self, msg):
        """Receive camera calibration parameters"""
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info('Received camera calibration parameters')

    def image_callback(self, msg):
        """Process images to detect markers"""
        if self.camera_matrix is None:
            return

        try:
            # Convert to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            # Detect markers
            corners, ids, _ = self.aruco_detector.detectMarkers(cv_image)

            # Draw debug image
            debug_image = cv_image.copy()
            if ids is not None and len(ids) > 0:
                cv2.aruco.drawDetectedMarkers(debug_image, corners, ids)

                # Find our target marker
                marker_idx = np.where(ids.flatten() == self.marker_id)[0]
                if len(marker_idx) > 0:
                    idx = marker_idx[0]

                    # Estimate pose
                    rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(
                        corners[idx:idx+1],
                        self.marker_size,
                        self.camera_matrix,
                        self.dist_coeffs
                    )

                    # Draw axis
                    cv2.drawFrameAxes(
                        debug_image,
                        self.camera_matrix,
                        self.dist_coeffs,
                        rvec,
                        tvec,
                        self.marker_size * 0.5
                    )

                    # Store marker pose
                    R_marker, _ = cv2.Rodrigues(rvec[0])
                    self.current_marker_pose = {
                        'R': R_marker,
                        't': tvec[0].reshape(3, 1)
                    }

                    # Add text
                    cv2.putText(
                        debug_image,
                        f'Marker {self.marker_id} detected',
                        (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        1,
                        (0, 255, 0),
                        2
                    )
                else:
                    self.current_marker_pose = None
            else:
                self.current_marker_pose = None

            # Publish debug image
            debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding='bgr8')
            self.debug_image_pub.publish(debug_msg)

        except Exception as e:
            self.get_logger().error(f'Error in image processing: {str(e)}')

    def capture_sample_callback(self, request, response):
        """Service to capture a calibration sample"""
        try:
            # Check if marker is detected
            if self.current_marker_pose is None:
                response.success = False
                response.message = f'Marker {self.marker_id} not detected in camera view'
                return response

            # Get end-effector pose in base frame
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    self.ee_frame,
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=1.0)
                )
            except Exception as e:
                response.success = False
                response.message = f'Failed to get robot transform: {str(e)}'
                return response

            # Convert transform to rotation matrix and translation
            q = transform.transform.rotation
            t = transform.transform.translation

            # Quaternion to rotation matrix
            R_gripper2base = self.quaternion_to_rotation_matrix([q.x, q.y, q.z, q.w])
            t_gripper2base = np.array([[t.x], [t.y], [t.z]])

            # Store samples
            self.R_gripper2base_samples.append(R_gripper2base)
            self.t_gripper2base_samples.append(t_gripper2base)
            self.R_marker2cam_samples.append(self.current_marker_pose['R'])
            self.t_marker2cam_samples.append(self.current_marker_pose['t'])

            num_samples = len(self.R_gripper2base_samples)
            response.success = True
            response.message = f'Sample {num_samples} captured successfully. ' \
                             f'Need at least {self.min_samples} samples.'

            self.get_logger().info(response.message)
            return response

        except Exception as e:
            response.success = False
            response.message = f'Error capturing sample: {str(e)}'
            self.get_logger().error(response.message)
            return response

    def compute_calibration_callback(self, request, response):
        """
        计算手眼标定 / Compute Hand-Eye Calibration

        手眼标定算法说明 / Hand-Eye Calibration Algorithm Explanation:

        配置类型：Eye-to-Hand（相机固定在世界/基座坐标系）
        Configuration: Eye-to-Hand (camera fixed in world/base frame)

        已知数据 / Known Data:
        - R_gripper2base, t_gripper2base: 机械臂末端到基座的变换（从机器人正运动学）
        - R_marker2cam, t_marker2cam: 标记到相机的变换（从ArUco检测）

        求解目标 / Solve For:
        - R_base2cam, t_base2cam: 基座到相机的变换（世界坐标系到相机坐标系）
        - R_gripper2marker, t_gripper2marker: 末端到标记的变换（应该是常数）

        数学关系 / Mathematical Relationship:
        marker_in_cam = cam2base^-1 * base2gripper * gripper2marker

        使用Shah算法求解 / Using Shah algorithm to solve
        """
        try:
            num_samples = len(self.R_gripper2base_samples)

            if num_samples < self.min_samples:
                response.success = False
                response.message = f'Need at least {self.min_samples} samples, ' \
                                 f'currently have {num_samples}'
                return response

            self.get_logger().info(f'Computing calibration from {num_samples} samples...')

            # ========== 求解机器人世界手眼标定 / Solve Robot-World Hand-Eye Calibration ==========
            # Eye-to-hand配置：相机固定在世界/基座坐标系
            # Eye-to-hand setup: Camera is fixed in the world/base frame
            # 标记固定在机器人末端执行器上
            # Marker is attached to the robot end-effector
            #
            # 我们要求解 / We want to find:
            # - R_base2cam, t_base2cam: 基座到相机的变换（世界到相机）
            # - R_gripper2marker, t_gripper2marker: 末端到标记的变换（应为常数）
            #
            # 方程式 / Equation: marker_in_cam = cam2base^-1 * base2gripper * gripper2marker

            R_base2cam, t_base2cam, R_gripper2marker, t_gripper2marker = cv2.calibrateRobotWorldHandEye(
                self.R_gripper2base_samples,      # 末端到基座的变换（已知，来自机器人FK）
                self.t_gripper2base_samples,      # Gripper to base transforms (known from robot FK)
                self.R_marker2cam_samples,        # 标记到相机的变换（测量值，来自ArUco检测）
                self.t_marker2cam_samples,        # Marker to camera transforms (measured from detection)
                method=cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH  # Shah算法 / Shah algorithm
            )

            # 我们需要相机到基座的变换（base2cam的逆）
            # We want camera to base (inverse of base to camera)
            R_cam2base = R_base2cam.T  # 旋转矩阵的逆 = 转置 / Inverse of rotation matrix = transpose
            t_cam2base = -R_cam2base @ t_base2cam  # 变换公式 / Transform formula

            # 保存结果 / Store result
            self.calibration_result = {
                'R': R_cam2base,
                't': t_cam2base,
                'R_gripper2marker': R_gripper2marker,
                't_gripper2marker': t_gripper2marker,
                'num_samples': num_samples
            }

            # Compute reprojection error
            # For each sample, transform marker from gripper frame to camera frame
            # and compare with observed marker pose
            errors = []
            for i in range(num_samples):
                # Predicted marker pose in camera frame:
                # marker_in_cam = cam2base^-1 * base2gripper * gripper2marker
                # = base2cam * base2gripper * gripper2marker

                predicted_R = R_base2cam @ self.R_gripper2base_samples[i] @ R_gripper2marker
                predicted_t = R_base2cam @ (self.R_gripper2base_samples[i] @ t_gripper2marker +
                                            self.t_gripper2base_samples[i]) + t_base2cam

                # Observed marker pose
                observed_R = self.R_marker2cam_samples[i]
                observed_t = self.t_marker2cam_samples[i]

                # Rotation error (angle in degrees)
                R_error = predicted_R.T @ observed_R
                angle_error = np.arccos(np.clip((np.trace(R_error) - 1) / 2, -1, 1))

                # Translation error (meters)
                t_error = np.linalg.norm(predicted_t - observed_t)

                errors.append({
                    'translation': t_error,
                    'rotation': np.rad2deg(angle_error)
                })

            mean_t_error = np.mean([e['translation'] for e in errors])
            max_t_error = np.max([e['translation'] for e in errors])
            mean_r_error = np.mean([e['rotation'] for e in errors])
            max_r_error = np.max([e['rotation'] for e in errors])

            response.success = True
            response.message = f'Calibration computed successfully!\n' \
                             f'Samples: {num_samples}\n' \
                             f'Translation error: mean={mean_t_error*1000:.2f}mm, max={max_t_error*1000:.2f}mm\n' \
                             f'Rotation error: mean={mean_r_error:.2f}deg, max={max_r_error:.2f}deg'

            self.get_logger().info(response.message)

            # Log the gripper-to-marker transform (should be constant)
            marker_pos = t_gripper2marker.flatten()
            self.get_logger().info(
                f'Gripper-to-marker offset: [{marker_pos[0]:.3f}, {marker_pos[1]:.3f}, {marker_pos[2]:.3f}]m'
            )

            # Broadcast transform
            self.broadcast_calibration_transform()

            return response

        except Exception as e:
            response.success = False
            response.message = f'Error computing calibration: {str(e)}'
            self.get_logger().error(response.message)
            import traceback
            self.get_logger().error(traceback.format_exc())
            return response

    def save_calibration_callback(self, request, response):
        """Service to save calibration to file"""
        try:
            if self.calibration_result is None:
                response.success = False
                response.message = 'No calibration result to save. Run compute first.'
                return response

            R = self.calibration_result['R']
            t = self.calibration_result['t']

            # Convert to quaternion
            quat = self.rotation_matrix_to_quaternion(R)

            # Prepare data
            data = {
                'camera_to_base_transform': {
                    'translation': {
                        'x': float(t[0, 0]),
                        'y': float(t[1, 0]),
                        'z': float(t[2, 0])
                    },
                    'rotation': {
                        'x': float(quat[0]),
                        'y': float(quat[1]),
                        'z': float(quat[2]),
                        'w': float(quat[3])
                    }
                },
                'metadata': {
                    'num_samples': self.calibration_result['num_samples'],
                    'base_frame': self.base_frame,
                    'camera_frame': self.camera_frame,
                    'end_effector_frame': self.ee_frame
                }
            }

            # Save to file
            with open(self.save_file, 'w') as f:
                yaml.dump(data, f, default_flow_style=False)

            response.success = True
            response.message = f'Calibration saved to {self.save_file}'
            self.get_logger().info(response.message)

            return response

        except Exception as e:
            response.success = False
            response.message = f'Error saving calibration: {str(e)}'
            self.get_logger().error(response.message)
            return response

    def load_calibration_callback(self, request, response):
        """Service to load calibration from file"""
        try:
            if not os.path.exists(self.save_file):
                response.success = False
                response.message = f'Calibration file not found: {self.save_file}'
                return response

            # Load from file
            with open(self.save_file, 'r') as f:
                data = yaml.safe_load(f)

            transform = data['camera_to_base_transform']
            t = transform['translation']
            r = transform['rotation']

            # Convert to matrices
            quat = [r['x'], r['y'], r['z'], r['w']]
            R = self.quaternion_to_rotation_matrix(quat)
            t_vec = np.array([[t['x']], [t['y']], [t['z']]])

            self.calibration_result = {
                'R': R,
                't': t_vec,
                'num_samples': data['metadata']['num_samples']
            }

            response.success = True
            response.message = f'Calibration loaded from {self.save_file}'
            self.get_logger().info(response.message)

            # Broadcast transform
            self.broadcast_calibration_transform()

            return response

        except Exception as e:
            response.success = False
            response.message = f'Error loading calibration: {str(e)}'
            self.get_logger().error(response.message)
            return response

    def broadcast_calibration_transform(self):
        """Broadcast calibrated camera-to-base transform"""
        if self.calibration_result is None:
            return

        R = self.calibration_result['R']
        t = self.calibration_result['t']
        quat = self.rotation_matrix_to_quaternion(R)

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.base_frame
        transform.child_frame_id = self.camera_frame

        transform.transform.translation.x = float(t[0, 0])
        transform.transform.translation.y = float(t[1, 0])
        transform.transform.translation.z = float(t[2, 0])

        transform.transform.rotation.x = float(quat[0])
        transform.transform.rotation.y = float(quat[1])
        transform.transform.rotation.z = float(quat[2])
        transform.transform.rotation.w = float(quat[3])

        self.tf_broadcaster.sendTransform(transform)
        self.get_logger().info('Broadcasting calibrated camera transform')

    @staticmethod
    def quaternion_to_rotation_matrix(q):
        """Convert quaternion [x, y, z, w] to 3x3 rotation matrix"""
        x, y, z, w = q
        R = np.array([
            [1 - 2*y*y - 2*z*z,     2*x*y - 2*w*z,     2*x*z + 2*w*y],
            [    2*x*y + 2*w*z, 1 - 2*x*x - 2*z*z,     2*y*z - 2*w*x],
            [    2*x*z - 2*w*y,     2*y*z + 2*w*x, 1 - 2*x*x - 2*y*y]
        ])
        return R

    @staticmethod
    def rotation_matrix_to_quaternion(R):
        """Convert 3x3 rotation matrix to quaternion [x, y, z, w]"""
        trace = np.trace(R)

        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (R[2, 1] - R[1, 2]) * s
            y = (R[0, 2] - R[2, 0]) * s
            z = (R[1, 0] - R[0, 1]) * s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s

        return [x, y, z, w]


def main(args=None):
    rclpy.init(args=args)
    node = HandEyeCalibration()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
