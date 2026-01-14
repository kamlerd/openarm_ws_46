#!/usr/bin/env python3
"""
MuJoCo Camera Bridge
Renders camera images from MuJoCo simulation and publishes to ROS 2
Works independently by loading the MuJoCo model and synchronizing with joint states
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, JointState
from std_msgs.msg import Header
from cv_bridge import CvBridge
import numpy as np
import mujoco
import mujoco.viewer
import threading


class MuJoCoCameraBridge(Node):
    """
    Bridge MuJoCo camera rendering to ROS 2 image topics
    """

    def __init__(self):
        super().__init__('mujoco_camera_bridge')

        # Parameters
        self.declare_parameter('mujoco_model_path', '')
        self.declare_parameter('camera_name', 'd435')
        self.declare_parameter('publish_rate', 15.0)  # Hz
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)

        self.model_path = self.get_parameter('mujoco_model_path').value
        self.camera_name = self.get_parameter('camera_name').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.width = self.get_parameter('image_width').value
        self.height = self.get_parameter('image_height').value

        if not self.model_path:
            self.get_logger().error('mujoco_model_path parameter is required!')
            return

        # CV Bridge
        self.bridge = CvBridge()

        # Publishers
        self.rgb_pub = self.create_publisher(
            Image,
            '/camera/color/image_raw',
            10
        )
        self.depth_pub = self.create_publisher(
            Image,
            '/camera/depth/image_raw',
            10
        )
        self.camera_info_pub = self.create_publisher(
            CameraInfo,
            '/camera/color/camera_info',
            10
        )

        # Subscriber for joint states
        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        # MuJoCo model and data
        self.model = None
        self.data = None
        self.camera_id = None
        self.renderer = None
        self.joint_names = []
        self.latest_joint_positions = {}
        self.lock = threading.Lock()

        # Load MuJoCo model
        self.initialize_mujoco()

        # Timer for publishing
        if self.model is not None:
            self.timer = self.create_timer(
                1.0 / self.publish_rate,
                self.publish_callback
            )

        self.get_logger().info('MuJoCo camera bridge initialized')
        self.get_logger().info(f'Model: {self.model_path}')
        self.get_logger().info(f'Camera: {self.camera_name}')
        self.get_logger().info(f'Publishing at {self.publish_rate} Hz')
        self.get_logger().info(f'Resolution: {self.width}x{self.height}')

    def initialize_mujoco(self):
        """Initialize MuJoCo model and renderer"""
        try:
            # Load model
            self.get_logger().info(f'Loading MuJoCo model from: {self.model_path}')
            self.model = mujoco.MjModel.from_xml_path(self.model_path)
            self.data = mujoco.MjData(self.model)

            # Get joint names
            for i in range(self.model.njnt):
                joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i)
                if joint_name:
                    self.joint_names.append(joint_name)

            self.get_logger().info(f'Model loaded with {len(self.joint_names)} joints')

            # Find camera
            try:
                self.camera_id = mujoco.mj_name2id(
                    self.model,
                    mujoco.mjtObj.mjOBJ_CAMERA,
                    self.camera_name
                )
                self.get_logger().info(f'Found camera: {self.camera_name} (ID: {self.camera_id})')
            except Exception as e:
                self.get_logger().error(f'Camera {self.camera_name} not found!')
                # List available cameras
                ncam = self.model.ncam
                available = []
                for i in range(ncam):
                    name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_CAMERA, i)
                    available.append(name)
                self.get_logger().error(f'Available cameras: {available}')
                return False

            # Create renderer
            self.renderer = mujoco.Renderer(self.model, self.height, self.width)
            self.get_logger().info('Renderer created successfully')

            return True

        except Exception as e:
            self.get_logger().error(f'Failed to initialize MuJoCo: {str(e)}')
            return False

    def joint_state_callback(self, msg):
        """Update MuJoCo simulation with latest joint states"""
        with self.lock:
            # Update joint positions
            for i, name in enumerate(msg.name):
                if i < len(msg.position):
                    self.latest_joint_positions[name] = msg.position[i]

            # Apply to MuJoCo
            if self.model is not None and self.data is not None:
                for joint_name, position in self.latest_joint_positions.items():
                    try:
                        joint_id = mujoco.mj_name2id(
                            self.model,
                            mujoco.mjtObj.mjOBJ_JOINT,
                            joint_name
                        )
                        if joint_id >= 0:
                            self.data.qpos[joint_id] = position
                    except:
                        pass  # Ignore joints not in model

                # Forward kinematics to update positions
                mujoco.mj_forward(self.model, self.data)

    def render_camera(self):
        """Render camera view"""
        if self.model is None or self.data is None or self.renderer is None:
            return None, None

        with self.lock:
            try:
                # Update renderer with current simulation state
                self.renderer.update_scene(self.data, camera=self.camera_id)

                # Render RGB
                rgb = self.renderer.render()

                # Render depth
                depth = None
                try:
                    self.renderer.enable_depth_rendering()
                    self.renderer.update_scene(self.data, camera=self.camera_id)
                    depth_normalized = self.renderer.render()

                    # Convert normalized depth to meters
                    # MuJoCo returns normalized depth in [0, 1]
                    # Get camera near and far from model
                    extent = self.model.stat.extent
                    near = self.model.vis.map.znear * extent
                    far = self.model.vis.map.zfar * extent

                    # Convert to actual depth
                    depth = near / (1.0 - depth_normalized * (1.0 - near / far))

                    self.renderer.disable_depth_rendering()

                except Exception as e:
                    self.get_logger().warn(f'Depth rendering failed: {str(e)}')

                return rgb, depth

            except Exception as e:
                self.get_logger().error(f'Rendering error: {str(e)}')
                return None, None

    def create_camera_info(self, stamp):
        """Create CameraInfo message"""
        msg = CameraInfo()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera_link'

        # Camera dimensions
        msg.height = self.height
        msg.width = self.width

        # Get camera parameters from MuJoCo model
        if self.model is not None and self.camera_id is not None:
            # Get camera fovy (vertical field of view in degrees)
            fovy = self.model.cam_fovy[self.camera_id]

            # Calculate focal length
            fy = self.height / (2.0 * np.tan(np.radians(fovy) / 2.0))
            fx = fy  # Assume square pixels
            cx = self.width / 2.0
            cy = self.height / 2.0
        else:
            # Default values
            fx = fy = 600.0
            cx = self.width / 2.0
            cy = self.height / 2.0

        msg.k = [fx, 0.0, cx,
                 0.0, fy, cy,
                 0.0, 0.0, 1.0]

        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]  # No distortion in simulation

        msg.r = [1.0, 0.0, 0.0,
                 0.0, 1.0, 0.0,
                 0.0, 0.0, 1.0]

        msg.p = [fx, 0.0, cx, 0.0,
                 0.0, fy, cy, 0.0,
                 0.0, 0.0, 1.0, 0.0]

        msg.distortion_model = 'plumb_bob'

        return msg

    def publish_callback(self):
        """Publish camera images"""
        # Render images
        rgb, depth = self.render_camera()

        if rgb is None:
            return

        # Create timestamp
        stamp = self.get_clock().now().to_msg()

        try:
            # Publish RGB (convert BGR to RGB)
            rgb_bgr = rgb[:, :, ::-1]  # MuJoCo renders in RGB, OpenCV expects BGR
            rgb_msg = self.bridge.cv2_to_imgmsg(rgb_bgr, encoding='bgr8')
            rgb_msg.header.stamp = stamp
            rgb_msg.header.frame_id = 'camera_link'
            self.rgb_pub.publish(rgb_msg)

            # Publish depth (convert to 16-bit mm)
            if depth is not None:
                # Clip to reasonable range and convert to mm
                depth_clipped = np.clip(depth, 0.0, 10.0)
                depth_mm = (depth_clipped * 1000.0).astype(np.uint16)
                depth_msg = self.bridge.cv2_to_imgmsg(depth_mm, encoding='16UC1')
                depth_msg.header.stamp = stamp
                depth_msg.header.frame_id = 'camera_link'
                self.depth_pub.publish(depth_msg)

            # Publish camera info
            camera_info = self.create_camera_info(stamp)
            self.camera_info_pub.publish(camera_info)

        except Exception as e:
            self.get_logger().error(f'Publishing error: {str(e)}')


def main(args=None):
    rclpy.init(args=args)
    node = MuJoCoCameraBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
