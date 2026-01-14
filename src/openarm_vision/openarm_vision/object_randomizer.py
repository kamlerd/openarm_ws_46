#!/usr/bin/env python3
"""
Object Position Randomizer for MuJoCo Simulation
Randomly places objects in the workspace for testing vision and grasping
"""

import rclpy
from rclpy.node import Node
import mujoco
import numpy as np
from std_srvs.srv import Trigger
from geometry_msgs.msg import Pose
import os


class ObjectRandomizer(Node):
    """
    Randomizes object positions in MuJoCo simulation
    Useful for testing vision-guided grasping at different locations
    """

    def __init__(self):
        super().__init__('object_randomizer')

        # Parameters
        self.declare_parameter('model_path', '/home/fw/desktop/openarm_ws/openarm_mujoco/v1/scene.xml')
        self.declare_parameter('object_name', 'banana')
        self.declare_parameter('workspace_x_min', 0.2)
        self.declare_parameter('workspace_x_max', 0.5)
        self.declare_parameter('workspace_y_min', -0.3)
        self.declare_parameter('workspace_y_max', 0.3)
        self.declare_parameter('workspace_z_min', 0.3)
        self.declare_parameter('workspace_z_max', 0.5)
        self.declare_parameter('randomize_orientation', True)

        # Get parameters
        self.model_path = self.get_parameter('model_path').value
        self.object_name = self.get_parameter('object_name').value
        self.x_min = self.get_parameter('workspace_x_min').value
        self.x_max = self.get_parameter('workspace_x_max').value
        self.y_min = self.get_parameter('workspace_y_min').value
        self.y_max = self.get_parameter('workspace_y_max').value
        self.z_min = self.get_parameter('workspace_z_min').value
        self.z_max = self.get_parameter('workspace_z_max').value
        self.randomize_orientation = self.get_parameter('randomize_orientation').value

        # Load MuJoCo model
        try:
            self.model = mujoco.MjModel.from_xml_path(self.model_path)
            self.data = mujoco.MjData(self.model)
        except Exception as e:
            self.get_logger().error(f'Failed to load model: {str(e)}')
            return

        # Get object body ID
        self.object_body_id = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_BODY,
            self.object_name
        )

        if self.object_body_id == -1:
            self.get_logger().error(f'Object "{self.object_name}" not found in model')
            return

        # Get joint ID (freejoint for movable objects)
        self.object_joint_id = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_JOINT,
            f'{self.object_name}_joint'
        )

        # Services
        self.randomize_srv = self.create_service(
            Trigger,
            '/object/randomize',
            self.randomize_callback
        )

        # Publisher for current pose
        self.pose_pub = self.create_publisher(
            Pose,
            f'/{self.object_name}_random_pose',
            10
        )

        self.get_logger().info(f'Object randomizer initialized')
        self.get_logger().info(f'Object: {self.object_name}')
        self.get_logger().info(f'Workspace X: [{self.x_min}, {self.x_max}]')
        self.get_logger().info(f'Workspace Y: [{self.y_min}, {self.y_max}]')
        self.get_logger().info(f'Workspace Z: [{self.z_min}, {self.z_max}]')
        self.get_logger().info('Service: /object/randomize')

    def generate_random_pose(self):
        """Generate random pose within workspace"""
        # Random position
        x = np.random.uniform(self.x_min, self.x_max)
        y = np.random.uniform(self.y_min, self.y_max)
        z = np.random.uniform(self.z_min, self.z_max)

        # Random orientation
        if self.randomize_orientation:
            # Random quaternion (uniform distribution on SO(3))
            u1, u2, u3 = np.random.uniform(0, 1, 3)
            qw = np.sqrt(1 - u1) * np.sin(2 * np.pi * u2)
            qx = np.sqrt(1 - u1) * np.cos(2 * np.pi * u2)
            qy = np.sqrt(u1) * np.sin(2 * np.pi * u3)
            qz = np.sqrt(u1) * np.cos(2 * np.pi * u3)
        else:
            # Default orientation (upright)
            qw, qx, qy, qz = 1.0, 0.0, 0.0, 0.0

        return x, y, z, qw, qx, qy, qz

    def set_object_pose(self, x, y, z, qw, qx, qy, qz):
        """Set object pose in MuJoCo simulation"""
        if self.object_joint_id == -1:
            self.get_logger().warn('No joint found for object, cannot set pose')
            return False

        try:
            # Get joint qpos address
            joint_qposadr = self.model.jnt_qposadr[self.object_joint_id]

            # Set position (first 3 elements)
            self.data.qpos[joint_qposadr:joint_qposadr+3] = [x, y, z]

            # Set orientation (quaternion, next 4 elements)
            self.data.qpos[joint_qposadr+3:joint_qposadr+7] = [qw, qx, qy, qz]

            # Reset velocities
            joint_qveladr = self.model.jnt_dofadr[self.object_joint_id]
            self.data.qvel[joint_qveladr:joint_qveladr+6] = 0.0

            # Forward kinematics to update positions
            mujoco.mj_forward(self.model, self.data)

            return True

        except Exception as e:
            self.get_logger().error(f'Error setting pose: {str(e)}')
            return False

    def randomize_callback(self, request, response):
        """Service callback to randomize object position"""
        try:
            # Generate random pose
            x, y, z, qw, qx, qy, qz = self.generate_random_pose()

            # Set pose in simulation
            if self.set_object_pose(x, y, z, qw, qx, qy, qz):
                # Publish new pose
                pose_msg = Pose()
                pose_msg.position.x = x
                pose_msg.position.y = y
                pose_msg.position.z = z
                pose_msg.orientation.w = qw
                pose_msg.orientation.x = qx
                pose_msg.orientation.y = qy
                pose_msg.orientation.z = qz
                self.pose_pub.publish(pose_msg)

                response.success = True
                response.message = f'Object randomized to ({x:.3f}, {y:.3f}, {z:.3f})'
                self.get_logger().info(response.message)
            else:
                response.success = False
                response.message = 'Failed to set object pose'

        except Exception as e:
            response.success = False
            response.message = f'Error: {str(e)}'
            self.get_logger().error(response.message)

        return response


def main(args=None):
    rclpy.init(args=args)
    node = ObjectRandomizer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
