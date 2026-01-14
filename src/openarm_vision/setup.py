from setuptools import setup
import os
from glob import glob

package_name = 'openarm_vision'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='OpenArm User',
    maintainer_email='user@example.com',
    description='Vision system for OpenArm robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'realsense_driver = openarm_vision.realsense_driver:main',
            'hand_eye_calibration = openarm_vision.hand_eye_calibration:main',
            'calibration_helper = openarm_vision.calibration_helper:main',
            'object_detector = openarm_vision.object_detector:main',
            'vision_grasp_pipeline = openarm_vision.vision_grasp_pipeline:main',
            'generate_marker = openarm_vision.generate_marker:main',
            'object_randomizer = openarm_vision.object_randomizer:main',
            'randomize_scene = openarm_vision.randomize_scene:main',
            'mujoco_camera_bridge = openarm_vision.mujoco_camera_bridge:main',
            'debug_detection = openarm_vision.debug_detection:main',
        ],
    },
)
