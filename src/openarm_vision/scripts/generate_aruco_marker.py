#!/usr/bin/env python3
"""
Generate ArUco marker image for hand-eye calibration
"""

import cv2
import numpy as np
import os

def generate_aruco_marker(marker_id=0, marker_size=200, dict_name='DICT_6X6_250', output_path='aruco_marker.png'):
    """
    Generate ArUco marker and save as image

    Args:
        marker_id: ID of the marker (0-249 for DICT_6X6_250)
        marker_size: Size of the marker in pixels
        dict_name: ArUco dictionary name
        output_path: Output file path
    """
    # Get ArUco dictionary
    aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))

    # Generate marker image
    marker_image = cv2.aruco.generateImageMarker(aruco_dict, marker_id, marker_size)

    # Add white border (makes detection easier)
    border_size = marker_size // 10
    marker_with_border = cv2.copyMakeBorder(
        marker_image,
        border_size, border_size, border_size, border_size,
        cv2.BORDER_CONSTANT,
        value=255
    )

    # Save image
    cv2.imwrite(output_path, marker_with_border)
    print(f"Generated ArUco marker {marker_id} -> {output_path}")
    print(f"Image size: {marker_with_border.shape[0]}x{marker_with_border.shape[1]}")

    return marker_with_border


if __name__ == '__main__':
    # Generate marker for hand-eye calibration
    # Marker will be attached to robot end-effector

    # Create output directory if not exists
    import sys
    import platform

    # Determine correct path based on OS
    if platform.system() == 'Windows':
        output_dir = r'D:\机器人\openarm_ws\openarm_mujoco\v1\meshes\visual\markers'
    else:
        output_dir = '/home/fw/desktop/openarm_ws/openarm_mujoco/v1/meshes/visual/markers'

    os.makedirs(output_dir, exist_ok=True)

    marker_path = os.path.join(output_dir, 'aruco_marker_0.png')

    generate_aruco_marker(
        marker_id=0,
        marker_size=400,  # High resolution for better quality
        dict_name='DICT_6X6_250',
        output_path=marker_path
    )

    print(f"\nMarker saved to: {marker_path}")
    print("\nNext steps:")
    print("1. Add this marker texture to scene.xml")
    print("2. Attach marker to robot end-effector body")
    print("3. Run hand-eye calibration")
