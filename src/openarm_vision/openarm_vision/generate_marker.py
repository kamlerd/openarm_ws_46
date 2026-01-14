#!/usr/bin/env python3
"""
ArUco Marker Generator
Generates printable ArUco markers for hand-eye calibration
"""

import cv2
import numpy as np
import argparse
import os


def generate_aruco_marker(marker_id, marker_size_mm, dict_type='DICT_6X6_250', border_bits=1, output_dir='.'):
    """
    Generate and save an ArUco marker

    Args:
        marker_id: Marker ID to generate
        marker_size_mm: Physical size of marker in millimeters
        dict_type: ArUco dictionary type
        border_bits: Number of border bits
        output_dir: Output directory for saved image
    """
    # Get ArUco dictionary
    aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_type))

    # Generate marker image (default internal resolution)
    marker_size_px = 200  # Pixel size of the marker
    marker_image = cv2.aruco.generateImageMarker(aruco_dict, marker_id, marker_size_px)

    # Add white border around the marker
    border_px = int(marker_size_px * 0.2)  # 20% border
    marker_with_border = cv2.copyMakeBorder(
        marker_image,
        border_px, border_px, border_px, border_px,
        cv2.BORDER_CONSTANT,
        value=255
    )

    # Create a printable page with marker and information
    page_width = 800
    page_height = 1000
    page = np.ones((page_height, page_width), dtype=np.uint8) * 255

    # Calculate position to center the marker
    marker_height, marker_width = marker_with_border.shape
    x_offset = (page_width - marker_width) // 2
    y_offset = 100

    # Place marker on page
    page[y_offset:y_offset+marker_height, x_offset:x_offset+marker_width] = marker_with_border

    # Add text information
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 1.0
    thickness = 2
    color = 0  # Black

    # Title
    text = f"ArUco Marker ID: {marker_id}"
    text_size = cv2.getTextSize(text, font, font_scale, thickness)[0]
    text_x = (page_width - text_size[0]) // 2
    cv2.putText(page, text, (text_x, 50), font, font_scale, color, thickness)

    # Dictionary type
    text = f"Dictionary: {dict_type}"
    text_size = cv2.getTextSize(text, font, 0.7, thickness)[0]
    text_x = (page_width - text_size[0]) // 2
    y_text = y_offset + marker_height + 50
    cv2.putText(page, text, (text_x, y_text), font, 0.7, color, 2)

    # Size information
    text = f"Marker Size: {marker_size_mm} mm"
    text_size = cv2.getTextSize(text, font, 0.7, thickness)[0]
    text_x = (page_width - text_size[0]) // 2
    y_text += 40
    cv2.putText(page, text, (text_x, y_text), font, 0.7, color, 2)

    # Instructions
    instructions = [
        "CALIBRATION INSTRUCTIONS:",
        "1. Print this page at 100% scale (no scaling)",
        "2. Measure the marker to verify size",
        f"3. The black square should be {marker_size_mm} mm",
        "4. Mount marker on flat, rigid surface",
        "5. Attach to robot end-effector",
        "6. Ensure marker is flat and visible to camera"
    ]

    y_text += 60
    for i, line in enumerate(instructions):
        cv2.putText(page, line, (50, y_text + i*35), font, 0.5, color, 1)

    # Scale reference (10mm)
    scale_length_mm = 50
    scale_length_px = int((scale_length_mm / marker_size_mm) * marker_size_px)
    scale_y = y_text + len(instructions) * 35 + 60
    scale_x1 = (page_width - scale_length_px) // 2
    scale_x2 = scale_x1 + scale_length_px

    cv2.line(page, (scale_x1, scale_y), (scale_x2, scale_y), color, 2)
    cv2.line(page, (scale_x1, scale_y-10), (scale_x1, scale_y+10), color, 2)
    cv2.line(page, (scale_x2, scale_y-10), (scale_x2, scale_y+10), color, 2)

    text = f"{scale_length_mm} mm"
    text_size = cv2.getTextSize(text, font, 0.5, 1)[0]
    text_x = (page_width - text_size[0]) // 2
    cv2.putText(page, text, (text_x, scale_y + 30), font, 0.5, color, 1)

    cv2.putText(page, "Use this scale to verify print size",
                ((page_width - 350) // 2, scale_y + 60), font, 0.5, color, 1)

    # Save the marker
    filename = f"aruco_marker_{dict_type}_id{marker_id}_{marker_size_mm}mm.png"
    filepath = os.path.join(output_dir, filename)
    cv2.imwrite(filepath, page, [cv2.IMWRITE_PNG_COMPRESSION, 0])

    print(f"✓ Generated marker saved to: {filepath}")
    print(f"  Marker ID: {marker_id}")
    print(f"  Dictionary: {dict_type}")
    print(f"  Size: {marker_size_mm} mm")
    print(f"\nIMPORTANT:")
    print(f"  - Print at 100% scale (no fit-to-page)")
    print(f"  - Verify the printed size with a ruler")
    print(f"  - Update marker_size parameter to match actual size")

    return filepath


def generate_marker_board(num_markers=4, marker_size_mm=50, spacing_mm=10,
                         dict_type='DICT_6X6_250', output_dir='.'):
    """
    Generate a board with multiple markers for improved calibration
    """
    # Get ArUco dictionary
    aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_type))

    # Calculate board dimensions
    marker_size_px = 150
    spacing_px = int((spacing_mm / marker_size_mm) * marker_size_px)

    # Create 2x2 board
    board_width = 2 * marker_size_px + spacing_px
    board_height = 2 * marker_size_px + spacing_px

    board = np.ones((board_height + 200, board_width + 200), dtype=np.uint8) * 255

    # Generate and place markers
    positions = [
        (100, 100),  # Top-left
        (100 + marker_size_px + spacing_px, 100),  # Top-right
        (100, 100 + marker_size_px + spacing_px),  # Bottom-left
        (100 + marker_size_px + spacing_px, 100 + marker_size_px + spacing_px),  # Bottom-right
    ]

    for i, (x, y) in enumerate(positions[:num_markers]):
        marker = cv2.aruco.generateImageMarker(aruco_dict, i, marker_size_px)
        board[y:y+marker_size_px, x:x+marker_size_px] = marker

        # Add marker ID label
        cv2.putText(board, f"ID:{i}", (x, y-10),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, 0, 2)

    # Add title
    cv2.putText(board, f"ArUco Calibration Board - {dict_type}",
                (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.8, 0, 2)

    # Save
    filename = f"aruco_board_{dict_type}_{num_markers}markers_{marker_size_mm}mm.png"
    filepath = os.path.join(output_dir, filename)
    cv2.imwrite(filepath, board, [cv2.IMWRITE_PNG_COMPRESSION, 0])

    print(f"✓ Generated marker board saved to: {filepath}")
    return filepath


def main():
    parser = argparse.ArgumentParser(description='Generate ArUco markers for calibration')
    parser.add_argument('--id', type=int, default=0, help='Marker ID (default: 0)')
    parser.add_argument('--size', type=float, default=50.0,
                       help='Marker size in mm (default: 50)')
    parser.add_argument('--dict', type=str, default='DICT_6X6_250',
                       choices=['DICT_4X4_50', 'DICT_4X4_100', 'DICT_4X4_250',
                               'DICT_5X5_50', 'DICT_6X6_250', 'DICT_7X7_250'],
                       help='ArUco dictionary type')
    parser.add_argument('--board', action='store_true',
                       help='Generate a board with multiple markers')
    parser.add_argument('--output', type=str, default='.',
                       help='Output directory (default: current)')

    args = parser.parse_args()

    # Create output directory if it doesn't exist
    os.makedirs(args.output, exist_ok=True)

    if args.board:
        generate_marker_board(
            num_markers=4,
            marker_size_mm=args.size,
            dict_type=args.dict,
            output_dir=args.output
        )
    else:
        generate_aruco_marker(
            marker_id=args.id,
            marker_size_mm=args.size,
            dict_type=args.dict,
            output_dir=args.output
        )

    print(f"\n{'='*60}")
    print("NEXT STEPS:")
    print("1. Open the generated PNG file")
    print("2. Print it at 100% scale (DO NOT scale to fit page)")
    print("3. Measure the printed marker with a ruler")
    print("4. Update the marker_size parameter if needed")
    print("5. Mount on rigid surface and attach to robot")
    print(f"{'='*60}\n")


if __name__ == '__main__':
    main()
