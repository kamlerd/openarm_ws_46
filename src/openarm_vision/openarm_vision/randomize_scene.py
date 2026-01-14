#!/usr/bin/env python3
"""
Randomize Object Position in MuJoCo Scene XML
Modifies the scene.xml file to randomize object positions before simulation starts
"""

import xml.etree.ElementTree as ET
import numpy as np
import argparse
import shutil
import os
from datetime import datetime


def randomize_object_position(xml_path, object_name='banana',
                              x_range=(0.30, 0.40),  # 更靠近桌子中心(0.35)
                              y_range=(0.0, 0.15),  # 只保留正y轴，左臂可达范围
                              z_fixed=0.35,  # 固定高度：桌面0.30m + 5cm
                              randomize_orientation=True,
                              backup=True):
    """
    Randomize object position in MuJoCo XML file

    修改说明 / Modifications:
    - Z高度现在是固定值，不再随机化，避免穿模 / Z height is now fixed to avoid clipping
    - 方向随机化改为只旋转yaw角（绕Z轴），保持香蕉水平 / Orientation randomization now only rotates yaw (around Z-axis)
    - Y轴范围限制为正值(0.0~0.15m)，确保左臂可达 / Y range limited to positive values for left arm reachability

    Args:
        xml_path: Path to scene.xml
        object_name: Name of the body to randomize
        x_range: (min, max) for X position
        y_range: (min, max) for Y position (default: 0.0 to 0.15m, positive for left arm)
        z_fixed: Fixed Z position (height) - 固定高度，不随机 (default: 0.35m)
        randomize_orientation: Whether to randomize euler angles (only yaw)
        backup: Whether to create backup of original file
    """

    # Backup original file
    if backup:
        backup_path = xml_path + f'.backup_{datetime.now().strftime("%Y%m%d_%H%M%S")}'
        shutil.copy2(xml_path, backup_path)
        print(f'✓ Backup created: {backup_path}')

    # Parse XML
    tree = ET.parse(xml_path)
    root = tree.getroot()

    # Find the object body
    found = False
    for body in root.iter('body'):
        if body.get('name') == object_name:
            # ========== 生成随机位置 / Generate random position ==========
            x = np.random.uniform(*x_range)
            y = np.random.uniform(*y_range)
            z = z_fixed  # 固定高度，不随机化 / Fixed height, no randomization

            # Set position
            body.set('pos', f'{x:.4f} {y:.4f} {z:.4f}')

            # ========== 方向随机化（只旋转yaw角）/ Orientation randomization (only yaw) ==========
            if randomize_orientation:
                # 只随机化 yaw 角（绕Z轴旋转），保持香蕉水平
                # Only randomize yaw angle (rotation around Z-axis), keep banana horizontal
                # roll=0, pitch=0 保证香蕉平放在桌面上
                roll = 0.0  # 不滚转 / No roll
                pitch = 0.0  # 不俯仰 / No pitch
                yaw = np.random.uniform(0, 2*np.pi)  # 随机旋转方向 / Random yaw direction
                body.set('euler', f'{roll:.4f} {pitch:.4f} {yaw:.4f}')
            else:
                # 如果不随机化方向，设置为默认水平姿态
                body.set('euler', '0.0 0.0 0.0')

            found = True
            print(f'✓ Randomized {object_name} position:')
            print(f'  Position: ({x:.4f}, {y:.4f}, {z:.4f})')
            if randomize_orientation:
                print(f'  Orientation (euler): roll={roll:.4f}, pitch={pitch:.4f}, yaw={yaw:.4f}')
            break

    if not found:
        print(f'✗ Error: Body "{object_name}" not found in XML')
        return False

    # Write modified XML
    tree.write(xml_path, encoding='utf-8', xml_declaration=True)
    print(f'✓ Updated: {xml_path}')

    return True


def restore_backup(xml_path):
    """Restore most recent backup"""
    backup_dir = os.path.dirname(xml_path)
    backup_files = [f for f in os.listdir(backup_dir)
                   if f.startswith(os.path.basename(xml_path) + '.backup_')]

    if not backup_files:
        print('No backup files found')
        return False

    # Get most recent backup
    backup_files.sort(reverse=True)
    latest_backup = os.path.join(backup_dir, backup_files[0])

    shutil.copy2(latest_backup, xml_path)
    print(f'✓ Restored from: {latest_backup}')
    return True


def main():
    parser = argparse.ArgumentParser(description='Randomize object positions in MuJoCo scene')
    parser.add_argument('--xml', type=str,
                       default='/home/fw/desktop/openarm_ws/openarm_mujoco/v1/scene.xml',
                       help='Path to scene.xml file')
    parser.add_argument('--object', type=str, default='banana',
                       help='Object name to randomize')
    parser.add_argument('--x-min', type=float, default=0.30,
                       help='Minimum X position')
    parser.add_argument('--x-max', type=float, default=0.40,
                       help='Maximum X position')
    parser.add_argument('--y-min', type=float, default=0.0,
                       help='Minimum Y position (positive for left arm reachability)')
    parser.add_argument('--y-max', type=float, default=0.15,
                       help='Maximum Y position')
    parser.add_argument('--z-height', type=float, default=0.35,
                       help='Fixed Z position (height) - default: table(0.30) + 5cm')
    parser.add_argument('--no-orient', action='store_true',
                       help='Do not randomize orientation')
    parser.add_argument('--no-backup', action='store_true',
                       help='Do not create backup')
    parser.add_argument('--restore', action='store_true',
                       help='Restore from most recent backup')
    parser.add_argument('--count', type=int, default=1,
                       help='Number of times to randomize (for testing)')

    args = parser.parse_args()

    # Check if file exists
    if not os.path.exists(args.xml):
        print(f'Error: File not found: {args.xml}')
        return

    # Restore mode
    if args.restore:
        restore_backup(args.xml)
        return

    # Randomize multiple times (for testing)
    for i in range(args.count):
        if args.count > 1:
            print(f'\n--- Iteration {i+1}/{args.count} ---')

        randomize_object_position(
            xml_path=args.xml,
            object_name=args.object,
            x_range=(args.x_min, args.x_max),
            y_range=(args.y_min, args.y_max),
            z_fixed=args.z_height,
            randomize_orientation=not args.no_orient,
            backup=not args.no_backup and i == 0  # Only backup on first iteration
        )

    print(f'\n{"="*60}')
    print('USAGE TIPS:')
    print('1. Run this script before launching MuJoCo simulation')
    print('2. Each run will randomize the object XY position')
    print('3. Y range is limited to positive values (0.0 to 0.15m) for left arm reachability')
    print('4. Z height is now FIXED (default: 0.35m) to prevent clipping')
    print('5. Orientation randomization now only rotates yaw (keeps banana horizontal)')
    print('6. Use --z-height to adjust fixed height if needed')
    print('7. Use --restore to revert to original position')
    print('8. Backups are created automatically in the same directory')
    print(f'{"="*60}\n')


if __name__ == '__main__':
    main()
