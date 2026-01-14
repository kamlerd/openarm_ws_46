# Quick Start Scripts

This directory contains automation scripts for the OpenArm vision-guided grasp system.

## Scripts Overview

### 1. `start_complete_system.sh` / `start_complete_system.bat`
Interactive menu-driven system launcher (Linux/Windows).

**Features:**
- First-time setup wizard
- Complete pipeline launcher
- Individual component launcher
- Detection testing tool

**Usage (Linux):**
```bash
cd src/openarm_vision/scripts
chmod +x start_complete_system.sh
./start_complete_system.sh
```

**Usage (Windows):**
```cmd
cd src\openarm_vision\scripts
start_complete_system.bat
```

### 2. `generate_aruco_marker.py`
Generates the ArUco marker image needed for hand-eye calibration.

**Usage:**
```bash
python3 generate_aruco_marker.py
```

**Output:** `D:\机器人\openarm_ws\openarm_mujoco\v1\meshes\visual\markers\aruco_marker_0.png`

### 3. `auto_calibration.py`
Automated hand-eye calibration script that moves the robot through predefined poses.

**Prerequisites:**
- `joint_state_subscriber` running (Terminal 1)
- `hand_eye_calibration` node running (Terminal 2)

**Usage:**
```bash
python3 auto_calibration.py
```

**Output:** `hand_eye_calibration.yaml` in current directory

### 4. `run_vision_grasp.py`
Complete vision-guided grasp pipeline orchestrator.

**Prerequisites:**
- Calibration completed (`hand_eye_calibration.yaml` exists)
- All system nodes running:
  - Terminal 1: `ros2 run openarm_joint_state_pkg joint_state_subscriber`
  - Terminal 2: `ros2 run openarm_vision hand_eye_calibration`
  - Terminal 3: `ros2 run openarm_vision object_detector`
  - Terminal 4: `ros2 run openarm_vision vision_grasp_pipeline`

**Usage:**
```bash
python3 run_vision_grasp.py
```

## Typical Workflow

### First Time (Calibration)

1. **Terminal 1 - MuJoCo Simulation:**
   ```bash
   cd D:\机器人\openarm_ws
   ros2 run openarm_joint_state_pkg joint_state_subscriber
   ```

2. **Terminal 2 - Calibration Node:**
   ```bash
   ros2 run openarm_vision hand_eye_calibration
   ```

3. **Terminal 3 - Auto Calibration:**
   ```bash
   cd D:\机器人\openarm_ws\src\openarm_vision\scripts
   python3 auto_calibration.py
   ```

### Regular Use (Vision Grasp)

1. **Terminal 1 - MuJoCo Simulation:**
   ```bash
   ros2 run openarm_joint_state_pkg joint_state_subscriber
   ```

2. **Terminal 2 - Calibration Node:**
   ```bash
   ros2 run openarm_vision hand_eye_calibration
   ```

3. **Terminal 3 - Object Detector:**
   ```bash
   ros2 run openarm_vision object_detector
   ```

4. **Terminal 4 - Grasp Pipeline:**
   ```bash
   ros2 run openarm_vision vision_grasp_pipeline
   ```

5. **Terminal 5 - Run Pipeline:**
   ```bash
   cd D:\机器人\openarm_ws\src\openarm_vision\scripts
   python3 run_vision_grasp.py
   ```

## Alternative: Using Launch Files

### For calibration:
```bash
ros2 launch openarm_vision hand_eye_calibration.launch.py
```
**Note:** Still need to run `joint_state_subscriber` separately in Terminal 1

### For complete system:
```bash
# Terminal 1
ros2 run openarm_joint_state_pkg joint_state_subscriber

# Terminal 2
ros2 launch openarm_vision vision_grasp.launch.py
```

## Troubleshooting

### Issue: Scripts don't have execute permission (Linux)
```bash
chmod +x start_complete_system.sh
```

### Issue: Python script not found
Make sure you're in the correct directory:
```bash
cd D:\机器人\openarm_ws\src\openarm_vision\scripts
```

### Issue: ROS 2 commands not found
Source your workspace:
```bash
cd D:\机器人\openarm_ws
source install/setup.bash  # Linux
call install\setup.bat     # Windows
```

### Issue: Calibration fails
1. Check that ArUco marker is visible in camera
2. Verify both required nodes are running
3. Check logs for specific errors
4. Try adjusting calibration poses in `auto_calibration.py`

### Issue: Object not detected
1. Run debug tool: `ros2 run openarm_vision debug_detection`
2. Check HSV parameters in `config/object_detection.yaml`
3. Verify object is in camera view and workspace
4. Check lighting conditions

## See Also

- **Complete Documentation:** `../USAGE_GUIDE.md`
- **Configuration:** `../config/object_detection.yaml`
- **Launch Files:** `../launch/`
