#!/bin/bash
# Complete Vision-Guided Grasp System Startup Script
# This script helps launch all components in the correct order

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
WORKSPACE_DIR="$(dirname "$(dirname "$(dirname "$SCRIPT_DIR")")")"

echo "=========================================="
echo "OpenArm Vision-Guided Grasp System"
echo "=========================================="
echo ""
echo "Workspace: $WORKSPACE_DIR"
echo ""

# Function to show menu
show_menu() {
    echo "Please select operation mode:"
    echo ""
    echo "1) First Time Setup (Hand-Eye Calibration)"
    echo "2) Run Complete Vision Grasp Pipeline"
    echo "3) Launch Individual Components"
    echo "4) Test Object Detection Only"
    echo "5) Exit"
    echo ""
    read -p "Enter choice [1-5]: " choice
}

# Function for first time setup
first_time_setup() {
    echo ""
    echo "=========================================="
    echo "First Time Setup - Hand-Eye Calibration"
    echo "=========================================="
    echo ""
    echo "This will:"
    echo "  1. Generate ArUco marker"
    echo "  2. Launch MuJoCo simulation and calibration node"
    echo "  3. Run automatic calibration"
    echo ""
    read -p "Continue? (y/n): " confirm

    if [ "$confirm" = "y" ]; then
        echo ""
        echo "[1/3] Generating ArUco marker..."
        cd "$SCRIPT_DIR"
        python3 generate_aruco_marker.py

        echo ""
        echo "[2/3] Please start the following in separate terminals:"
        echo ""
        echo "  Terminal 1: ros2 run openarm_joint_state_pkg joint_state_subscriber"
        echo "  Terminal 2: ros2 run openarm_vision hand_eye_calibration"
        echo ""
        read -p "Press Enter when both nodes are running..."

        echo ""
        echo "[3/3] Running automatic calibration..."
        python3 auto_calibration.py

        echo ""
        echo "Setup complete! Calibration saved to hand_eye_calibration.yaml"
    fi
}

# Function for complete pipeline
run_complete_pipeline() {
    echo ""
    echo "=========================================="
    echo "Complete Vision Grasp Pipeline"
    echo "=========================================="
    echo ""
    echo "Prerequisites:"
    echo "  - Hand-eye calibration completed (hand_eye_calibration.yaml exists)"
    echo "  - Object (banana) placed in workspace"
    echo ""
    echo "Required terminals:"
    echo "  Terminal 1: ros2 run openarm_joint_state_pkg joint_state_subscriber"
    echo "  Terminal 2: ros2 run openarm_vision hand_eye_calibration"
    echo "  Terminal 3: ros2 run openarm_vision object_detector"
    echo "  Terminal 4: ros2 run openarm_vision vision_grasp_pipeline"
    echo ""
    read -p "Have you started all required nodes? (y/n): " confirm

    if [ "$confirm" = "y" ]; then
        echo ""
        echo "Starting complete vision grasp pipeline..."
        cd "$SCRIPT_DIR"
        python3 run_vision_grasp.py
    fi
}

# Function for individual components
launch_individual() {
    echo ""
    echo "Individual Component Launch:"
    echo ""
    echo "1) MuJoCo Simulation (joint_state_subscriber)"
    echo "2) Hand-Eye Calibration Node"
    echo "3) Object Detector"
    echo "4) Vision Grasp Pipeline"
    echo "5) Back to Main Menu"
    echo ""
    read -p "Select component [1-5]: " comp_choice

    case $comp_choice in
        1)
            echo "Launching: ros2 run openarm_joint_state_pkg joint_state_subscriber"
            ros2 run openarm_joint_state_pkg joint_state_subscriber
            ;;
        2)
            echo "Launching: ros2 run openarm_vision hand_eye_calibration"
            ros2 run openarm_vision hand_eye_calibration
            ;;
        3)
            echo "Launching: ros2 run openarm_vision object_detector"
            ros2 run openarm_vision object_detector
            ;;
        4)
            echo "Launching: ros2 run openarm_vision vision_grasp_pipeline"
            ros2 run openarm_vision vision_grasp_pipeline
            ;;
        5)
            return
            ;;
        *)
            echo "Invalid choice"
            ;;
    esac
}

# Function for detection testing
test_detection() {
    echo ""
    echo "=========================================="
    echo "Test Object Detection"
    echo "=========================================="
    echo ""
    echo "This will run debug detection tool."
    echo ""
    echo "Prerequisites:"
    echo "  Terminal 1: ros2 run openarm_joint_state_pkg joint_state_subscriber"
    echo "  Terminal 2: ros2 run openarm_vision object_detector"
    echo ""
    read -p "Have you started required nodes? (y/n): " confirm

    if [ "$confirm" = "y" ]; then
        echo "Launching: ros2 run openarm_vision debug_detection"
        ros2 run openarm_vision debug_detection
    fi
}

# Main menu loop
while true; do
    show_menu
    case $choice in
        1)
            first_time_setup
            ;;
        2)
            run_complete_pipeline
            ;;
        3)
            launch_individual
            ;;
        4)
            test_detection
            ;;
        5)
            echo "Exiting..."
            exit 0
            ;;
        *)
            echo "Invalid choice, please try again."
            ;;
    esac
    echo ""
    read -p "Press Enter to return to main menu..."
    clear
done
