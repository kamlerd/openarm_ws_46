@echo off
REM Complete Vision-Guided Grasp System Startup Script (Windows)
REM This script helps launch all components in the correct order

setlocal enabledelayedexpansion

echo ==========================================
echo OpenArm Vision-Guided Grasp System
echo ==========================================
echo.
echo Current directory: %CD%
echo.

:menu
echo Please select operation mode:
echo.
echo 1) First Time Setup (Hand-Eye Calibration)
echo 2) Run Complete Vision Grasp Pipeline
echo 3) Test Object Detection Only
echo 4) Generate ArUco Marker
echo 5) Exit
echo.
set /p choice="Enter choice [1-5]: "

if "%choice%"=="1" goto first_time_setup
if "%choice%"=="2" goto complete_pipeline
if "%choice%"=="3" goto test_detection
if "%choice%"=="4" goto generate_marker
if "%choice%"=="5" goto exit
echo Invalid choice, please try again.
echo.
pause
cls
goto menu

:first_time_setup
echo.
echo ==========================================
echo First Time Setup - Hand-Eye Calibration
echo ==========================================
echo.
echo This requires multiple terminals. Please follow these steps:
echo.
echo Terminal 1: ros2 run openarm_joint_state_pkg joint_state_subscriber
echo Terminal 2: ros2 run openarm_vision hand_eye_calibration
echo Terminal 3: cd src\openarm_vision\scripts
echo             python auto_calibration.py
echo.
echo Step 1: Generating ArUco marker...
python generate_aruco_marker.py
echo.
echo Step 2: Open two additional terminals and run the commands above
echo Step 3: Run auto_calibration.py in the third terminal
echo.
pause
goto menu

:complete_pipeline
echo.
echo ==========================================
echo Complete Vision Grasp Pipeline
echo ==========================================
echo.
echo Prerequisites:
echo   - Hand-eye calibration completed (hand_eye_calibration.yaml exists)
echo   - Object (banana) placed in workspace
echo.
echo Required terminals (open these FIRST):
echo   Terminal 1: ros2 run openarm_joint_state_pkg joint_state_subscriber
echo   Terminal 2: ros2 run openarm_vision hand_eye_calibration
echo   Terminal 3: ros2 run openarm_vision object_detector
echo   Terminal 4: ros2 run openarm_vision vision_grasp_pipeline
echo.
set /p confirm="Have you started all required nodes? (y/n): "
if /i "%confirm%"=="y" (
    echo.
    echo Starting complete vision grasp pipeline...
    python run_vision_grasp.py
) else (
    echo.
    echo Please start all required nodes first.
)
echo.
pause
goto menu

:test_detection
echo.
echo ==========================================
echo Test Object Detection
echo ==========================================
echo.
echo Prerequisites (open these FIRST):
echo   Terminal 1: ros2 run openarm_joint_state_pkg joint_state_subscriber
echo   Terminal 2: ros2 run openarm_vision object_detector
echo.
set /p confirm="Have you started required nodes? (y/n): "
if /i "%confirm%"=="y" (
    echo.
    echo Launching: ros2 run openarm_vision debug_detection
    ros2 run openarm_vision debug_detection
) else (
    echo.
    echo Please start required nodes first.
)
echo.
pause
goto menu

:generate_marker
echo.
echo Generating ArUco marker...
python generate_aruco_marker.py
echo.
echo Done!
echo.
pause
goto menu

:exit
echo Exiting...
exit /b 0
