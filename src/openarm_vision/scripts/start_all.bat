@echo off
REM 一键启动完整系统
REM 自动在新终端中启动所有节点

echo ==========================================
echo OpenArm 视觉抓取系统 - 一键启动
echo ==========================================
echo.

cd /d D:\机器人\openarm_ws

echo [1/2] 启动所有ROS节点（在新窗口）...
start "OpenArm Nodes" cmd /k "ros2 launch openarm_vision complete_system.launch.py"

echo.
echo 等待节点初始化...
timeout /t 5 /nobreak

echo.
echo [2/2] 启动抓取流程...
echo.
echo 请选择操作：
echo.
echo 1) 运行手眼标定（首次使用）
echo 2) 运行完整抓取流程
echo 3) 仅测试物体检测
echo.
set /p choice="输入选择 [1-3]: "

if "%choice%"=="1" goto calibration
if "%choice%"=="2" goto grasp
if "%choice%"=="3" goto detection
goto end

:calibration
echo.
echo 启动自动标定...
cd src\openarm_vision\scripts
python auto_calibration.py
goto end

:grasp
echo.
echo 启动完整抓取流程...
cd src\openarm_vision\scripts
python run_vision_grasp.py
goto end

:detection
echo.
echo 启动检测调试...
ros2 run openarm_vision debug_detection
goto end

:end
echo.
echo 完成！
pause
