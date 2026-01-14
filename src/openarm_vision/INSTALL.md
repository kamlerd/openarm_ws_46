# 安装和编译指南

## 系统要求

### 操作系统
- Ubuntu 22.04 LTS (推荐)
- Ubuntu 20.04 LTS (部分支持)

### ROS 2版本
- ROS 2 Humble Hawksbill (推荐)
- ROS 2 Galactic (可能需要调整)

### 硬件要求
- **最低配置**:
  - CPU: Intel i5 或 AMD Ryzen 5
  - 内存: 8GB RAM
  - 存储: 20GB 可用空间

- **推荐配置**:
  - CPU: Intel i7 或 AMD Ryzen 7
  - 内存: 16GB RAM
  - GPU: NVIDIA GTX 1060 或更高 (用于深度学习)
  - 存储: SSD, 50GB+ 可用空间

## 安装步骤

### 1. 安装ROS 2 Humble

如果还没有安装ROS 2，执行以下命令：

```bash
# 设置语言环境
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 添加ROS 2仓库
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo sh -c 'echo "deb [arch=$(dpkg --print-architecture)] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2-latest.list'

# 安装ROS 2
sudo apt update
sudo apt install ros-humble-desktop

# 安装开发工具
sudo apt install python3-colcon-common-extensions python3-rosdep

# 初始化rosdep
sudo rosdep init
rosdep update
```

### 2. 安装RealSense SDK

```bash
# 添加Intel RealSense仓库
sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE
sudo add-apt-repository "deb https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" -u

# 安装SDK和工具
sudo apt install librealsense2-dkms librealsense2-utils librealsense2-dev

# 验证安装
realsense-viewer
```

### 3. 安装Python依赖

```bash
pip3 install --user \
    pyrealsense2 \
    opencv-python \
    opencv-contrib-python \
    numpy \
    scipy \
    pyyaml \
    transforms3d
```

### 4. 安装MoveIt 2

```bash
sudo apt install ros-humble-moveit \
    ros-humble-moveit-ros-planning-interface \
    ros-humble-moveit-visual-tools
```

### 5. 克隆和编译OpenArm工作空间

假设你已经有了openarm_ws工作空间，添加vision包：

```bash
cd ~/openarm_ws/src

# openarm_vision包已经在src目录中

# 安装依赖
cd ~/openarm_ws
rosdep install --from-paths src --ignore-src -r -y

# 编译
colcon build --packages-select openarm_vision

# Source环境
source install/setup.bash
```

### 6. 添加环境变量到.bashrc

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/openarm_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 编译选项

### 仅编译openarm_vision

```bash
colcon build --packages-select openarm_vision
```

### 编译所有包

```bash
colcon build
```

### 清理并重新编译

```bash
rm -rf build/ install/ log/
colcon build --packages-select openarm_vision
```

### 编译并显示详细输出

```bash
colcon build --packages-select openarm_vision --event-handlers console_direct+
```

## 验证安装

### 测试1: 检查包是否可用

```bash
ros2 pkg list | grep openarm_vision
```

应该看到: `openarm_vision`

### 测试2: 检查可执行文件

```bash
ros2 pkg executables openarm_vision
```

应该看到:
```
openarm_vision realsense_driver
openarm_vision hand_eye_calibration
openarm_vision calibration_helper
openarm_vision object_detector
openarm_vision vision_grasp_pipeline
openarm_vision generate_marker
```

### 测试3: 生成ArUco标记

```bash
ros2 run openarm_vision generate_marker --id 0 --size 50
```

应该生成PNG文件。

### 测试4: 启动相机驱动 (需要真机)

```bash
ros2 launch openarm_vision realsense.launch.py
```

如果相机连接，应该无错误启动。

## 常见编译问题

### 问题1: 找不到pyrealsense2

**症状**: `ModuleNotFoundError: No module named 'pyrealsense2'`

**解决**:
```bash
pip3 install --user pyrealsense2
```

### 问题2: OpenCV版本冲突

**症状**: `ImportError: cannot import name 'aruco'`

**解决**:
```bash
pip3 uninstall opencv-python opencv-contrib-python
pip3 install opencv-contrib-python==4.8.0.74
```

### 问题3: MoveIt找不到

**症状**: `Could not find a package configuration file provided by "moveit"`

**解决**:
```bash
sudo apt install ros-humble-moveit
```

### 问题4: TF2相关错误

**症状**: `ModuleNotFoundError: No module named 'tf2_geometry_msgs'`

**解决**:
```bash
sudo apt install ros-humble-tf2-geometry-msgs
```

### 问题5: 权限问题

**症状**: `Permission denied` 访问相机

**解决**:
```bash
sudo usermod -a -G plugdev $USER
sudo udevadm control --reload-rules
sudo udevadm trigger
# 注销并重新登录
```

## 更新包

```bash
cd ~/openarm_ws/src/openarm_vision
git pull  # 如果使用git管理

cd ~/openarm_ws
colcon build --packages-select openarm_vision
source install/setup.bash
```

## 卸载

```bash
cd ~/openarm_ws
rm -rf build/openarm_vision install/openarm_vision
rm -rf src/openarm_vision
```

## 下一步

安装完成后，请参阅:
- **QUICKSTART.md** - 快速开始指南
- **README.md** - 完整使用文档
- **TESTING.md** - 测试检查清单

## 获取帮助

如果遇到问题:
1. 检查错误日志: `~/.ros/log/`
2. 查看文档: README.md
3. 报告问题: GitHub Issues
4. 社区支持: OpenArm Discord

祝你使用愉快！🚀
