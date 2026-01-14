# 部署说明 - Windows到Linux虚拟机

本文档说明如何将Windows上的代码和文件部署到Linux虚拟机。

## ⚠️ 重要提示

- **Windows系统**：只用于编辑代码，不运行ROS2
- **Linux虚拟机**：运行ROS2系统和MuJoCo仿真

## 部署步骤

### 1. 生成ArUco标记（Windows上）

ArUco标记已经生成在：
```
D:\机器人\openarm_ws\src\openarm_vision\scripts\aruco_marker_0.png
```

### 2. 复制文件到虚拟机

有几种方式：

#### 方式A：共享文件夹（推荐）

如果你的虚拟机配置了共享文件夹，直接访问即可。

#### 方式B：SCP/SFTP

```bash
# 在Windows上（使用Git Bash或PowerShell）
scp "D:\机器人\openarm_ws\src\openarm_vision\scripts\aruco_marker_0.png" \
    fw@虚拟机IP:/home/fw/desktop/openarm_ws/openarm_mujoco/v1/meshes/visual/markers/
```

#### 方式C：手动复制

1. 在虚拟机中创建目录：
   ```bash
   mkdir -p /home/fw/desktop/openarm_ws/openarm_mujoco/v1/meshes/visual/markers
   ```

2. 通过以下任一方式传输文件：
   - 虚拟机共享剪贴板复制
   - USB设备
   - 网络共享

### 3. 复制代码文件（如果需要）

如果你在Windows上修改了代码，需要同步到虚拟机：

```bash
# 主要需要同步的文件：
openarm_joint_state_pkg/openarm_joint_state_pkg/openarm_joint_state_subscriber.py
openarm_vision/openarm_vision/hand_eye_calibration.py
openarm_vision/openarm_vision/object_detector.py
openarm_vision/openarm_vision/vision_grasp_pipeline.py
openarm_vision/scripts/*.py
```

## 验证部署

### 在虚拟机上验证ArUco标记

```bash
ls -l /home/fw/desktop/openarm_ws/openarm_mujoco/v1/meshes/visual/markers/aruco_marker_0.png
```

应该看到文件存在，大小约为几KB。

### 验证代码同步

```bash
cd /home/fw/desktop/openarm_ws
colcon build --packages-select openarm_vision openarm_joint_state_pkg
source install/setup.bash
```

如果编译成功，说明代码同步正确。

## 快速测试

### 测试1：启动仿真

```bash
cd ~/openarm_ws
ros2 run openarm_joint_state_pkg joint_state_subscriber
```

如果没有报错"ArUco marker file not found"，说明标记文件正确。

### 测试2：测试标定节点

```bash
ros2 run openarm_vision hand_eye_calibration
```

应该能正常启动，等待标定指令。

## 常见问题

### Q: 虚拟机找不到ArUco标记文件？

**原因**：文件路径不匹配

**解决**：
1. 检查文件是否在正确位置：
   ```bash
   find ~/openarm_ws -name "aruco_marker_0.png"
   ```

2. 如果路径不同，需要修改以下文件中的路径：
   - `openarm_bimanual_cam_v2.xml` (第124行)
   - `generate_aruco_marker.py` (第55行)

### Q: 代码修改后虚拟机没有生效？

**原因**：忘记同步代码或重新编译

**解决**：
1. 确保从Windows复制了修改的文件到虚拟机
2. 重新编译：
   ```bash
   cd ~/openarm_ws
   colcon build --packages-select openarm_vision
   source install/setup.bash
   ```

### Q: 权限不足无法复制文件？

**解决**：
```bash
# 确保目录存在并有写权限
sudo mkdir -p /home/fw/desktop/openarm_ws/openarm_mujoco/v1/meshes/visual/markers
sudo chown -R $USER:$USER /home/fw/desktop/openarm_ws
```

## 开发工作流

1. **Windows上**：编辑代码和文档
2. **同步到虚拟机**：使用共享文件夹或SCP
3. **虚拟机上**：编译和测试
4. **调试**：根据虚拟机上的错误信息，回到Windows修改代码
5. **重复2-4**

## 提示

- 使用VS Code的Remote-SSH插件可以直接在Windows上编辑虚拟机中的文件
- 配置Git同步可以自动化代码同步过程
- 考虑使用Docker容器统一开发环境

---

**记住**：Windows只是代码编辑器，所有运行和测试都在Linux虚拟机上进行！
