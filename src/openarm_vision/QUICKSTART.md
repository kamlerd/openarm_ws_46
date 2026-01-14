# OpenArm Vision 快速开始指南

本指南帮助你快速上手OpenArm视觉系统，完成从相机测试到抓取的全流程。

## 🚀 5分钟快速测试（仿真环境）

### 步骤1: 编译安装

```bash
cd ~/openarm_ws
colcon build --packages-select openarm_vision
source install/setup.bash
```

### 步骤2: 启动机器人仿真

在虚拟机中启动：

```bash
ros2 launch openarm_moveit_config mujoco_demo.launch.py
```

### 步骤3: 测试视觉抓取（使用仿真相机）

在新终端：

```bash
# 启动视觉抓取系统（使用MuJoCo仿真相机）
ros2 launch openarm_vision vision_grasp.launch.py use_simulation:=true

# 触发抓取
ros2 service call /grasp/start std_srvs/srv/Trigger
```

## 📷 真机部署完整流程

### 前置条件检查

```bash
# 1. 检查RealSense相机
realsense-viewer

# 2. 检查Python依赖
python3 -c "import pyrealsense2; import cv2; print('Dependencies OK')"

# 3. 检查ROS 2安装
ros2 pkg list | grep openarm
```

### 第一步: 测试相机驱动

```bash
# 启动RealSense
ros2 launch openarm_vision realsense.launch.py

# 在新终端查看图像
ros2 run rqt_image_view rqt_image_view
# 选择话题: /camera/color/image_raw
```

✅ **验证**: 能看到清晰的RGB图像

### 第二步: 手眼标定

#### 2.1 准备标定板

1. 打印ArUco标定板 (ID=0, 50mm)
2. 将标定板固定到机械臂末端执行器

#### 2.2 启动标定系统

```bash
# 终端1: 启动机器人
ros2 launch openarm_moveit_config demo.launch.py  # 或真机启动命令

# 终端2: 启动标定
ros2 launch openarm_vision hand_eye_calibration.launch.py \
    robot_arm:=left \
    marker_size:=0.05
```

#### 2.3 自动标定（推荐）

```bash
# 终端3: 运行自动标定脚本
ros2 run openarm_vision calibration_helper

# 脚本会自动：
# - 移动机器人到8个预定义位置
# - 在每个位置采集标定数据
# - 计算并保存标定结果
```

#### 2.4 手动标定（可选）

如果自动标定失败，可以手动采集：

```bash
# 移动机器人到第一个位置（确保标定板可见）
# 然后采集
ros2 service call /calibration/capture_sample std_srvs/srv/Trigger

# 重复以上步骤5-10次，每次不同位置

# 计算标定
ros2 service call /calibration/compute std_srvs/srv/Trigger

# 保存结果
ros2 service call /calibration/save std_srvs/srv/Trigger
```

✅ **验证**: 标定平均误差 < 5mm

### 第三步: 调试物体检测

#### 3.1 启动检测节点

```bash
ros2 launch openarm_vision object_detection.launch.py \
    object_name:=banana \
    use_camera:=true
```

#### 3.2 调整HSV参数

查看实时掩码：

```bash
ros2 run rqt_image_view rqt_image_view /detection/mask
```

如果检测不准确，编辑配置文件：

```bash
nano ~/openarm_ws/src/openarm_vision/config/object_detection.yaml
```

修改HSV值后重启检测节点。

#### 3.3 验证检测结果

```bash
# 查看检测到的位姿
ros2 topic echo /banana_pose

# 在RViz中可视化
rviz2
# 添加 Marker 显示，话题: /detected_objects_markers
# 添加 TF，显示坐标系: banana
```

✅ **验证**: 能够稳定检测物体，位姿合理

### 第四步: 完整抓取测试

```bash
# 启动完整系统
ros2 launch openarm_vision vision_grasp.launch.py \
    robot_arm:=left \
    object_name:=banana \
    use_simulation:=false

# 触发抓取
ros2 service call /grasp/start std_srvs/srv/Trigger
```

观察机器人执行：
1. ✓ 检测物体
2. ✓ 移动到预抓取位置
3. ✓ 接近物体
4. ✓ 闭合夹爪
5. ✓ 提升物体
6. ✓ 移动到放置位置
7. ✓ 释放物体
8. ✓ 返回初始位置

## 🔧 故障排除

### 问题1: 相机无法打开

```bash
# 检查USB连接
lsusb | grep Intel

# 检查权限
sudo chmod 666 /dev/bus/usb/*/*

# 重启udev规则
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### 问题2: 检测不到ArUco标记

- 确保光照充足
- 检查标记是否平整
- 调整相机焦距
- 验证marker_id和marker_size参数

```bash
# 查看调试图像
ros2 run rqt_image_view rqt_image_view /calibration/debug_image
```

### 问题3: 物体检测不稳定

**调整HSV范围**:
```yaml
# 更宽松的范围
hsv_lower: [15, 80, 80]
hsv_upper: [35, 255, 255]
```

**增加最小面积**:
```yaml
min_area: 2000  # 过滤小噪声
```

**改善环境**:
- 使用均匀光照
- 避免背景颜色干扰
- 保持物体在相机最佳距离(0.3-1.0m)

### 问题4: 抓取位置不准

1. 重新执行手眼标定
2. 检查TF树：
```bash
ros2 run tf2_tools view_frames
evince frames.pdf
```
3. 验证标定文件：
```bash
cat hand_eye_calibration.yaml
```

### 问题5: MoveIt规划失败

- 检查目标位置是否在工作空间内
- 增加规划时间
- 检查碰撞配置
- 验证关节限位

## 📊 性能优化建议

### 提高检测帧率

```yaml
# config/object_detection.yaml
publish_rate: 30.0  # 从10提高到30
```

### 降低点云计算负载

```python
# 在realsense_driver.py中
enable_pointcloud: false  # 如果不需要点云
```

### 减少网络延迟

- 使用本地计算而非远程
- 降低图像分辨率至640x480
- 使用图像压缩传输

## 🎯 最佳实践

1. **标定**:
   - 每周重新标定一次
   - 标定后验证精度
   - 保存多个标定结果备份

2. **检测**:
   - 为每种物体单独调整HSV参数
   - 使用一致的光照条件
   - 定期清洁相机镜头

3. **抓取**:
   - 先在仿真中测试
   - 逐步降低速度限制
   - 设置安全区域限位

4. **维护**:
   - 定期检查相机固定
   - 验证TF变换关系
   - 监控系统性能指标

## 📚 下一步学习

- 添加更多物体类别检测
- 实现多物体同时抓取
- 集成力控抓取
- 添加碰撞恢复策略
- 实现自适应抓取点计算

## 💡 示例应用场景

### 场景1: 分拣任务

```python
# 循环检测和抓取多个物体
while rclpy.ok():
    # 检测物体
    # 抓取
    # 分类放置
    pass
```

### 场景2: 双臂协作

```bash
# 启动双臂抓取
ros2 launch openarm_vision vision_grasp.launch.py robot_arm:=left &
ros2 launch openarm_vision vision_grasp.launch.py robot_arm:=right &
```

### 场景3: 动态物体跟踪

启用连续检测模式，实时更新物体位姿。

## 📞 获取帮助

- 查看完整文档: `README.md`
- 报告问题: GitHub Issues
- 社区讨论: OpenArm Discord

---

**祝你使用愉快！** 🤖✨
