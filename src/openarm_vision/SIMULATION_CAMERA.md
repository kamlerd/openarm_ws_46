# MuJoCo仿真相机使用指南

## 概述

在纯仿真环境中，我们使用MuJoCo的相机渲染功能来替代RealSense D435物理相机。

## 系统架构

```
┌─────────────────────┐
│  MuJoCo仿真器       │
│  (mujoco_ros2_control)│
└──────┬──────────────┘
       │ /joint_states
       ▼
┌─────────────────────┐      ┌──────────────────┐
│  MuJoCo相机桥接    │ ───► │  物体检测节点    │
│  (camera_bridge)    │      │  (object_detector)│
└─────────────────────┘      └──────┬───────────┘
       │ 发布:                        │ 发布:
       │ - /camera/color/image_raw   │ - /banana_pose
       │ - /camera/depth/image_raw   │ - TF transforms
       │ - /camera/color/camera_info │ - markers
       │ - TF: camera_link           │
       ▼                              ▼
┌────────────────────────────────────────────┐
│         视觉抓取流程节点                    │
│         (vision_grasp_pipeline)            │
└────────────────────────────────────────────┘
```

## 相机配置

相机已在MuJoCo模型中定义：

**位置** (相对于base_link):
- x: 0.040 m
- y: 0.000 m
- z: 0.620 m

**姿态** (欧拉角, 弧度):
- Roll:  3.14 (180°)
- Pitch: 0.78 (44.7°)
- Yaw:   1.57 (90°)

**相机参数**:
- FOV: 58° (垂直视野)
- 分辨率: 640x480
- 帧率: 15 Hz

## 使用方法

### 1. 完整系统启动

```bash
# 终端1: 启动MuJoCo仿真和MoveIt
ros2 launch openarm_moveit_config mujoco_demo.launch.py

# 终端2: 启动视觉系统（包含相机桥接）
ros2 launch openarm_vision vision_grasp.launch.py \
    robot_arm:=left \
    object_name:=banana \
    use_simulation:=true
```

### 2. 验证相机工作

查看发布的话题：

```bash
# 查看RGB图像
ros2 run rqt_image_view rqt_image_view /camera/color/image_raw

# 查看深度图像
ros2 run rqt_image_view rqt_image_view /camera/depth/image_raw

# 检查相机信息
ros2 topic echo /camera/color/camera_info
```

检查TF树：

```bash
# 查看TF变换
ros2 run tf2_tools view_frames

# 检查camera_link到base_link的变换
ros2 run tf2_ros tf2_echo base_link camera_link
```

### 3. 测试物体检测

```bash
# 查看检测到的物体位姿
ros2 topic echo /banana_pose

# 查看检测调试图像
ros2 run rqt_image_view rqt_image_view /detection/debug_image
```

## 工作原理

### MuJoCo相机桥接节点 (mujoco_camera_bridge)

1. **初始化**:
   - 加载MuJoCo模型文件 (scene.xml)
   - 创建独立的MuJoCo渲染器
   - 查找名为`d435`的相机

2. **同步机器人状态**:
   - 订阅 `/joint_states` 话题
   - 实时更新MuJoCo模型的关节位置
   - 使用正向运动学更新机器人姿态

3. **渲染和发布**:
   - 以15Hz频率渲染相机视图
   - 生成RGB图像和深度图像
   - 计算相机内参（基于FOV）
   - 发布到ROS 2话题

### 深度计算

MuJoCo返回归一化深度值 [0, 1]，需要转换为实际深度（米）：

```python
near = 0.01 * extent  # 最近距离
far = 10.0 * extent   # 最远距离
depth = near / (1.0 - depth_normalized * (1.0 - near / far))
```

## 性能优化

### 降低相机帧率

如果系统性能不足，可以降低相机发布频率：

```bash
ros2 launch openarm_vision vision_grasp.launch.py \
    use_simulation:=true \
    --ros-args \
    -p mujoco_camera_bridge.publish_rate:=10.0
```

### 降低分辨率

修改 `vision_grasp.launch.py` 中的参数：

```python
'image_width': 320,   # 从640降到320
'image_height': 240,  # 从480降到240
```

## 故障排除

### 1. 相机桥接启动失败

**问题**: `Camera d435 not found!`

**解决**:
```bash
# 检查MuJoCo模型中的相机定义
grep -A 3 'camera name=' openarm_mujoco/v1/scene.xml
```

确保相机名称为 `d435`。

### 2. 图像话题没有数据

**问题**: 话题存在但没有消息

**检查**:
```bash
# 检查节点是否运行
ros2 node list | grep mujoco_camera_bridge

# 检查节点日志
ros2 node info /mujoco_camera_bridge
```

**常见原因**:
- MuJoCo模型路径不正确
- `/joint_states` 没有发布（MuJoCo仿真没运行）

### 3. TF变换错误

**问题**: `Could not transform from camera_link to base_link`

**检查**:
```bash
# 查看TF树
ros2 run tf2_tools view_frames

# 检查static_transform_publisher是否运行
ros2 node list | grep camera_tf_publisher
```

### 4. 物体检测不工作

**问题**: 检测不到香蕉

**调试步骤**:

1. 确认相机能看到香蕉：
```bash
ros2 run rqt_image_view rqt_image_view /camera/color/image_raw
```

2. 检查香蕉位置：
```bash
# 香蕉应该在相机视野内
# 默认位置: (0.35, 0, 0.35)
# 相机位置: (0.04, 0, 0.62)
```

3. 调整HSV阈值 (config/object_detection.yaml):
```yaml
hsv_lower: [20, 100, 100]
hsv_upper: [30, 255, 255]
```

4. 查看HSV调试图像：
```bash
ros2 run rqt_image_view rqt_image_view /detection/mask
```

## 与真实相机的区别

| 特性 | MuJoCo仿真 | 真实RealSense D435 |
|------|------------|-------------------|
| 图像噪声 | 无 | 有传感器噪声 |
| 光照影响 | 完美照明 | 受环境光影响 |
| 深度精度 | 完美准确 | ±2% 误差 |
| 帧率 | 可调 (15Hz) | 最高30Hz |
| 延迟 | 极低 | ~50ms |
| 标定 | 完美内参 | 需要标定 |

## 高级配置

### 更改相机位置

如需调整相机位置，修改两处：

1. **MuJoCo模型** (`openarm_mujoco/v1/openarm_bimanual_cam_v2.xml`):
```xml
<body name="d435" pos="0.040 0 0.62" euler="3.14 0.780 1.57">
```

2. **TF发布** (`vision_grasp.launch.py`):
```python
arguments=[
    '0.040', '0', '0.62',  # x y z (更新为新位置)
    '3.14', '0.780', '1.57',  # roll pitch yaw (更新为新姿态)
    'base_link', 'camera_link'
]
```

### 添加多个相机

1. 在MuJoCo模型中添加新相机
2. 启动多个camera_bridge实例，使用不同参数
3. 重新映射话题名称

## 参考资料

- [MuJoCo Python文档](https://mujoco.readthedocs.io/en/stable/python.html)
- [MuJoCo渲染API](https://mujoco.readthedocs.io/en/stable/python.html#rendering)
- [ROS 2 TF2教程](https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Tf2-Main.html)
