# OpenArm Vision 测试检查清单

## 🧪 系统测试清单

### Phase 1: 基础设施测试

- [ ] **1.1 ROS 2环境**
  ```bash
  ros2 topic list
  ros2 node list
  ```
  期望: 无错误，能列出话题和节点

- [ ] **1.2 Python依赖**
  ```bash
  python3 << EOF
  import rclpy
  import cv2
  import numpy as np
  import pyrealsense2 as rs
  print("All dependencies OK")
  EOF
  ```
  期望: 打印 "All dependencies OK"

- [ ] **1.3 OpenArm包编译**
  ```bash
  cd ~/openarm_ws
  colcon build --packages-select openarm_vision
  ```
  期望: 无错误，编译成功

### Phase 2: 相机硬件测试 (真机)

- [ ] **2.1 RealSense设备识别**
  ```bash
  lsusb | grep Intel
  ```
  期望: 看到 Intel RealSense 设备

- [ ] **2.2 RealSense SDK测试**
  ```bash
  realsense-viewer
  ```
  期望: 能看到相机图像

- [ ] **2.3 ROS驱动测试**
  ```bash
  ros2 launch openarm_vision realsense.launch.py
  ```
  期望: 无错误启动，发布以下话题：
  - /camera/color/image_raw
  - /camera/depth/image_raw
  - /camera/depth/points
  - /camera/color/camera_info

- [ ] **2.4 图像质量检查**
  ```bash
  ros2 run rqt_image_view rqt_image_view
  ```
  检查项:
  - [ ] RGB图像清晰，无扭曲
  - [ ] 深度图像有效（非全黑）
  - [ ] 帧率稳定(~30fps)
  - [ ] 延迟 < 100ms

### Phase 3: 手眼标定测试

- [ ] **3.1 标定板准备**
  - [ ] ArUco标定板已打印
  - [ ] 标定板平整无弯曲
  - [ ] 标定板尺寸测量正确
  - [ ] 标定板固定到末端执行器

- [ ] **3.2 标记检测测试**
  ```bash
  ros2 launch openarm_vision hand_eye_calibration.launch.py
  ros2 run rqt_image_view rqt_image_view /calibration/debug_image
  ```
  期望:
  - [ ] 能检测到ArUco标记
  - [ ] 坐标轴正确显示
  - [ ] 标记ID正确

- [ ] **3.3 TF变换检查**
  ```bash
  ros2 run tf2_ros tf2_echo base_link openarm_left_hand_tcp
  ```
  期望: 显示有效的变换

- [ ] **3.4 采集标定样本**
  ```bash
  # 移动机器人到不同位置，每次执行
  ros2 service call /calibration/capture_sample std_srvs/srv/Trigger
  ```
  测试至少5个位置:
  - [ ] 位置1: 中心
  - [ ] 位置2: 左侧
  - [ ] 位置3: 右侧
  - [ ] 位置4: 高位
  - [ ] 位置5: 低位

- [ ] **3.5 计算标定**
  ```bash
  ros2 service call /calibration/compute std_srvs/srv/Trigger
  ```
  期望:
  - [ ] 标定成功
  - [ ] 平均误差 < 5mm
  - [ ] 最大误差 < 10mm

- [ ] **3.6 保存和加载**
  ```bash
  ros2 service call /calibration/save std_srvs/srv/Trigger
  ls hand_eye_calibration.yaml
  ros2 service call /calibration/load std_srvs/srv/Trigger
  ```
  期望:
  - [ ] 文件成功保存
  - [ ] 能成功加载

### Phase 4: 物体检测测试

- [ ] **4.1 检测节点启动**
  ```bash
  ros2 launch openarm_vision object_detection.launch.py
  ```
  期望: 无错误启动

- [ ] **4.2 HSV参数调试**
  ```bash
  ros2 run rqt_image_view rqt_image_view /detection/mask
  ```
  调整参数，确保:
  - [ ] 目标物体完全被识别（白色）
  - [ ] 背景被过滤（黑色）
  - [ ] 最小噪声

- [ ] **4.3 位姿估计验证**
  ```bash
  ros2 topic echo /banana_pose
  ```
  检查:
  - [ ] 位姿数据持续发布
  - [ ] 位置坐标合理
  - [ ] 方向四元数有效

- [ ] **4.4 可视化验证**
  ```bash
  rviz2
  # 添加 Marker, 话题: /detected_objects_markers
  # 添加 TF
  ```
  期望:
  - [ ] 能看到物体标记
  - [ ] 标记位置与实际相符
  - [ ] TF坐标系方向正确

### Phase 5: MoveIt集成测试

- [ ] **5.1 MoveIt启动**
  ```bash
  ros2 launch openarm_moveit_config demo.launch.py
  ```
  期望: MoveIt正常启动

- [ ] **5.2 规划测试**
  在RViz中:
  - [ ] 能拖动交互标记
  - [ ] 规划成功
  - [ ] 能执行运动

- [ ] **5.3 夹爪控制测试**
  ```bash
  ros2 action send_goal /left_hand_controller/gripper_cmd \
    control_msgs/action/GripperCommand \
    "{command: {position: 0.035, max_effort: 50.0}}"
  ```
  期望: 夹爪打开

  ```bash
  ros2 action send_goal /left_hand_controller/gripper_cmd \
    control_msgs/action/GripperCommand \
    "{command: {position: 0.0, max_effort: 50.0}}"
  ```
  期望: 夹爪闭合

### Phase 6: 抓取流程测试

- [ ] **6.1 启动抓取系统**
  ```bash
  ros2 launch openarm_vision vision_grasp.launch.py
  ```
  期望: 所有节点正常启动

- [ ] **6.2 触发抓取**
  ```bash
  ros2 service call /grasp/start std_srvs/srv/Trigger
  ```

- [ ] **6.3 流程验证**
  观察并记录每个阶段:
  - [ ] **检测阶段**: 检测到物体 (< 5秒)
  - [ ] **规划阶段**: 路径规划成功
  - [ ] **移动阶段**: 移动到预抓取位置
  - [ ] **接近阶段**: 笛卡尔直线接近物体
  - [ ] **抓取阶段**: 夹爪成功闭合
  - [ ] **提升阶段**: 物体被提起
  - [ ] **放置阶段**: 移动到放置位置
  - [ ] **释放阶段**: 夹爪打开
  - [ ] **返回阶段**: 回到初始位置

- [ ] **6.4 成功率测试**
  执行10次抓取，记录:
  - 成功次数: ___ / 10
  - 检测失败: ___ 次
  - 规划失败: ___ 次
  - 执行失败: ___ 次
  - 平均耗时: ___ 秒

### Phase 7: 性能测试

- [ ] **7.1 延迟测试**
  ```bash
  ros2 topic hz /camera/color/image_raw
  ros2 topic hz /banana_pose
  ```
  记录:
  - 相机帧率: ___ Hz (期望 ≥ 30)
  - 检测帧率: ___ Hz (期望 ≥ 10)

- [ ] **7.2 精度测试**
  - 放置一个已知位置的物体
  - 记录检测位置
  - 计算误差:
    - X轴误差: ___ mm
    - Y轴误差: ___ mm
    - Z轴误差: ___ mm
  - 期望: 所有轴误差 < 10mm

- [ ] **7.3 稳定性测试**
  - 连续运行30分钟
  - 记录:
    - 系统崩溃: 是/否
    - 内存泄漏: 是/否
    - CPU使用率: ___ %
    - 内存使用: ___ MB

### Phase 8: 鲁棒性测试

- [ ] **8.1 不同光照条件**
  - [ ] 强光下检测
  - [ ] 弱光下检测
  - [ ] 侧光下检测
  - [ ] 记录成功率变化

- [ ] **8.2 不同物体姿态**
  - [ ] 正面放置
  - [ ] 侧面放置
  - [ ] 倾斜放置
  - [ ] 记录检测成功率

- [ ] **8.3 遮挡测试**
  - [ ] 部分遮挡 (25%)
  - [ ] 中度遮挡 (50%)
  - [ ] 记录最大可接受遮挡

- [ ] **8.4 多物体测试**
  - [ ] 场景中有2个物体
  - [ ] 场景中有3个物体
  - [ ] 验证检测最近物体

### Phase 9: 安全测试

- [ ] **9.1 碰撞检测**
  - [ ] 在路径上放置障碍物
  - [ ] 验证规划能避障
  - [ ] 验证碰撞时能停止

- [ ] **9.2 急停测试**
  ```bash
  # 运动过程中
  ros2 service call /grasp/stop std_srvs/srv/Trigger
  ```
  期望: 机器人立即停止

- [ ] **9.3 限位测试**
  - [ ] 目标超出工作空间
  - [ ] 验证规划失败而非执行
  - [ ] 系统恢复正常

### Phase 10: 文档测试

- [ ] **10.1 README完整性**
  - [ ] 安装说明完整
  - [ ] 使用示例可运行
  - [ ] API文档完整

- [ ] **10.2 配置文件**
  - [ ] 所有参数有注释
  - [ ] 默认值合理
  - [ ] 示例配置可用

## 📊 测试报告模板

```
测试日期: ___________
测试人员: ___________
系统版本: ___________

### 测试环境
- ROS 2版本: ___________
- 相机型号: ___________
- 机器人型号: ___________
- 操作系统: ___________

### 测试结果汇总
- 通过项: ___ / ___
- 失败项: ___ / ___
- 跳过项: ___ / ___

### 主要问题
1. ___________
2. ___________
3. ___________

### 性能指标
- 抓取成功率: ____%
- 平均抓取时间: ___秒
- 检测精度: ±___mm
- 系统稳定性: ___小时无故障

### 建议改进
1. ___________
2. ___________

测试签名: ___________
```

## 🔍 故障记录模板

```
故障编号: ___________
发现日期: ___________
严重程度: [高/中/低]

### 故障描述
___________

### 复现步骤
1. ___________
2. ___________

### 预期行为
___________

### 实际行为
___________

### 日志信息
```bash
___________
```

### 解决方案
___________

### 验证结果
- [ ] 已修复
- [ ] 已验证
- [ ] 已关闭
```

---

**测试完成标准**: 所有Phase 1-6项目通过，Phase 7性能达标，Phase 8-9至少80%通过。
