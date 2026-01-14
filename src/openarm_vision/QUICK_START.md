# OpenArm 视觉抓取系统 - 简易启动指南

## 首次使用（手眼标定）- 需要3个终端

### 终端1：启动MuJoCo仿真和相机
```bash
cd ~/openarm_ws
ros2 run openarm_joint_state_pkg joint_state_subscriber
```
**作用**：运行MuJoCo仿真，发布相机图像、深度图、相机参数

---

### 终端2：启动手眼标定节点
```bash
cd ~/openarm_ws
ros2 run openarm_vision hand_eye_calibration
```
**作用**：提供标定服务，检测ArUco标记

---

### 终端3：运行自动标定脚本
```bash
cd ~/openarm_ws/src/openarm_vision/scripts
python3 auto_calibration.py
```
**作用**：自动移动机械臂，采集数据，计算标定结果

**结果**：生成 `hand_eye_calibration.yaml` 文件

---

## 日常使用（完整抓取流程）- 需要5个终端

### 终端1：启动MuJoCo仿真和相机
```bash
cd ~/openarm_ws
ros2 run openarm_joint_state_pkg joint_state_subscriber
```

---

### 终端2：启动手眼标定节点
```bash
cd ~/openarm_ws
ros2 run openarm_vision hand_eye_calibration
```
**说明**：会自动加载 `hand_eye_calibration.yaml`

---

### 终端3：启动物体检测器
```bash
cd ~/openarm_ws
ros2 run openarm_vision object_detector
```
**作用**：检测香蕉位置，发布到 `/banana_pose_vision`

---

### 终端4：启动抓取管道
```bash
cd ~/openarm_ws
ros2 run openarm_vision vision_grasp_pipeline
```
**作用**：等待抓取指令，执行抓取动作

---

### 终端5：执行抓取流程
```bash
cd ~/openarm_ws/src/openarm_vision/scripts
python3 run_vision_grasp.py
```
**作用**：触发完整的抓取流程

---

## 仅测试物体检测 - 需要3个终端

### 终端1：启动MuJoCo仿真
```bash
cd ~/openarm_ws
ros2 run openarm_joint_state_pkg joint_state_subscriber
```

---

### 终端2：启动物体检测器
```bash
cd ~/openarm_ws
ros2 run openarm_vision object_detector
```

---

### 终端3：查看检测结果
```bash
cd ~/openarm_ws
ros2 run openarm_vision debug_detection
```
**显示**：实时检测状态、物体位置、黄色像素数量等

---

## 快速复制命令（Linux）

### 首次标定（3个终端依次执行）：
```bash
# 终端1
cd ~/openarm_ws && ros2 run openarm_joint_state_pkg joint_state_subscriber

# 终端2
cd ~/openarm_ws && ros2 run openarm_vision hand_eye_calibration

# 终端3
cd ~/openarm_ws/src/openarm_vision/scripts && python3 auto_calibration.py
```

### 完整抓取（5个终端）：
```bash
# 终端1
cd ~/openarm_ws && ros2 run openarm_joint_state_pkg joint_state_subscriber

# 终端2
cd ~/openarm_ws && ros2 run openarm_vision hand_eye_calibration

# 终端3
cd ~/openarm_ws && ros2 run openarm_vision object_detector

# 终端4
cd ~/openarm_ws && ros2 run openarm_vision vision_grasp_pipeline

# 终端5
cd ~/openarm_ws/src/openarm_vision/scripts && python3 run_vision_grasp.py
```

---

## 注意事项

1. **所有终端都要先 cd 到工作空间**：
   ```bash
   cd ~/openarm_ws
   ```

2. **按顺序启动**：
   - 必须先启动终端1（仿真）
   - 其他节点可以任意顺序
   - 最后运行终端5（触发抓取）

3. **首次使用**：
   - 必须先运行标定流程
   - 生成 `hand_eye_calibration.yaml` 后才能抓取

4. **查看某个话题**：
   ```bash
   ros2 topic echo /banana_pose_vision
   ros2 topic echo /camera/color/image_raw
   ```

5. **如果某个节点卡住**：
   - Ctrl+C 停止
   - 重新运行该终端的命令

6. **使用tmux管理多终端（可选）**：
   ```bash
   # 安装tmux
   sudo apt install tmux

   # 创建会话
   tmux new -s openarm

   # 分割窗口：Ctrl+b 然后按 " (水平分割) 或 % (垂直分割)
   # 切换窗格：Ctrl+b 然后按方向键
   # 退出会话：Ctrl+b 然后按 d
   # 重新连接：tmux attach -t openarm
   ```
