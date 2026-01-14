# 香蕉位置随机化使用指南

## 问题

默认情况下，MuJoCo场景中的香蕉位置是**硬编码**的：
```xml
<body name="banana" pos="0.35 0 0.35" euler="0 0 1.57">
```

这导致：
- ❌ 每次测试都在相同位置
- ❌ 无法验证不同位置的抓取
- ❌ 无法测试检测算法的鲁棒性
- ❌ 缺乏真实场景的随机性

## 解决方案

我们提供了**两种方法**来随机化物体位置：

### 方法1: 启动前修改XML文件（推荐）

在启动MuJoCo仿真**之前**运行脚本修改`scene.xml`。

#### 基本用法

```bash
# 编译包（首次使用）
cd ~/openarm_ws
colcon build --packages-select openarm_vision
source install/setup.bash

# 随机化香蕉位置
ros2 run openarm_vision randomize_scene

# 现在启动仿真
ros2 launch openarm_moveit_config mujoco_demo.launch.py
```

每次运行`randomize_scene`都会生成新的随机位置！

#### 高级用法

**自定义工作空间范围：**
```bash
ros2 run openarm_vision randomize_scene \
    --x-min 0.3 --x-max 0.6 \
    --y-min -0.2 --y-max 0.2 \
    --z-min 0.2 --z-max 0.4
```

**只随机化位置，不随机姿态：**
```bash
ros2 run openarm_vision randomize_scene --no-orient
```

**指定XML文件路径：**
```bash
ros2 run openarm_vision randomize_scene \
    --xml /path/to/your/scene.xml
```

**恢复原始位置：**
```bash
ros2 run openarm_vision randomize_scene --restore
```

**测试多个随机位置：**
```bash
ros2 run openarm_vision randomize_scene --count 5
```

#### Python脚本中使用

```python
from openarm_vision.randomize_scene import randomize_object_position

# 随机化香蕉位置
randomize_object_position(
    xml_path='/home/fw/desktop/openarm_ws/openarm_mujoco/v1/scene.xml',
    object_name='banana',
    x_range=(0.2, 0.5),
    y_range=(-0.3, 0.3),
    z_range=(0.3, 0.5),
    randomize_orientation=True,
    backup=True
)
```

### 方法2: 运行时动态修改（实验性）

在MuJoCo仿真**运行中**通过ROS服务随机化位置。

#### 使用步骤

```bash
# 1. 启动仿真
ros2 launch openarm_moveit_config mujoco_demo.launch.py

# 2. 在新终端启动随机化节点
ros2 run openarm_vision object_randomizer

# 3. 触发随机化
ros2 service call /object/randomize std_srvs/srv/Trigger
```

**注意**: 这个方法目前是实验性的，因为需要直接修改运行中的MuJoCo数据结构。

## 完整测试工作流

### 自动化批量测试

创建一个测试脚本 `test_random_grasping.sh`:

```bash
#!/bin/bash

echo "Starting automated grasp testing with randomized positions..."

# 测试次数
NUM_TESTS=10

for i in $(seq 1 $NUM_TESTS)
do
    echo ""
    echo "========== Test $i/$NUM_TESTS =========="

    # 1. 随机化香蕉位置
    echo "Randomizing banana position..."
    ros2 run openarm_vision randomize_scene --no-backup

    # 2. 启动仿真（假设已在运行，或在后台启动）
    # ros2 launch openarm_moveit_config mujoco_demo.launch.py &
    # sleep 5

    # 3. 触发抓取
    echo "Starting grasp..."
    ros2 service call /grasp/start std_srvs/srv/Trigger

    # 4. 等待完成
    sleep 30

    # 5. 记录结果（可以通过topic或日志分析）
    echo "Test $i completed"

done

echo ""
echo "All tests completed!"
```

使用：
```bash
chmod +x test_random_grasping.sh
./test_random_grasping.sh
```

### Python自动化测试

```python
#!/usr/bin/env python3
import subprocess
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

class AutomatedGraspTester(Node):
    def __init__(self):
        super().__init__('grasp_tester')
        self.grasp_client = self.create_client(Trigger, '/grasp/start')

    def run_test(self, num_tests=10):
        results = []

        for i in range(num_tests):
            print(f'\n========== Test {i+1}/{num_tests} ==========')

            # Randomize position
            subprocess.run(['ros2', 'run', 'openarm_vision',
                          'randomize_scene', '--no-backup'])

            time.sleep(2)

            # Trigger grasp
            request = Trigger.Request()
            future = self.grasp_client.call_async(request)
            rclpy.spin_until_future_complete(self, future)

            result = future.result()
            results.append(result.success)

            print(f'Result: {"SUCCESS" if result.success else "FAILED"}')
            time.sleep(25)

        # Statistics
        success_rate = sum(results) / len(results) * 100
        print(f'\n{"="*50}')
        print(f'Success Rate: {success_rate:.1f}% ({sum(results)}/{len(results)})')
        print(f'{"="*50}')

def main():
    rclpy.init()
    tester = AutomatedGraspTester()
    tester.run_test(num_tests=10)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

## 工作空间范围建议

根据OpenArm机器人的工作空间，推荐的范围：

```python
# 保守范围（高成功率）
x_range = (0.3, 0.5)   # 30-50cm 前方
y_range = (-0.2, 0.2)  # 左右 ±20cm
z_range = (0.25, 0.4)  # 高度 25-40cm

# 标准范围（推荐）
x_range = (0.2, 0.6)   # 20-60cm 前方
y_range = (-0.3, 0.3)  # 左右 ±30cm
z_range = (0.2, 0.5)   # 高度 20-50cm

# 挑战范围（测试极限）
x_range = (0.15, 0.7)  # 15-70cm 前方
y_range = (-0.4, 0.4)  # 左右 ±40cm
z_range = (0.15, 0.6)  # 高度 15-60cm
```

## 安全注意事项

1. **备份自动创建**: 每次修改XML时会自动创建带时间戳的备份
2. **恢复原始**: 使用 `--restore` 恢复到最近的备份
3. **碰撞检查**: 确保随机位置不会导致初始碰撞
4. **高度限制**: Z轴最小值建议 ≥ 0.15m（桌面高度）

## 故障排除

### 问题1: 香蕉生成在地面下

**原因**: Z轴最小值太小

**解决**:
```bash
ros2 run openarm_vision randomize_scene --z-min 0.2
```

### 问题2: 机器人无法到达

**原因**: 位置超出工作空间

**解决**: 缩小XYZ范围
```bash
ros2 run openarm_vision randomize_scene \
    --x-min 0.3 --x-max 0.5 \
    --y-min -0.2 --y-max 0.2
```

### 问题3: 修改后仿真崩溃

**原因**: XML格式错误

**解决**: 恢复备份
```bash
ros2 run openarm_vision randomize_scene --restore
```

### 问题4: 找不到香蕉

**原因**: 物体名称错误

**解决**: 检查scene.xml中的body名称
```bash
grep -n "body name=" /path/to/scene.xml
ros2 run openarm_vision randomize_scene --object your_object_name
```

## 高级技巧

### 创建固定测试位置集

```python
import numpy as np
from openarm_vision.randomize_scene import randomize_object_position

# 定义测试位置
test_positions = [
    {'x': 0.35, 'y': 0.0, 'z': 0.35},   # 中心
    {'x': 0.25, 'y': -0.25, 'z': 0.3},  # 左前
    {'x': 0.25, 'y': 0.25, 'z': 0.3},   # 右前
    {'x': 0.45, 'y': 0.0, 'z': 0.45},   # 远高
    {'x': 0.30, 'y': 0.0, 'z': 0.25},   # 近低
]

xml_path = '/home/fw/desktop/openarm_ws/openarm_mujoco/v1/scene.xml'

for i, pos in enumerate(test_positions):
    print(f'Test position {i+1}: {pos}')
    # 手动设置固定位置
    # ... (需要直接修改XML)
```

### 集成到Launch文件

创建 `randomized_grasp.launch.py`:

```python
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

def generate_launch_description():
    # Randomize scene before launch
    randomize = ExecuteProcess(
        cmd=['ros2', 'run', 'openarm_vision', 'randomize_scene'],
        output='screen'
    )

    # Wait then launch simulation
    launch_sim = TimerAction(
        period=2.0,
        actions=[
            # Your simulation launch here
        ]
    )

    return LaunchDescription([
        randomize,
        launch_sim,
    ])
```

## 总结

✅ **推荐使用方法1**（启动前修改XML）- 简单可靠
✅ **每次测试前运行** `randomize_scene`
✅ **记录测试数据**以评估成功率
✅ **逐步扩大范围**从保守到挑战

现在你可以在**不同位置和姿态**下测试你的视觉抓取系统了！🎯
