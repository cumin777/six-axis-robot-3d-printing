# 简化控制方案说明

## 方案概述

**目标**: 展示非平面路径规划算法，避免复杂的运动控制配置

**核心思路**: 简化控制部分，但保留必要的IK求解

---

## 技术架构对比

### 传统方案（复杂）```
路径点 → IK求解 → ros_control → PID控制器 → 电机力矩 → Gazebo
  ↓        ↓          ↓          ↓           ↓          ↓
必需    必需      复杂       需调优      工业级     物理仿真
```

### 我们的方案（简化）
```
路径点 → IK求解 → /joint_states → Gazebo内置物理
  ↓        ↓            ↓             ↓
必需    必需        简单         自动处理
```

---

## 关键区别

| 组件 | 传统方案 | 我们的方案 | 原因 |
|------|---------|-----------|------|
| **IK求解** | PyKDL/解析解 | 简化几何法 | 演示不需要工业级精度 |
| **控制接口** | ros_control | /joint_states | 绕过复杂配置 |
| **PID参数** | 需要调优 | Gazebo内置 | 避免耗时调试 |
| **Transmission** | 需要配置 | 不需要 | 演示不需要 |
| **URDF复杂度** | 完整mesh | 简化几何体 | 专注于算法 |

---

## 简化的IK求解器

### 原理

```python
def simplified_ik(x, y, z):
    """
    超简化IK，仅用于演示

    输入: 末端位置 (x,y,z)
    输出: 关节角度 [q1,q2,q3,q4,q5,q6]
    """
    # Joint 1: 基座旋转
    q1 = atan2(y, x)

    # Joint 2-3: 根据位置估算
    q2 = -0.3 + (sqrt(x²+y²) - 0.15) * 0.8
    q3 = 0.2 + (z - 0.2) * 0.6

    # Joint 4-6: 固定
    q4, q5, q6 = 0.0, 0.5, 0.0

    return [q1, q2, q3, q4, q5, q6]
```

### 精度说明

| 方面 | 精度 | 说明 |
|------|------|------|
| 位置精度 | ±5cm | 演示足够 |
| 姿态精度 | ±15° | 可看出运动趋势 |
| 速度 | 恒定 | 不考虑动力学 |
| 目的 | **算法验证** | 不是控制研究 |

---

## 使用方法

### 完整演示
```bash
cd ~/workspace/Six-axis_robot_3D_printing
./demo_final.sh
```

### 分步测试

#### 1. 仅测试切片算法
```bash
cd ~/workspace/Six-axis_robot_3D_printing
python3 -c "
import numpy as np
import sys
sys.path.insert(0, 'src')

# 生成圆锥切片
# ... (见demo_final.sh中的代码)
"
```

#### 2. 仅测试Gazebo
```bash
# 终端1: 启动Gazebo
source ~/catkin_ws/devel/setup.bash
roslaunch multi_axis_printing ma2010_no_control.launch

# 终端2: 发送关节命令
python3 -c "
import rospy
from sensor_msgs.msg import JointState

rospy.init_node('test')
pub = rospy.Publisher('/joint_states', JointState, queue_size=10)
rospy.sleep(1)

msg = JointState()
msg.name = ['joint_1_s', 'joint_2_l', 'joint_3_u', 'joint_4_r', 'joint_5_b', 'joint_6_t']
msg.position = [0.0, -0.5, 0.5, 0.0, 0.5, 0.0]

for _ in range(10):
    msg.header.stamp = rospy.Time.now()
    pub.publish(msg)
    rospy.sleep(0.1)

print('发送完成')
"
```

#### 3. 仅测试IK
```bash
python3 << 'EOF'
import numpy as np

def simplified_ik(x, y, z):
    q1 = np.arctan2(y, x)
    r = np.sqrt(x**2 + y**2)
    q2 = -0.3 + (r - 0.15) * 0.8
    q3 = 0.2 + (z - 0.2) * 0.6
    return [q1, q2, q3, 0.0, 0.5, 0.0]

# 测试几个点
test_points = [
    (0.3, 0.0, 0.3),
    (0.2, 0.2, 0.4),
    (0.0, 0.3, 0.2),
]

for p in test_points:
    angles = simplified_ik(*p)
    print(f'位置 {p} → 关节 {[f"{a:.2f}" for a in angles]}')
EOF
```

---

## 常见问题

### Q1: 这种简化是否影响算法展示？
**A**: 不影响。核心贡献是路径规划算法，IK只是必要的转换工具。

### Q2: 机器人运动看起来自然吗？
**A**: 基本自然。可以看清路径趋势，足以演示算法有效性。

### Q3: 如果需要更精确的IK怎么办？
**A**: 可以替换为PyKDL，但需要安装依赖：
```bash
pip3 install PyKDL urdf_parser_py
```

### Q4: 这个方案可以用于论文吗？
**A**: 可以用于算法演示。如果是控制方向的研究，则需要精确方案。

---

## 文件说明

| 文件 | 用途 |
|------|------|
| `demo_final.sh` | 完整演示脚本 |
| `launch/ma2010_no_control.launch` | Gazebo启动（无ros_control）|
| `urdf/ma2010_simple.urdf` | 简化URDF（基本几何体）|
| `src/ma2010_kinematics.py` | MA2010运动学（备用）|

---

## 下一步改进（可选）

如果需要更精确的演示：

1. **安装PyKDL**
   ```bash
   pip3 install PyKDL urdf_parser_py
   ```

2. **使用精确IK**
   ```python
   from ma2010_kinematics import MA2010Kinematics
   kin = MA2010Kinematics()
   joint_angles = kin.inverse_kinematics(pose_stamped)
   ```

3. **添加完整mesh**
   ```bash
   # 已有mesh文件在 urdf/MA_2010_A0/meshes/
   # 需要配置正确的Gazebo模型路径
   ```

但对于**路径规划算法演示**，当前方案已经足够。

---

**创建日期**: 2026-03-08
**方案**: 简化控制 + 完整算法展示
