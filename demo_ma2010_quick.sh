#!/bin/bash
#
# MA2010 快速演示 - 使用简化的Gazebo控制
# 不使用ros_control，直接通过/joint_states控制
#

set -e

GREEN='\033[0;32m'
RED='\033[0;31m'
NC='\033[0m'

WORK_DIR="$HOME/workspace/Six-axis_robot_3D_printing"
cd "$WORK_DIR"
export PYTHONPATH="$WORK_DIR/src:$PYTHONPATH"

echo "========================================"
echo "MA2010 快速演示 (简化版)"
echo "========================================"

# 清理
echo "清理环境..."
killall -9 rosmaster roslaunch roscore gzserver gzclient python3 2>/dev/null || true
sleep 2

# 生成测试数据
echo ""
echo "[1/4] 生成切片数据..."
python3 << 'EOF'
import numpy as np
import sys
sys.path.insert(0, 'src')

# 生成简单圆锥切片
num_layers = 10
points_per_layer = 50
cone_height = 0.4
base_radius = 0.3

all_data = []
for layer in range(num_layers):
    z = 0.05 + layer * (cone_height / num_layers)
    r = base_radius * (1 - (layer / num_layers))

    for i in range(points_per_layer):
        theta = 2 * np.pi * i / points_per_layer
        x = r * np.cos(theta)
        y = r * np.sin(theta)

        # 法向量（圆锥表面）
        cone_angle = np.arctan(base_radius / cone_height)
        nx = np.cos(theta) * np.sin(cone_angle)
        ny = np.sin(theta) * np.sin(cone_angle)
        nz = np.cos(cone_angle)

        all_data.append([layer, x, y, z, nx, ny, nz])

data = np.array(all_data)
np.savetxt("/tmp/ma2010_simple.csv", data, delimiter=',',
          header='layer,x,y,z,nx,ny,nz', comments='')
print(f"✓ 生成了 {len(data)} 个点")
EOF

# 启动Gazebo
echo ""
echo "[2/4] 启动Gazebo..."
source ~/catkin_ws/devel/setup.bash

# 启动rosmaster
rosmaster &
sleep 2

# 启动Gazebo with simplified MA2010
roslaunch multi_axis_printing ma2010_simple.launch &
GAZEBO_PID=$!

echo "等待Gazebo启动..."
for i in {1..20}; do
    sleep 1
    echo -n "."
    if timeout 1 rostopic echo /joint_states >/dev/null 2>&1; then
        echo ""
        echo -e "${GREEN}✓ Gazebo启动完成${NC}"
        break
    fi
done

# 初始化位置
echo ""
echo "[3/4] 初始化MA2010..."
sleep 2

# 使用joint_state_publisher直接控制关节
python3 << 'EOF'
import rospy
from sensor_msgs.msg import JointState
import time

rospy.init_node('ma2010_init')

pub = rospy.Publisher('/joint_states', JointState, queue_size=10)

# 等待连接
time.sleep(1)

# 初始位置 (弧度)
init_pos = [0.0, -0.5, 0.5, 0.0, 0.5, 0.0]
joint_names = ['joint_1_s', 'joint_2_l', 'joint_3_u', 'joint_4_r', 'joint_5_b', 'joint_6_t']

msg = JointState()
msg.name = joint_names
msg.position = init_pos
msg.velocity = [0.0] * 6
msg.effort = [0.0] * 6

# 发送10次确保到达
for i in range(10):
    msg.header.stamp = rospy.Time.now()
    pub.publish(msg)
    time.sleep(0.1)

print("✓ MA2010初始化完成")
EOF

# 演示运动
echo ""
echo "[4/4] 执行演示运动..."
echo "机械臂将沿路径移动..."

python3 << 'EOF'
import rospy
import numpy as np
from sensor_msgs.msg import JointState
import time

rospy.init_node('ma2010_demo')

pub = rospy.Publisher('/joint_states', JointState, queue_size=10)

# 读取数据
data = np.loadtxt('/tmp/ma2010_simple.csv', delimiter=',', skiprows=1)

joint_names = ['joint_1_s', 'joint_2_l', 'joint_3_u', 'joint_4_r', 'joint_5_b', 'joint_6_t']

# 简化的逆运动学（仅用于演示）
def simple_ik(x, y, z):
    """非常简化的IK，仅用于演示运动"""
    q1 = np.arctan2(y, x)  # 基座旋转
    r = np.sqrt(x**2 + y**2)
    q2 = -0.3 + (r - 0.2) * 0.5  # 肩部
    q3 = 0.3 + (z - 0.3) * 0.5   # 肘部
    q4 = 0.0
    q5 = 0.5
    q6 = 0.0
    return [q1, q2, q3, q4, q5, q6]

print(f"开始执行 {len(data)} 个路径点...")

# 每10个点取一个
step = 10
for i in range(0, len(data), step):
    point = data[i]
    x, y, z = point[1], point[2], point[3]

    # 计算关节角度
    angles = simple_ik(x, y, z)

    # 发布
    msg = JointState()
    msg.name = joint_names
    msg.position = angles
    msg.velocity = [0.0] * 6
    msg.effort = [0.0] * 6
    msg.header.stamp = rospy.Time.now()

    pub.publish(msg)

    if i % 50 == 0:
        print(f"  进度: {i}/{len(data)}")

    time.sleep(0.05)

print("✓ 演示完成")
EOF

echo ""
echo "========================================"
echo -e "${GREEN}演示完成！${NC}"
echo "========================================"
echo ""
echo "Gazebo窗口应该还在运行，可以观察机器人姿态"
echo "按 Ctrl+C 退出"
echo ""

wait
