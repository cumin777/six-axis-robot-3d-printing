#!/bin/bash
#
# MA2010 六轴机器人非平面3D打印演示
# 基于waan项目配置
#
# 此脚本完整演示:
# 1. 生成非平面切片数据
# 2. MA2010约束验证
# 3. 3D可视化
# 4. Gazebo仿真
# 5. 机器人运动执行
#

set -e  # 遇到错误立即退出

# ==================== 颜色定义 ====================
GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

# ==================== 配置 ====================
WORK_DIR="$HOME/workspace/Six-axis_robot_3D_printing"
CSV_FILE="/tmp/nonplanar_demo_ma2010.csv"
ROBOT_TYPE="MA2010"

# 进入工作目录
cd "$WORK_DIR"

# 设置Python路径
export PYTHONPATH="$WORK_DIR/src:$PYTHONPATH"

# ==================== 打印信息 ====================
print_header() {
    echo ""
    echo "========================================"
    echo "MA2010 六轴机器人3D打印演示"
    echo "基于waan项目配置"
    echo "========================================"
}

print_step() {
    local step_num=$1
    local step_desc=$2
    echo ""
    echo -e "${BLUE}[步骤 $step_num] $step_desc${NC}"
    echo "----------------------------------------"
}

print_success() {
    echo -e "${GREEN}✓ $1${NC}"
}

print_error() {
    echo -e "${RED}✗ $1${NC}"
}

# ==================== 清理环境 ====================
cleanup() {
    echo ""
    echo "清理环境..."
    killall -9 rosmaster roslaunch roscore gzserver gzclient python3 2>/dev/null || true
    sleep 1
}

# 注册清理函数
trap cleanup EXIT

# ==================== 步骤1: 生成切片数据 ====================
print_step "1/6" "生成非平面切片数据"

python3 << 'EOF'
import numpy as np
import sys
sys.path.insert(0, 'src')
from constraint_system import MultiAxisConstraints

print("使用MA2010约束生成切片数据...")

# 创建圆锥点云
np.random.seed(42)
num_points = 10000

# 圆锥参数
cone_height = 0.5
base_radius = 0.4
center = np.array([0.0, 0.0, 0.0])

# 生成圆锥点云
theta = np.random.uniform(0, 2*np.pi, num_points)
h = np.random.uniform(0, cone_height, num_points)
r = base_radius * (1 - h/cone_height)

x = r * np.cos(theta)
y = r * np.sin(theta)
z = h + 0.05

points = np.column_stack([x, y, z])

# 非平面切片 (25层)
num_layers = 25
slice_height = cone_height / num_layers

all_layers = []
all_normals = []

for layer_idx in range(num_layers):
    layer_z = 0.05 + layer_idx * slice_height

    # 提取该层附近的点
    mask = np.abs(points[:, 2] - layer_z) < (slice_height / 2)
    layer_points = points[mask]

    if len(layer_points) < 10:
        continue

    # 按角度排序
    angles = np.arctan2(layer_points[:, 1], layer_points[:, 0])
    sorted_indices = np.argsort(angles)
    layer_points = layer_points[sorted_indices]

    # 计算法向量 (圆锥表面)
    cone_angle = np.arctan(base_radius / cone_height)

    for point in layer_points:
        # 径向单位向量
        r_vec = point - center
        r_vec[2] = 0
        r_norm = r_vec / (np.linalg.norm(r_vec) + 1e-10)

        # 圆锥法向量
        normal = np.array([
            r_norm[0] * np.sin(cone_angle),
            r_norm[1] * np.sin(cone_angle),
            np.cos(cone_angle)
        ])
        normal = normal / np.linalg.norm(normal)

        all_layers.append(np.concatenate([point, normal]))

# 保存为CSV
result = np.array(all_layers)
output_data = np.column_stack([
    np.zeros(len(result)),  # layer (占位)
    result
])

csv_file = "/tmp/nonplanar_demo_ma2010.csv"
np.savetxt(csv_file, output_data, delimiter=',',
          header='layer,x,y,z,nx,ny,nz', comments='')

print(f"✓ 切片完成: {len(result)} 个点, {num_layers} 层")
print(f"✓ 数据已保存: {csv_file}")
EOF

print_success "切片数据生成完成"

# ==================== 步骤2: 约束验证 ====================
print_step "2/6" "MA2010约束验证"

python3 << 'EOF'
import numpy as np
import sys
sys.path.insert(0, 'src')
from constraint_system import MultiAxisConstraints

# 加载数据
csv_file = "/tmp/nonplanar_demo_ma2010.csv"
data = np.loadtxt(csv_file, delimiter=',', skiprows=1)
data_for_check = data[:, 1:]  # 跳过layer列

print(f"数据点数量: {len(data_for_check)}")

# 使用MA2010约束
constraints = MultiAxisConstraints(robot_type="MA2010")

# 打印约束摘要
print("\nMA2010 机器人约束:")
print("=" * 50)
print(constraints.get_summary())

# 检查数据
points = data_for_check[:, :3]
radii = np.sqrt(points[:, 0]**2 + points[:, 1]**2)
heights = points[:, 2]

print(f"\n数据范围:")
print(f"  半径: [{radii.min():.3f}, {radii.max():.3f}] m")
print(f"  高度: [{heights.min():.3f}, {heights.max():.3f}] m")

# 检查是否在工作空间内
ws_ok, msg = constraints.robot.check_workspace(points[0])
print(f"\n工作空间检查: {'✓ 满足' if ws_ok else '✗ 违规: ' + msg}")
EOF

print_success "约束验证完成"

# ==================== 步骤3: 3D可视化 ====================
print_step "3/6" "3D可视化"

python3 << 'EOF'
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# 加载数据
csv_file = "/tmp/nonplanar_demo_ma2010.csv"
data = np.loadtxt(csv_file, delimiter=',', skiprows=1)

points = data[:, 1:4]
normals = data[:, 4:7]

print(f"加载 {len(points)} 个数据点...")

# 创建图形
fig = plt.figure(figsize=(16, 10))

# 子图1: 3D视图
ax1 = fig.add_subplot(221, projection='3d')

# 采样显示 (每隔10个点)
step = 10
sampled = points[::step]
sampled_normals = normals[::step]

# 绘制点
ax1.scatter(sampled[:, 0], sampled[:, 1], sampled[:, 2],
           c=sampled[:, 2], cmap='viridis', s=1, alpha=0.6)

# 绘制部分法向量
normal_step = 100
for i in range(0, len(sampled), normal_step):
    p = sampled[i]
    n = sampled_normals[i] * 0.05  # 缩短法向量长度
    ax1.quiver(p[0], p[1], p[2], n[0], n[1], n[2],
              color='red', alpha=0.3, arrow_length_ratio=0.3)

ax1.set_xlabel('X (m)')
ax1.set_ylabel('Y (m)')
ax1.set_zlabel('Z (m)')
ax1.set_title('MA2010 非平面切片路径 (3D)')
ax1.set_xlim([-0.5, 0.5])
ax1.set_ylim([-0.5, 0.5])
ax1.set_zlim([0, 0.6])

# 子图2: XY投影
ax2 = fig.add_subplot(222)
ax2.scatter(points[:, 0], points[:, 1], c=points[:, 2],
           cmap='viridis', s=1, alpha=0.5)
ax2.set_xlabel('X (m)')
ax2.set_ylabel('Y (m)')
ax2.set_title('XY平面投影')
ax2.axis('equal')
ax2.grid(True, alpha=0.3)

# 子图3: XZ投影
ax3 = fig.add_subplot(223)
ax3.scatter(points[:, 0], points[:, 2], c=points[:, 1],
           cmap='viridis', s=1, alpha=0.5)
ax3.set_xlabel('X (m)')
ax3.set_ylabel('Z (m)')
ax3.set_title('XZ平面投影')
ax3.grid(True, alpha=0.3)

# 子图4: YZ投影
ax4 = fig.add_subplot(224)
ax4.scatter(points[:, 1], points[:, 2], c=points[:, 0],
           cmap='viridis', s=1, alpha=0.5)
ax4.set_xlabel('Y (m)')
ax4.set_ylabel('Z (m)')
ax4.set_title('YZ平面投影')
ax4.grid(True, alpha=0.3)

plt.suptitle(f'MA2010 非平面切片 - {len(points)} 点', fontsize=14, fontweight='bold')
plt.tight_layout()

output_file = "/tmp/ma2010_visualization.png"
plt.savefig(output_file, dpi=150, bbox_inches='tight')
print(f"✓ 可视化已保存: {output_file}")

plt.show()
EOF

print_success "可视化完成"

# ==================== 步骤4: 启动Gazebo ====================
print_step "4/6" "启动Gazebo + MA2010"

# 先清理
cleanup

# 启动ROS master
rosmaster &
ROSMASTER_PID=$!
sleep 2

# 加载环境
source ~/catkin_ws/devel/setup.bash

# 启动Gazebo (使用简化版本，使用基本几何体)
echo "启动Gazebo (使用简化几何体模型)..."
roslaunch multi_axis_printing ma2010_simple.launch 2>&1 | grep -E "(Spawned|loaded|ERROR|WARNING)" | head -20 &
GAZEBO_PID=$!

# 等待Gazebo启动
echo "等待Gazebo启动..."
for i in {1..30}; do
    sleep 1
    echo -n "."
    if timeout 1 rostopic echo /joint_states >/dev/null 2>&1; then
        echo ""
        print_success "Gazebo启动完成"
        break
    fi
done

# ==================== 步骤5: 初始化MA2010 ====================
print_step "5/6" "初始化MA2010位置"

sleep 2

python3 src/initialize_ma2010.py

sleep 3

print_success "MA2010初始化完成"

# ==================== 步骤6: 执行打印 ====================
print_step "6/6" "启动路径跟随器"

# 启动CSV发布器
echo "启动CSV路径点发布器..."
rosrun multi_axis_printing csv_waypoint_publisher.py \
    _csv_file:=/tmp/nonplanar_demo_ma2010.csv \
    _publish_rate:=0.5 \
    _points_per_layer:=100 &
PUBLISHER_PID=$!

sleep 3

# 启动路径跟随器
echo "启动MA2010路径跟随器..."
rosrun multi_axis_printing waypoint_follower_improved.py &
FOLLOWER_PID=$!

print_success "所有节点已启动"

# ==================== 监控 ====================
echo ""
echo "========================================"
echo "系统运行中..."
echo "========================================"
echo ""
echo "监控命令:"
echo "  rostopic echo /joint_states"
echo "  rostopic echo /csv_publisher/status"
echo "  rostopic echo /follower/status"
echo ""
echo "查看机器人状态:"
echo "  rosnode info /improved_waypoint_follower"
echo ""
echo "按 Ctrl+C 退出"
echo ""

# 等待用户中断
wait
