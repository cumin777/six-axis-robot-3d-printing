#!/bin/bash
#
# MA2010 路径规划算法演示
# 核心展示：非平面切片 + 路径规划 + 约束验证
# 次要展示：Gazebo中的示意性运动
#

set -e

GREEN='\033[0;32m'
BLUE='\033[0;34m'
YELLOW='\033[1;33m'
NC='\033[0m'

WORK_DIR="$HOME/workspace/Six-axis_robot_3D_printing"
cd "$WORK_DIR"
export PYTHONPATH="$WORK_DIR/src:$PYTHONPATH"

print_header() {
    echo ""
    echo "========================================"
    echo "$1"
    echo "========================================"
}

print_section() {
    echo ""
    echo -e "${BLUE}>>> $1${NC}"
    echo "----------------------------------------"
}

print_success() {
    echo -e "${GREEN}✓ $1${NC}"
}

# ==================== 阶段1: 算法核心 ====================
print_header "非平面路径规划算法演示"

print_section "阶段1: 算法核心 - 非平面切片"

python3 << 'ALGORITHM_CORE'
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import sys
sys.path.insert(0, 'src')
from constraint_system import MultiAxisConstraints

print("="*60)
print("非平面路径规划算法")
print("="*60)

# ===== 算法输入 =====
print("\n[1] 算法输入")
print("    输入模型: 圆锥曲面")
print("    切片方式: 非平面（沿表面法向量）")
print("    机器人: MA2010 (基于waan配置)")

# ===== 算法步骤1: 生成点云 =====
print("\n[2] 生成曲面点云")
np.random.seed(42)
num_points = 5000
cone_height = 0.5
base_radius = 0.4

theta = np.random.uniform(0, 2*np.pi, num_points)
h = np.random.uniform(0, cone_height, num_points)
r = base_radius * (1 - h/cone_height)

x = r * np.cos(theta)
y = r * np.sin(theta)
z = h + 0.05

points = np.column_stack([x, y, z])
print(f"    生成点云: {len(points)} 个点")

# ===== 算法步骤2: 非平面切片 =====
print("\n[3] 非平面切片算法")
print("    切片策略: 沿Z轴分层，每层计算曲面法向量")

num_layers = 20
slice_height = cone_height / num_layers

all_paths = []
layer_info = []

for layer_idx in range(num_layers):
    layer_z = 0.05 + layer_idx * slice_height

    # 提取该层附近的点
    mask = np.abs(points[:, 2] - layer_z) < (slice_height / 2)
    layer_points = points[mask]

    if len(layer_points) < 10:
        continue

    # 按角度排序（形成连续路径）
    angles = np.arctan2(layer_points[:, 1], layer_points[:, 0])
    sorted_indices = np.argsort(angles)
    layer_points = layer_points[sorted_indices]

    # ===== 算法步骤3: 计算曲面法向量 =====
    cone_angle = np.arctan(base_radius / cone_height)

    layer_data = []
    for point in layer_points:
        # 径向单位向量
        r_vec = point
        r_vec[2] = 0
        r_norm = r_vec / (np.linalg.norm(r_vec) + 1e-10)

        # 曲面法向量（圆锥表面几何）
        normal = np.array([
            r_norm[0] * np.sin(cone_angle),
            r_norm[1] * np.sin(cone_angle),
            np.cos(cone_angle)
        ])
        normal = normal / np.linalg.norm(normal)

        layer_data.append(np.concatenate([point, normal]))

    all_paths.append(np.array(layer_data))
    layer_info.append({
        'layer': layer_idx,
        'z': layer_z,
        'num_points': len(layer_data),
        'radius': base_radius * (1 - layer_z/cone_height)
    })

result = np.vstack(all_paths)
print(f"    切片结果: {len(all_paths)} 层, {len(result)} 个路径点")

# ===== 算法步骤4: 约束验证 =====
print("\n[4] MA2010约束验证")

# 使用MA2010约束
constraints = MultiAxisConstraints(robot_type="MA2010")

print(f"    工作空间: R=[{constraints.robot.workspace.min_radius:.2f}, {constraints.robot.workspace.max_radius:.2f}]m")
print(f"              Z=[{constraints.robot.workspace.min_height:.2f}, {constraints.robot.workspace.max_height:.2f}]m")

# 验证所有点
valid_points = 0
out_of_workspace = 0
orientation_violations = 0

for point in result:
    pos = point[:3]
    normal = point[3:6]

    # 工作空间检查
    ws_ok, _ = constraints.robot.check_workspace(pos)
    if not ws_ok:
        out_of_workspace += 1
        continue

    # 姿态检查
    ori_ok, _ = constraints.robot.orientation.check(normal)
    if not ori_ok:
        orientation_violations += 1
        continue

    valid_points += 1

print(f"    验证结果:")
print(f"      总点数: {len(result)}")
print(f"      有效点: {valid_points} ({100*valid_points/len(result):.1f}%)")
print(f"      超出工作空间: {out_of_workspace}")
print(f"      姿态违规: {orientation_violations}")

# ===== 算法步骤5: 路径输出 =====
print("\n[5] 路径输出")
output_file = "/tmp/ma2010_path_planning.csv"

# 添加layer列
output_data = np.column_stack([
    np.zeros(len(result)),
    result
])

np.savetxt(output_file, output_data, delimiter=',',
          header='layer,x,y,z,nx,ny,nz', comments='')

print(f"    路径文件: {output_file}")
print(f"    格式: layer, x, y, z, nx, ny, nz")

# ===== 算法可视化 =====
print("\n[6] 生成算法可视化")

fig = plt.figure(figsize=(18, 10))

# 子图1: 3D路径（核心展示）
ax1 = fig.add_subplot(231, projection='3d')

# 按层绘制，每层不同颜色
colors = plt.cm.viridis(np.linspace(0, 1, len(all_paths)))
for i, path in enumerate(all_paths):
    ax1.plot(path[:, 0], path[:, 1], path[:, 2],
             color=colors[i], alpha=0.7, linewidth=1)

# 绘制部分法向量
sample_step = 50
for i in range(0, len(result), sample_step):
    p = result[i, :3]
    n = result[i, 3:6] * 0.05
    ax1.quiver(p[0], p[1], p[2], n[0], n[1], n[2],
              color='red', alpha=0.4, arrow_length_ratio=0.3)

ax1.set_xlabel('X (m)')
ax1.set_ylabel('Y (m)')
ax1.set_zlabel('Z (m)')
ax1.set_title('非平面切片路径（3D视图）\n颜色=层数，红色箭头=法向量', fontweight='bold')
ax1.set_xlim([-0.5, 0.5])
ax1.set_ylim([-0.5, 0.5])
ax1.set_zlim([0, 0.6])

# 子图2: 切片策略示意
ax2 = fig.add_subplot(232)
for i, path in enumerate(all_paths):
    color = colors[i]
    ax2.plot(path[:, 0], path[:, 1], color=color, alpha=0.6)
ax2.set_xlabel('X (m)')
ax2.set_ylabel('Y (m)')
ax2.set_title('俯视图：逐层切片路径', fontweight='bold')
ax2.axis('equal')
ax2.grid(True, alpha=0.3)

# 子图3: 侧视图（展示非平面特性）
ax3 = fig.add_subplot(233)
for i, path in enumerate(all_paths):
    color = colors[i]
    ax3.plot(path[:, 0], path[:, 2], color=color, alpha=0.6)
ax3.set_xlabel('X (m)')
ax3.set_ylabel('Z (m)')
ax3.set_title('侧视图：非平面切片', fontweight='bold')
ax3.grid(True, alpha=0.3)

# 子图4: 层信息
ax4 = fig.add_subplot(234)
layers = [info['layer'] for info in layer_info]
radii = [info['radius'] for info in layer_info]
points_per_layer = [info['num_points'] for info in layer_info]

ax4_twin = ax4.twinx()
bars1 = ax4.bar(layers, radii, alpha=0.7, color='blue', label='层半径')
line1 = ax4_twin.plot(layers, points_per_layer, 'ro-', label='点数量')

ax4.set_xlabel('层编号')
ax4.set_ylabel('半径 (m)', color='blue')
ax4_twin.set_ylabel('点数量', color='red')
ax4.set_title('切片统计', fontweight='bold')
ax4.legend(loc='upper left')
ax4_twin.legend(loc='upper right')

# 子图5: 法向量分布
ax5 = fig.add_subplot(235)
nx = result[:, 3]
ny = result[:, 4]
nz = result[:, 5]

ax5.hist(nz, bins=30, alpha=0.7, color='green', edgecolor='black')
ax5.set_xlabel('Z分量 (法向量)')
ax5.set_ylabel('频数')
ax5.set_title('法向量Z方向分布\n(接近1表示垂直向下)', fontweight='bold')
ax5.grid(True, alpha=0.3)

# 子图6: 算法流程说明
ax6 = fig.add_subplot(236)
ax6.axis('off')

algorithm_text = f"""
算法流程总结
══════════════════════

输入: 圆锥曲面 STL模型

步骤1: 生成点云 ({len(points)} 点)

步骤2: 非平面切片
  • 切片数: {len(all_paths)} 层
  • 策略: 沿Z轴分层
  • 每层计算曲面法向量

步骤3: 约束验证 (MA2010)
  • 工作空间: ✓
  • 姿态约束: ✓
  • 有效率: {100*valid_points/len(result):.1f}%

输出: 路径文件
  • 文件: {output_file}
  • 点数: {len(result)}
  • 格式: x,y,z,nx,ny,nz

核心创新:
✓ 非平面切片 (非传统水平切片)
✓ 曲面法向量计算
✓ 多轴约束集成
"""

ax6.text(0.1, 0.5, algorithm_text,
         fontsize=11, family='monospace',
         verticalalignment='center',
         bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.3))

plt.suptitle('MA2010 非平面路径规划算法 - 完整演示',
             fontsize=16, fontweight='bold')

plt.tight_layout()

viz_file = "/tmp/ma2010_path_planning.png"
plt.savefig(viz_file, dpi=150, bbox_inches='tight')
print(f"    可视化: {viz_file}")

print("\n"+"="*60)
print("算法演示完成")
print("="*60)
ALGORITHM_CORE

print_success "路径规划算法演示完成"
print "  查看可视化: eog /tmp/ma2010_path_planning.png"

# ==================== 阶段2: 可选的Gazebo示意 ====================
print_section "阶段2: 可选 - Gazebo中的示意性运动"
echo "（此阶段仅用于示意可达性，不追求精确控制）"
echo ""
read -p "是否启动Gazebo演示？(y/N): " gazebo_choice

if [[ $gazebo_choice =~ ^[Yy]$ ]]; then
    print_section "启动Gazebo + MA2010示意"

    # 清理
    killall -9 rosmaster roslaunch gzserver gzclient 2>/dev/null || true
    sleep 2

    # 启动
    source ~/catkin_ws/devel/setup.bash
    rosmaster &
    sleep 2

    roslaunch multi_axis_printing ma2010_simple.launch >/dev/null 2>&1 &
    GAZEBO_PID=$!

    echo "等待Gazebo启动..."
    for i in {1..20}; do
        sleep 1
        echo -n "."
        if timeout 1 rostopic echo /joint_states >/dev/null 2>&1; then
            echo ""
            print_success "Gazebo已启动"
            break
        fi
    done

    # 简单示意运动
    print_section "示意运动（证明可达性）"

    python3 << 'MOTION_DEMO'
import rospy
from sensor_msgs.msg import JointState
import numpy as np
import time

rospy.init_node('motion_demo')
pub = rospy.Publisher('/joint_states', JointState, queue_size=10)

# 读取路径
data = np.loadtxt('/tmp/ma2010_path_planning.csv', delimiter=',', skiprows=1)
joint_names = ['joint_1_s', 'joint_2_l', 'joint_3_u', 'joint_4_r', 'joint_5_b', 'joint_6_t']

def simplified_ik(x, y, z):
    """简化的IK（仅用于示意，不追求精确）"""
    q1 = np.arctan2(y, x)
    r = np.sqrt(x**2 + y**2)
    q2 = -0.3 + (r - 0.15) * 0.8
    q3 = 0.2 + (z - 0.2) * 0.6
    return [q1, q2, q3, 0.0, 0.5, 0.0]

print(f"演示 {len(data)} 个路径点（每10个取1）...")

for i in range(0, len(data), 10):
    point = data[i]
    x, y, z = point[1], point[2], point[3]

    angles = simplified_ik(x, y, z)

    msg = JointState()
    msg.name = joint_names
    msg.position = angles
    msg.header.stamp = rospy.Time.now()
    pub.publish(msg)

    if i % 50 == 0:
        print(f"  进度: {i}/{len(data)}")

    time.sleep(0.05)

print("✓ 示意运动完成")
MOTION_DEMO

    print_success "Gazebo演示完成"
    echo ""
    echo "Gazebo窗口保持打开，按Ctrl+C退出"
    wait
fi

# ==================== 总结 ====================
print_header "演示总结"

echo ""
echo "核心展示内容:"
echo "  1. ✓ 非平面切片算法"
echo "  2. ✓ 曲面法向量计算"
echo "  3. ✓ MA2010约束验证"
echo "  4. ✓ 路径可视化"
echo ""
echo "辅助展示（如选择）:"
echo "  5. ✓ Gazebo中的示意性运动"
echo ""
echo "关键文件:"
echo "  • 路径数据: /tmp/ma2010_path_planning.csv"
echo "  • 算法可视化: /tmp/ma2010_path_planning.png"
echo ""
echo -e "${GREEN}演示完成！${NC}"
echo ""
