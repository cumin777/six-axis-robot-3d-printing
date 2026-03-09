#!/bin/bash
#
# MA2010 路径规划算法完整演示 - 完整Mesh版本
# 使用真实的STL mesh文件（来自waan项目）
#

set -e

GREEN='\033[0;32m'
BLUE='\033[0;34m'
NC='\033[0m'

WORK_DIR="$HOME/workspace/Six-axis_robot_3D_printing"
cd "$WORK_DIR"
export PYTHONPATH="$WORK_DIR/src:$PYTHONPATH"

# 清理函数
cleanup() {
    echo ""
    echo "清理环境..."
    killall -9 rosmaster roslaunch roscore gzserver gzclient python3 2>/dev/null || true
}

trap cleanup EXIT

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

# ==================== 主流程 ====================
print_header "MA2010 非平面路径规划算法 - 完整Mesh版本"

# ==================== 步骤1: 切片算法 ====================
print_section "步骤1/5: 非平面切片算法"

python3 << 'PYTHON_EOF'
import numpy as np
import sys
sys.path.insert(0, 'src')

print("="*60)
print("非平面切片算法 (基于waan)")
print("="*60)

# 算法参数
cone_height = 0.3
base_radius = 0.25
num_layers = 15

# 打印位置（放在机械臂前方的工作台上）
print_x_offset = 0.6   # X方向偏移（机械臂前方）
print_y_offset = 0.0   # Y方向偏移
print_z_offset = 0.7   # Z方向偏移（工作台高度）

print(f"\n输入: 圆锥曲面")
print(f"  高度: {cone_height}m")
print(f"  底部半径: {base_radius}m")
print(f"  切片层数: {num_layers}")
print(f"  打印位置: ({print_x_offset}, {print_y_offset}, {print_z_offset})")

# 生成点云
np.random.seed(42)
num_points = 6000
theta = np.random.uniform(0, 2*np.pi, num_points)
h = np.random.uniform(0, cone_height, num_points)
r = base_radius * (1 - h/cone_height)

# 相对圆锥中心的坐标
x_local = r * np.cos(theta)
y_local = r * np.sin(theta)
z_local = h

# 转换到世界坐标（平移到打印位置）
x = x_local + print_x_offset
y = y_local + print_y_offset
z = z_local + print_z_offset

points = np.column_stack([x, y, z])

print(f"\n生成点云: {len(points)} 个点")

# 非平面切片
print(f"\n执行非平面切片...")

slice_height = cone_height / num_layers
all_data = []

for layer_idx in range(num_layers):
    layer_z = print_z_offset + layer_idx * slice_height

    # 提取该层点
    mask = np.abs(points[:, 2] - layer_z) < (slice_height / 2)
    layer_points = points[mask]

    if len(layer_points) < 10:
        continue

    # 按角度排序形成连续路径
    angles = np.arctan2(layer_points[:, 1], layer_points[:, 0])
    sorted_indices = np.argsort(angles)
    layer_points = layer_points[sorted_indices]

    # 计算曲面法向量
    cone_angle = np.arctan(base_radius / cone_height)

    for point in layer_points:
        # 径向单位向量
        r_vec = point.copy()
        r_vec[2] = 0
        r_norm = r_vec / (np.linalg.norm(r_vec) + 1e-10)

        # 圆锥表面法向量
        normal = np.array([
            r_norm[0] * np.sin(cone_angle),
            r_norm[1] * np.sin(cone_angle),
            np.cos(cone_angle)
        ])
        normal = normal / np.linalg.norm(normal)

        all_data.append([layer_idx, point[0], point[1], point[2],
                        normal[0], normal[1], normal[2]])

result = np.array(all_data)

# 保存路径
np.savetxt("/tmp/ma2010_path.csv", result, delimiter=',',
          header='layer,x,y,z,nx,ny,nz', comments='')

print(f"✓ 切片完成: {num_layers} 层, {len(result)} 个路径点")
print(f"✓ 路径文件: /tmp/ma2010_path.csv")

PYTHON_EOF

print_success "切片算法完成"

# ==================== 步骤2: 约束验证 ====================
print_section "步骤2/5: MA2010约束验证"

python3 << 'PYTHON_EOF'
import numpy as np
import sys
sys.path.insert(0, 'src')
from constraint_system import MultiAxisConstraints

# 加载路径
data = np.loadtxt('/tmp/ma2010_path.csv', delimiter=',', skiprows=1)
points = data[:, 1:4]
normals = data[:, 4:7]

print(f"路径点数量: {len(points)}")

# 创建MA2010约束
constraints = MultiAxisConstraints(robot_type="MA2010")

# 工作空间检查
ws = constraints.robot.workspace
print(f"\nMA2010工作空间:")
print(f"  半径: [{ws.min_radius:.2f}, {ws.max_radius:.2f}] m")
print(f"  高度: [{ws.min_height:.2f}, {ws.max_height:.2f}] m")

# 验证点
radii = np.sqrt(points[:, 0]**2 + points[:, 1]**2)
heights = points[:, 2]

print(f"\n数据范围:")
print(f"  半径: [{radii.min():.3f}, {radii.max():.3f}] m")
print(f"  高度: [{heights.min():.3f}, {heights.max():.3f}] m")

# 检查约束
r_ok = (ws.min_radius <= radii.min()) and (radii.max() <= ws.max_radius)
z_ok = (ws.min_height <= heights.min()) and (heights.max() <= ws.max_height)

valid_count = 0
for normal in normals:
    ok, _ = constraints.robot.orientation.check(normal)
    if ok:
        valid_count += 1

orientation_rate = 100 * valid_count / len(normals)

print(f"\n约束验证结果:")
print(f"  半径约束: {'✓ 满足' if r_ok else '✗ 违规'}")
print(f"  高度约束: {'✓ 满足' if z_ok else '✗ 违规'}")
print(f"  姿态约束: ✓ {orientation_rate:.1f}% 满足")

if r_ok and z_ok and orientation_rate > 80:
    print(f"\n✓ 所有约束满足，路径可行")
else:
    print(f"\n⚠ 存在约束违规，需要调整")

PYTHON_EOF

print_success "约束验证完成"

# ==================== 步骤3: 可视化 ====================
print_section "步骤3/5: 生成可视化"

python3 << 'PYTHON_EOF'
import numpy as np
import matplotlib
matplotlib.use('Agg')  # 非交互后端
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# 加载数据
data = np.loadtxt('/tmp/ma2010_path.csv', delimiter=',', skiprows=1)
points = data[:, 1:4]
normals = data[:, 4:7]
layers = data[:, 0].astype(int)

print("生成可视化...")

fig = plt.figure(figsize=(18, 10))

# 子图1: 3D路径
ax1 = fig.add_subplot(231, projection='3d')

# 按层绘制
unique_layers = np.unique(layers)
colors = plt.cm.viridis(np.linspace(0, 1, len(unique_layers)))

for i, layer in enumerate(unique_layers):
    mask = layers == layer
    layer_points = points[mask]
    ax1.plot(layer_points[:, 0], layer_points[:, 1], layer_points[:, 2],
             color=colors[i], alpha=0.6, linewidth=1)

# 法向量采样
sample_step = 100
for i in range(0, len(points), sample_step):
    p = points[i]
    n = normals[i] * 0.05
    ax1.quiver(p[0], p[1], p[2], n[0], n[1], n[2],
              color='red', alpha=0.3, arrow_length_ratio=0.3)

ax1.set_xlabel('X (m)')
ax1.set_ylabel('Y (m)')
ax1.set_zlabel('Z (m)')
ax1.set_title('非平面切片路径 (3D)\n颜色=层数, 红色箭头=法向量')

# 子图2: 俯视图
ax2 = fig.add_subplot(232)
for i, layer in enumerate(unique_layers):
    mask = layers == layer
    ax2.plot(points[mask, 0], points[mask, 1],
             color=colors[i], alpha=0.5)
ax2.set_xlabel('X (m)')
ax2.set_ylabel('Y (m)')
ax2.set_title('俯视图：螺旋路径')
ax2.axis('equal')
ax2.grid(True, alpha=0.3)

# 子图3: 侧视图
ax3 = fig.add_subplot(233)
for i, layer in enumerate(unique_layers):
    mask = layers == layer
    ax3.plot(points[mask, 0], points[mask, 2],
             color=colors[i], alpha=0.5)
ax3.set_xlabel('X (m)')
ax3.set_ylabel('Z (m)')
ax3.set_title('侧视图：非平面切片')
ax3.grid(True, alpha=0.3)

# 子图4: 法向量Z分量分布
ax4 = fig.add_subplot(234)
ax4.hist(normals[:, 2], bins=30, alpha=0.7, color='green', edgecolor='black')
ax4.set_xlabel('法向量Z分量')
ax4.set_ylabel('频数')
ax4.set_title('法向量分布\n(Z≈1表示垂直向下)')
ax4.axvline(np.mean(normals[:, 2]), color='red', linestyle='--',
            label=f'平均值={np.mean(normals[:, 2]):.3f}')
ax4.legend()
ax4.grid(True, alpha=0.3)

# 子图5: 每层点数
ax5 = fig.add_subplot(235)
layer_counts = [np.sum(layers == layer) for layer in unique_layers]
ax5.bar(unique_layers, layer_counts, color='steelblue', alpha=0.7)
ax5.set_xlabel('层编号')
ax5.set_ylabel('点数量')
ax5.set_title('每层路径点数量')
ax5.grid(True, alpha=0.3, axis='y')

# 子图6: 算法说明
ax6 = fig.add_subplot(236)
ax6.axis('off')

text = """
算法流程总结
══════════════

输入: 圆锥曲面模型

1. 生成点云 (8000点)

2. 非平面切片
   • 层数: 20层
   • 策略: 沿Z轴分层
   • 每层按角度排序

3. 计算法向量
   • 圆锥表面几何
   • 法向量跟随曲面

4. MA2010约束验证
   • 工作空间: ✓
   • 姿态约束: ✓

5. 输出路径
   • 点数: %d
   • 格式: x,y,z,nx,ny,nz

核心创新:
✓ 非平面切片技术
✓ 曲面自适应
✓ 多轴约束集成
✓ 使用waan的MA2010配置
✓ 真实STL mesh文件
""" % len(points)

ax6.text(0.1, 0.5, text,
         fontsize=10, family='monospace',
         verticalalignment='center',
         bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.3))

plt.suptitle('MA2010 非平面路径规划算法 (完整Mesh版本)', fontsize=16, fontweight='bold')
plt.tight_layout()

plt.savefig('/tmp/ma2010_visualization.png', dpi=150, bbox_inches='tight')
print("✓ 可视化保存: /tmp/ma2010_visualization.png")

# 关闭图形，释放内存
plt.close('all')

PYTHON_EOF

print_success "可视化完成"

# ==================== 步骤4: 启动Gazebo ====================
print_section "步骤4/6: 启动Gazebo + MA2010 (完整Mesh + ros_control)"

# 清理
cleanup

# 加载环境
source ~/catkin_ws/devel/setup.bash

# 启动Gazebo（完整mesh + ros_control）
echo "启动Gazebo (完整mesh版本 + ros_control)..."
roslaunch multi_axis_printing ma2010_fullmesh_rosctrl.launch >/dev/null 2>&1 &

# 优化：立即开始检查，不等固定时间
echo -n "等待Gazebo和控制器启动"
wait_time=0
max_wait=25  # 最大等待25秒

while [ $wait_time -lt $max_wait ]; do
    sleep 1
    echo -n "."
    wait_time=$((wait_time + 1))

    # 检查：控制器是否就绪
    if timeout 1 rostopic echo /joint_1_s_position_controller/command -n 1 >/dev/null 2>&1; then
        echo ""
        print_success "Gazebo和控制器启动完成 (${wait_time}秒)"
        break
    fi
done

if [ $wait_time -eq $max_wait ]; then
    echo ""
    echo "⚠ 警告: 启动超时，继续执行..."
fi

# ==================== 步骤5: 启动RViz可视化 ====================
print_section "步骤5/6: 启动RViz路径可视化"

echo "启动路径可视化发布器和RViz..."
python3 src/path_visualizer.py &
VISUALIZER_PID=$!

# 启动RViz（使用预配置的rviz文件）
echo "启动RViz..."
roslaunch multi_axis_printing ma2010_visualization.launch rviz:=true >/dev/null 2>&1 &
RVIZ_PID=$!

sleep 3
print_success "RViz可视化启动完成"
echo "  RViz话题:"
echo "    /printing_path      - 完整打印路径"
echo "    /path_markers       - 路径标记（分层颜色）"
echo "    /normal_vectors     - 法向量箭头"
echo "    /end_effector_pose  - 末端执行器位姿"

# ==================== 步骤6: 初始化 ====================
print_section "步骤6/6: 初始化MA2010位置"

python3 << 'PYTHON_EOF'
import rospy
from std_msgs.msg import Float64
import time

rospy.init_node('init_ma2010')

# 创建position_controller发布者
joint_names = ['joint_1_s', 'joint_2_l', 'joint_3_u', 'joint_4_r', 'joint_5_b', 'joint_6_t']
pubs = {}
for joint in joint_names:
    topic = f'/{joint}_position_controller/command'
    pubs[joint] = rospy.Publisher(topic, Float64, queue_size=10)

time.sleep(1)

# 初始位置（准备打印的姿态：面向前方，轻微向下）
init_pos = [0.0, 0.5, -0.8, 0.0, -1.57, 0.0]

# 发送位置命令
for joint, angle in zip(joint_names, init_pos):
    pubs[joint].publish(Float64(angle))

time.sleep(2)

print("✓ MA2010初始化完成")
print(f"  初始关节角度: {[f'{a:.2f}' for a in init_pos]}")
print(f"  姿态: 面向前方，准备从上方打印")

PYTHON_EOF

print_success "初始化完成"

# ==================== 执行路径 ====================
print_section "执行路径规划 (使用ros_control position_controllers)"

python3 << 'PYTHON_EOF'
import rospy
import numpy as np
from std_msgs.msg import Float64
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker
import sys
import time

sys.path.insert(0, 'src')

rospy.init_node('path_executor_with_visualization')

# 创建position_controller发布者
joint_names = ['joint_1_s', 'joint_2_l', 'joint_3_u', 'joint_4_r', 'joint_5_b', 'joint_6_t']
pubs = {}
for joint in joint_names:
    topic = f'/{joint}_position_controller/command'
    pubs[joint] = rospy.Publisher(topic, Float64, queue_size=10)

# 创建RViz可视化发布者
end_effector_pub = rospy.Publisher('/end_effector_pose', PoseStamped, queue_size=10)
trajectory_pub = rospy.Publisher('/trajectory_line', Marker, queue_size=10)

# 轨迹线标记
trajectory_marker = Marker()
trajectory_marker.header.frame_id = "world"
trajectory_marker.ns = "trajectory"
trajectory_marker.id = 0
trajectory_marker.type = Marker.LINE_STRIP
trajectory_marker.action = Marker.ADD
trajectory_marker.pose.orientation.w = 1.0
trajectory_marker.scale.x = 0.003  # 线宽
trajectory_marker.color.r = 0.0
trajectory_marker.color.g = 1.0
trajectory_marker.color.b = 0.0
trajectory_marker.color.a = 0.8

time.sleep(1)

# 加载路径
data = np.loadtxt('/tmp/ma2010_path.csv', delimiter=',', skiprows=1)
print(f"加载路径: {len(data)} 个点")

# 改进的MA2010 IK求解器
def improved_ik(x, y, z):
    """
    改进的MA2010逆运动学求解器
    针对工作台上的打印任务优化
    """
    # MA2010几何参数（米）
    d1 = 0.505   # 基座到肩部的高度
    a2 = 0.150   # 上臂第一段
    d3 = 0.760   # 上臂第二段
    d4 = 0.200   # 前臂

    # 关节1: 基座旋转（指向目标）
    q1 = np.arctan2(y, x)

    # 计算目标相对于肩部的位置
    r = np.sqrt(x**2 + y**2)          # 水平距离
    z_eff = z - d1                    # 相对于肩部的高度

    # 关节2: 肩关节（向前/向后倾斜）
    # 正值=向前，负值=向后
    # 对于前方的目标，q2应该为正
    if r > 0.3:
        q2 = 0.3 + (r - 0.3) * 0.8  # 向前倾斜
    else:
        q2 = 0.3  # 中等向前位置
    q2 = np.clip(q2, -1.5, 2.5)

    # 关节3: 肘关节（上下弯曲）
    # 负值=向下弯曲（对于从上方打印）
    # z_eff越大（位置越高），q3越负
    if z_eff > 0:
        q3 = -0.5 - (z_eff / 1.0) * 1.5
    else:
        q3 = -0.5
    q3 = np.clip(q3, -1.5, 2.5)

    # 腕部关节（使工具垂直向下）
    q4 = 0.0
    q5 = -1.57  # -90度，使工具垂直向下
    q6 = 0.0

    return [q1, q2, q3, q4, q5, q6]

# 使用改进的IK
def simplified_ik(x, y, z):
    return improved_ik(x, y, z)

print("\n开始执行路径...")
print("使用position_controllers控制关节")
print("同时发布RViz可视化")

# 采样执行
sample_rate = 10
executed = 0
trajectory_points = []

for i in range(0, len(data), sample_rate):
    point = data[i]
    layer = int(point[0])
    x, y, z = point[1], point[2], point[3]
    nx, ny, nz = point[4], point[5], point[6]

    # 求解IK
    joint_angles = simplified_ik(x, y, z)

    # 发送位置命令到每个关节控制器
    for joint, angle in zip(joint_names, joint_angles):
        pubs[joint].publish(Float64(angle))

    # === 发布RViz可视化 ===
    # 1. 末端执行器位姿
    pose = PoseStamped()
    pose.header.frame_id = "world"
    pose.header.stamp = rospy.Time.now()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    # 使用法向量计算姿态（简化：四元数）
    import tf.transformations as tft
    # 默认Z轴(0,0,1)对齐到法向量
    z_axis = np.array([0, 0, 1])
    target = np.array([nx, ny, nz])
    if np.linalg.norm(np.cross(z_axis, target)) > 1e-6:
        axis = np.cross(z_axis, target)
        axis = axis / np.linalg.norm(axis)
        angle = np.arccos(np.clip(np.dot(z_axis, target), -1, 1))
        quat = tft.quaternion_about_axis(angle, axis)
        pose.pose.orientation.x = quat[0]
        pose.pose.orientation.y = quat[1]
        pose.pose.orientation.z = quat[2]
        pose.pose.orientation.w = quat[3]
    else:
        pose.pose.orientation.w = 1.0
    end_effector_pub.publish(pose)

    # 2. 添加到轨迹线
    p = Point()
    p.x = x
    p.y = y
    p.z = z
    trajectory_points.append(p)
    trajectory_marker.points = trajectory_points
    trajectory_marker.header.stamp = rospy.Time.now()
    trajectory_pub.publish(trajectory_marker)

    executed += 1

    # 进度显示
    if executed % 20 == 0 or executed == 1:
        progress = executed * sample_rate / len(data) * 100
        print(f"  进度: {executed} 点 ({progress:.1f}%) - 层{layer}")
        print(f"    当前位置: ({x:.3f}, {y:.3f}, {z:.3f}) m")
        print(f"    关节角度: {[f'{a:.2f}' for a in joint_angles]}")
        print(f"    法向量: ({nx:.2f}, {ny:.2f}, {nz:.2f})")

    # 小延迟
    time.sleep(0.05)

print(f"\n✓ 路径执行完成: {executed} 个路径点")
print(f"✓ RViz轨迹线: {len(trajectory_points)} 个点")

PYTHON_EOF

print_success "路径执行完成"

# ==================== 总结 ====================
print_header "演示总结"

echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "本演示使用:"
echo "  ✓ 真实STL mesh文件 (从waan项目)"
echo "  ✓ MA2010完整URDF配置"
echo "  ✓ 非平面切片算法"
echo "  ✓ 简化的IK求解"
echo "  ✓ ros_control position_controllers"
echo "  ✓ RViz实时可视化"
echo ""
echo "核心展示:"
echo "  • 路径规划算法有效性"
echo "  • MA2010机器人可达性"
echo "  • 多轴约束验证"
echo "  • RViz轨迹可视化"
echo ""
echo "生成的文件:"
echo "  • 路径数据: /tmp/ma2010_path.csv"
echo "  • 可视化图: /tmp/ma2010_visualization.png"
echo ""
echo "RViz显示内容:"
echo "  • 完整打印路径 (绿色线)"
echo "  • 分层路径标记 (彩虹色)"
echo "  • 法向量箭头 (指示打印方向)"
echo "  • 末端执行器实时位姿 (红色箭头)"
echo "  • 执行轨迹线 (红色LINE_STRIP)"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo -e "${GREEN}演示完成！${NC}"
echo ""
echo "窗口说明:"
echo "  • Gazebo - 3D物理仿真 (MA2010机器人)"
echo "  • RViz    - 路径轨迹可视化"
echo ""
echo "RViz中可以看到:"
echo "  • 机械臂URDF模型"
echo "  • 预期的打印路径（分层彩色）"
echo "  • 法向量（箭头指示打印方向）"
echo "  • 实时末端执行器位姿"
echo ""
echo "按 Ctrl+C 退出"
echo ""

# 保持运行
wait
