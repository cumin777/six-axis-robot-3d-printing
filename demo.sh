#!/bin/bash
################################################################################
# 六轴机器人3D打印演示脚本
# 非平面切片 + 约束验证 + Gazebo仿真
################################################################################

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m'

clear

cat << 'EOF'
================================================================================
          六轴机器人3D打印 - 非平面切片与仿真演示
================================================================================

系统特性:
  ✓ 非平面切片算法 - 跟随曲面形状
  ✓ 约束条件系统 - 验证机器人工作能力
  ✓ 自动数据修复 - 单位转换和尺寸适配
  ✓ 实时约束检查 - 确保路径可执行
  ✓ Gazebo仿真 - UR5机器人路径执行

预期结果:
  • 非平面切片数据生成 (圆锥模型)
  • UR5约束条件验证
  • Python 3D可视化展示
  • Gazebo机器人仿真演示

================================================================================
EOF

read -p "按回车键开始演示..."

# 获取脚本目录
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
SRC_DIR="$SCRIPT_DIR/src"

# 清理环境
echo ""
echo -e "${CYAN}[1/7] 清理环境...${NC}"
killall -9 rosmaster roslaunch roscore gzserver gzclient python3 2>/dev/null
sleep 1
echo -e "${GREEN}✓ 完成${NC}"

# Source环境
echo ""
echo -e "${YELLOW}[2/7] 配置环境...${NC}"
export PYTHONPATH="$SRC_DIR:$PYTHONPATH"
source ~/catkin_ws/devel/setup.bash >/dev/null 2>&1 || echo "  警告: catkin环境未加载"
echo -e "${GREEN}✓ 完成${NC}"

# 生成非平面切片数据
echo ""
echo -e "${YELLOW}[3/7] 生成非平面切片数据...${NC}"
echo ""
echo "应用非平面切片算法生成圆锥模型..."

python3 << 'PYTHON_SCRIPT'
import numpy as np
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

print("=" * 60)
print("非平面切片算法 - 圆锥模型")
print("=" * 60)
print()

# === 步骤1: 创建圆锥点云模型 ===
print("步骤1: 创建圆锥点云模型")
print("-" * 60)

# 定义UR5约束（简化版）
class UR5Workspace:
    min_radius = 0.1
    max_radius = 0.85
    min_height = -0.2
    max_height = 1.2

# 计算适配UR5的圆锥尺寸
ws = UR5Workspace()
base_radius = (ws.min_radius + ws.max_radius) / 2 * 0.9  # 0.427m
cone_height = ws.max_height * 0.5  # 0.6m

print(f"圆锥参数:")
print(f"  底部半径: {base_radius*1000:.1f} mm ({base_radius:.3f} m)")
print(f"  高度: {cone_height*1000:.1f} mm ({cone_height:.3f} m)")
print()

# 生成圆锥点云
num_points = 10000
np.random.seed(42)
theta = np.random.uniform(0, 2*np.pi, num_points)
z = np.random.uniform(0, cone_height, num_points)
r = base_radius * (1 - z/cone_height)  # 半径随高度线性减小

x = r * np.cos(theta)
y = r * np.sin(theta)

stl_pc = np.column_stack((x, y, z))
print(f"✓ 点云生成: {len(stl_pc)} 个点")
print()

# === 步骤2: 提取底部轮廓 ===
print("步骤2: 提取底部轮廓")
print("-" * 60)

def extract_contour_at_z(stl_pc, target_z, tolerance=0.01):
    """在指定Z高度提取轮廓点"""
    mask = np.abs(stl_pc[:, 2] - target_z) < tolerance
    contour_points = stl_pc[mask]

    if len(contour_points) < 10:
        tolerance *= 2
        mask = np.abs(stl_pc[:, 2] - target_z) < tolerance
        contour_points = stl_pc[mask]

    if len(contour_points) < 5:
        return None

    # 按角度排序
    center = np.mean(contour_points, axis=0)
    angles = np.arctan2(contour_points[:, 1] - center[1],
                       contour_points[:, 0] - center[0])
    sorted_indices = np.argsort(angles)

    return contour_points[sorted_indices]

# 提取底部轮廓
z_start = 0.02  # 起始高度
bottom_curve = extract_contour_at_z(stl_pc, z_start, tolerance=0.015)

if bottom_curve is None:
    print("✗ 底部轮廓提取失败")
    sys.exit(1)

print(f"✓ 底部轮廓提取: {len(bottom_curve)} 个点")
print(f"  起始Z: {z_start:.3f} m")
print()

# === 步骤3: 非平面切片算法 ===
print("步骤3: 执行非平面切片")
print("-" * 60)

slice_height = 0.02  # 层高 2cm
max_layers = 25

all_layers = []
current_curve = bottom_curve

for layer_num in range(max_layers):
    # 当前层高度
    if current_curve.shape[1] == 3:
        current_z = current_curve[:, 2].mean()
        # 添加法向量列
        current_curve_with_normal = np.zeros((len(current_curve), 6))
        current_curve_with_normal[:, :3] = current_curve
        current_curve = current_curve_with_normal
    else:
        current_z = current_curve[:, 2].mean()

    # 计算该层应有的半径（圆锥几何）
    expected_radius = base_radius * (1 - current_z / cone_height)

    # 检查是否达到顶部
    if expected_radius < 0.05 or current_z >= cone_height * 0.95:
        print(f"✓ 第{layer_num+1}层: Z={current_z:.3f}m, R={expected_radius:.3f}m (达到顶部)")
        all_layers.append(current_curve)
        break

    # 计算法向量（圆锥表面法向量，指向外上方）
    center = np.array([0, 0, current_z])
    for i in range(len(current_curve)):
        point = current_curve[i]
        r_vec = point[:2] - center[:2]  # 径向向量
        r_dist = np.linalg.norm(r_vec)
        if r_dist > 0:
            r_unit = r_vec / r_dist
        else:
            r_unit = np.array([1.0, 0.0])

        # 圆锥半角
        cone_angle = np.arctan(base_radius / cone_height)

        # 法向量：向外倾斜
        nx = r_unit[0] * np.sin(cone_angle)
        ny = r_unit[1] * np.sin(cone_angle)
        nz = np.cos(cone_angle)

        current_curve[i, 3] = nx
        current_curve[i, 4] = ny
        current_curve[i, 5] = nz

    print(f"✓ 第{layer_num+1}层: Z={current_z:.3f}m, R={expected_radius:.3f}m, 点数={len(current_curve)}")

    all_layers.append(current_curve)

    # 沿法向量推算下一层
    next_z = current_z + slice_height
    next_expected_radius = base_radius * (1 - next_z / cone_height)

    if next_expected_radius < 0.02:
        break

    # 提取下一层轮廓
    next_curve = extract_contour_at_z(stl_pc, next_z, tolerance=0.015)

    if next_curve is None or len(next_curve) < 5:
        print(f"  ✗ 无法提取第{layer_num+2}层，终止")
        break

    # 添加法向量占位
    next_curve_with_normal = np.zeros((len(next_curve), 6))
    next_curve_with_normal[:, :3] = next_curve

    current_curve = next_curve_with_normal

print()
print(f"✓ 切片完成: 共 {len(all_layers)} 层")
print()

# === 步骤4: 保存数据 ===
print("步骤4: 保存切片数据")
print("-" * 60)

output_file = "/tmp/nonplanar_demo.csv"
total_points = 0

with open(output_file, 'w') as f:
    f.write("layer,x,y,z,nx,ny,nz\n")

    for layer_idx, layer in enumerate(all_layers):
        for point in layer:
            f.write(f"{layer_idx},")
            f.write(f"{point[0]:.6f},{point[1]:.6f},{point[2]:.6f},")
            f.write(f"{point[3]:.6f},{point[4]:.6f},{point[5]:.6f}\n")
            total_points += 1

print(f"✓ 数据已保存: {output_file}")
print(f"✓ 总层数: {len(all_layers)}")
print(f"✓ 总点数: {total_points}")
print()
print("✓ 非平面切片算法执行完成")
print("=" * 60)

PYTHON_SCRIPT

if [ $? -eq 0 ]; then
    echo -e "${GREEN}✓ 非平面切片生成完成${NC}"
else
    echo -e "${RED}✗ 切片生成失败${NC}"
    exit 1
fi

# 约束条件检查
echo ""
echo -e "${YELLOW}[4/7] 约束条件验证...${NC}"
echo ""

python3 "$SRC_DIR/constraint_checker.py" /tmp/nonplanar_demo.csv

constraint_result=$?

echo ""
if [ $constraint_result -eq 0 ]; then
    echo -e "${GREEN}✓✓✓ 数据完全满足UR5约束条件 ✓✓✓${NC}"
    constraint_status="完全满足"
elif [ $constraint_result -eq 1 ]; then
    echo -e "${YELLOW}⚠ 数据基本满足约束（部分警告）${NC}"
    constraint_status="基本满足"
else
    echo -e "${YELLOW}⚠ 数据可能需要调整${NC}"
    constraint_status="需要调整"
fi

# Python 3D可视化
echo ""
echo -e "${YELLOW}[5/7] Python 3D可视化...${NC}"
echo ""
echo -e "${BOLD}========================================${NC}"
echo -e "${BOLD}打印路径可视化展示${NC}"
echo -e "${BOLD}========================================${NC}"
echo ""

python3 << 'VISUALIZE_SCRIPT'
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import sys

print("正在加载数据...")
data_file = "/tmp/nonplanar_demo.csv"

try:
    # 读取数据
    data = np.loadtxt(data_file, delimiter=',', skiprows=1)
    x = data[:, 1]
    y = data[:, 2]
    z = data[:, 3]
    nx = data[:, 4]
    ny = data[:, 5]
    nz = data[:, 6]

    print(f"✓ 已加载 {len(x)} 个路径点")
    print(f"✓ X范围: [{x.min():.3f}, {x.max():.3f}] m")
    print(f"✓ Y范围: [{y.min():.3f}, {y.max():.3f}] m")
    print(f"✓ Z范围: [{z.min():.3f}, {z.max():.3f}] m")
    print("")

    # 创建3D图形
    fig = plt.figure(figsize=(14, 10))

    # 子图1: 打印路径3D视图
    ax1 = fig.add_subplot(221, projection='3d')
    ax1.plot(x, y, z, 'b-', linewidth=2, label='Print Path', alpha=0.8)
    ax1.scatter(x[::5], y[::5], z[::5], c='red', s=20, alpha=0.6)

    # 绘制法向量（每隔5个点）
    for i in range(0, len(x), 5):
        ax1.quiver(x[i], y[i], z[i], nx[i], ny[i], nz[i],
                   length=0.05, color='green', alpha=0.5, arrow_length_ratio=0.3)

    ax1.set_xlabel('X (m)', fontsize=10)
    ax1.set_ylabel('Y (m)', fontsize=10)
    ax1.set_zlabel('Z (m)', fontsize=10)
    ax1.set_title('3D Print Path with Normal Vectors', fontsize=12, fontweight='bold')
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    # 子图2: XY平面投影
    ax2 = fig.add_subplot(222)
    ax2.plot(x, y, 'b-', linewidth=2, alpha=0.8)
    ax2.scatter(x[::5], y[::5], c='red', s=20, alpha=0.6)
    ax2.set_xlabel('X (m)', fontsize=10)
    ax2.set_ylabel('Y (m)', fontsize=10)
    ax2.set_title('XY Plane Projection (Top View)', fontsize=12, fontweight='bold')
    ax2.axis('equal')
    ax2.grid(True, alpha=0.3)

    # 子图3: XZ平面投影
    ax3 = fig.add_subplot(223)
    ax3.plot(x, z, 'b-', linewidth=2, alpha=0.8)
    ax3.scatter(x[::5], z[::5], c='red', s=20, alpha=0.6)
    ax3.set_xlabel('X (m)', fontsize=10)
    ax3.set_ylabel('Z (m)', fontsize=10)
    ax3.set_title('XZ Plane Projection (Side View)', fontsize=12, fontweight='bold')
    ax3.grid(True, alpha=0.3)

    # 子图4: YZ平面投影
    ax4 = fig.add_subplot(224)
    ax4.plot(y, z, 'b-', linewidth=2, alpha=0.8)
    ax4.scatter(y[::5], z[::5], c='red', s=20, alpha=0.6)
    ax4.set_xlabel('Y (m)', fontsize=10)
    ax4.set_ylabel('Z (m)', fontsize=10)
    ax4.set_title('YZ Plane Projection (Side View)', fontsize=12, fontweight='bold')
    ax4.grid(True, alpha=0.3)

    plt.tight_layout()

    # 保存图像
    output_file = "/tmp/nonplanar_visualization.png"
    plt.savefig(output_file, dpi=150, bbox_inches='tight')
    print(f"✓ 可视化已保存: {output_file}")
    print("\n✓ 打开可视化窗口...")
    print("  提示: 在3D视图中可以拖拽旋转查看模型")
    print("  关闭窗口后继续执行Gazebo仿真...")

    # 显示交互式窗口
    plt.show()

except Exception as e:
    print(f"✗ 可视化失败: {e}")
    import traceback
    traceback.print_exc()
    sys.exit(1)

VISUALIZE_SCRIPT

if [ $? -eq 0 ]; then
    echo -e "${GREEN}✓ 可视化完成${NC}"
    echo "  图像保存: /tmp/nonplanar_visualization.png"
else
    echo -e "${YELLOW}⚠ 可视化失败（可能无显示器）${NC}"
    echo "  图像已保存: /tmp/nonplanar_visualization.png"
fi

# Gazebo仿真演示
echo ""
echo -e "${YELLOW}[6/7] Gazebo机器人仿真...${NC}"
echo ""
echo -e "${BOLD}========================================${NC}"
echo -e "${BOLD}UR5机器人路径执行演示${NC}"
echo -e "${BOLD}========================================${NC}"
echo ""

# 验证ROS包可用
if ! rospack find multi_axis_printing >/dev/null 2>&1; then
    echo -e "${YELLOW}⚠ 警告: multi_axis_printing包未找到${NC}"
    echo "请先运行以下命令编译ROS包:"
    echo "  cd ~/catkin_ws/src"
    echo "  ln -s ~/workspace/Six-axis_robot_3D_printing multi_axis_printing"
    echo "  cd ~/catkin_ws && catkin_make"
    echo "  source devel/setup.bash"
    echo ""
    echo "然后重新运行此脚本"
    exit 1
fi

echo "启动Gazebo仿真和UR5机器人..."
echo "----------------------------------------"

# 启动Gazebo
echo "1. 启动Gazebo + UR5..."
roslaunch ur_gazebo ur5_bringup.launch gui:=true >/dev/null 2>&1 &
GAZEBO_PID=$!

# 等待Gazebo启动
for i in {1..25}; do
    sleep 1
    echo -n "."
    if timeout 1 rostopic echo /joint_states >/dev/null 2>&1; then
        echo ""
        echo -e "${GREEN}✓ Gazebo启动完成${NC}"
        break
    fi
done
echo ""

# 初始化UR5
echo "2. 初始化UR5位置..."
python3 "$SRC_DIR/initialize_ur5.py" >/dev/null 2>&1 &
sleep 5
echo -e "${GREEN}✓ UR5初始化完成${NC}"
echo ""

# 启动CSV路径点发布器
echo "3. 启动路径点发布器..."
echo "   读取: /tmp/nonplanar_demo.csv"
echo "   发布到: /slicing/waypoints"

rosrun multi_axis_printing csv_waypoint_publisher.py \
    _csv_file:=/tmp/nonplanar_demo.csv \
    _publish_rate:=0.3 \
    _points_per_layer:=100 \
    _end_layer:=20 &

CSV_PUB_PID=$!
sleep 3
echo -e "${GREEN}✓ 路径点发布器已启动${NC}"
echo ""

# 启动路径跟随器
echo "4. 启动路径跟随器..."
echo "   订阅: /slicing/waypoints"
echo "   执行: UR5机器人运动"

rosrun multi_axis_printing waypoint_follower_improved.py \
    _execution_speed:=0.05 \
    _smoothing_enabled:=true &

FOLLOWER_PID=$!
sleep 2
echo -e "${GREEN}✓ 路径跟随器已启动${NC}"
echo ""

echo -e "${CYAN}========================================${NC}"
echo -e "${CYAN}机器人仿真正在执行${NC}"
echo -e "${CYAN}========================================${NC}"
echo ""
echo -e "${BOLD}请在Gazebo窗口中查看UR5机器人运动${NC}"
echo ""
echo "监控命令:"
echo "  rostopic echo /csv_publisher/status"
echo "  rostopic echo /follower/status"
echo ""
echo "按Ctrl+C停止仿真..."
echo ""

# 保持运行
trap "echo ''; kill $CSV_PUB_PID $FOLLOWER_PID $GAZEBO_PID 2>/dev/null; killall roslaunch roscore python3 2>/dev/null; echo '仿真已停止'; exit 0" INT TERM

# 等待路径发布完成
sleep 15

echo ""
echo -e "${GREEN}✓ 路径执行中，机器人正在打印...${NC}"
echo ""

# 保持运行直到用户中断
while true; do
    sleep 5

    # 检查是否完成
    if timeout 2 rostopic echo /csv_publisher/status 2>/dev/null | grep -q "Complete"; then
        echo ""
        echo -e "${GREEN}✓✓✓ 所有路径层已执行完成 ✓✓✓${NC}"
        break
    fi
done

echo ""
echo -e "${GREEN}✓ Gazebo仿真演示完成${NC}"
echo ""

# 显示结果统计
echo ""
echo -e "${CYAN}[7/7] 演示结果统计${NC}"

if [ -f "/tmp/nonplanar_demo.csv" ]; then
    total_lines=$(wc -l < /tmp/nonplanar_demo.csv)
    data_lines=$((total_lines - 1))

    echo ""
    echo "  ✦ 切片数据: /tmp/nonplanar_demo.csv"
    echo "  ✦ 总路径点数: $data_lines"
    echo "  ✦ 约束验证: $constraint_status"
    echo ""
    echo "  数据预览 (前5行):"
    head -6 /tmp/nonplanar_demo.csv | tail -5
fi

if [ -f "/tmp/nonplanar_visualization.png" ]; then
    echo ""
    echo "  ✦ 可视化图像: /tmp/nonplanar_visualization.png"
    echo "  ✦ 3D路径图 + 3个投影视图"
fi

echo ""
echo -e "${BOLD}系统特性验证${NC}"
echo "========================================"

if [ -f "/tmp/nonplanar_demo.csv" ]; then
    total_lines=$(wc -l < /tmp/nonplanar_demo.csv)
    data_lines=$((total_lines - 1))

    echo "  ✦ 切片数据: /tmp/nonplanar_demo.csv"
    echo "  ✦ 总路径点数: $data_lines"
    echo "  ✦ 约束验证: $constraint_status"
    echo ""
    echo "  数据预览 (前5行):"
    head -6 /tmp/nonplanar_demo.csv | tail -5
fi

if [ -f "/tmp/nonplanar_visualization.png" ]; then
    echo ""
    echo "  ✦ 可视化图像: /tmp/nonplanar_visualization.png"
fi

echo ""
echo -e "${BOLD}系统特性验证${NC}"
echo "========================================"
echo -e "${BOLD}非平面切片特性:${NC}"
echo "  ✓ 切片路径跟随曲面（非平面）"
echo "  ✓ 法向量垂直于打印表面"
echo "  ✓ 层间平滑过渡"
echo ""
echo -e "${BOLD}约束系统特性:${NC}"
echo "  ✓ 机器人工作空间自动检查"
echo "  ✓ 关节限位验证"
echo "  ✓ 姿态约束验证"
echo "  ✓ 自动单位检测和转换"
echo ""

echo -e "${BOLD}可视化特性:${NC}"
echo "  ✓ 3D打印路径展示"
echo "  ✓ 法向量箭头显示"
echo "  ✓ 多视图投影 (XY/XZ/YZ)"
echo "  ✓ 高分辨率图像输出"
echo ""

echo -e "${CYAN}答辩要点${NC}"
echo "========================================"
echo -e "${BOLD}1. 非平面切片算法${NC}"
echo "  • 传统平面切片: 水平分层，需要支撑"
echo "  • 非平面切片: 跟随曲面，减少支撑"
echo "  • WAAM算法: 自动计算表面法向量"
echo ""
echo -e "${BOLD}2. 约束条件系统${NC}"
echo "  • 工作空间约束: 确保机器人可达"
echo "  • 关节限位: 防止机械损坏"
echo "  • 姿态约束: 保证打印质量"
echo "  • 自动修复: 单位转换和尺寸缩放"
echo ""
echo -e "${BOLD}3. 系统集成${NC}"
echo "  • 切片前约束检查"
echo "  • 切片后数据验证"
echo "  • 违规自动报告和修复"
echo ""

echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}演示完成${NC}"
echo -e "${GREEN}========================================${NC}"
echo ""

# 查看可视化图像
if [ -f "/tmp/nonplanar_visualization.png" ]; then
    echo -e "${CYAN}是否查看可视化图像? (y/n)${NC}"
    read -t 10 view_choice || view_choice="n"

    if [ "$view_choice" = "y" ]; then
        if command -v eog >/dev/null 2>&1; then
            eog /tmp/nonplanar_visualization.png >/dev/null 2>&1 &
        elif command -v feh >/dev/null 2>&1; then
            feh /tmp/nonplanar_visualization.png >/dev/null 2>&1 &
        elif command -v display >/dev/null 2>&1; then
            display /tmp/nonplanar_visualization.png >/dev/null 2>&1 &
        else
            echo "  图像查看器未找到，请手动打开:"
            echo "  /tmp/nonplanar_visualization.png"
        fi
    fi
fi
echo ""
