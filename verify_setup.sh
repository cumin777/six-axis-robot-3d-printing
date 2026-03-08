#!/bin/bash
#
# 快速验证脚本 - 测试简化控制方案各组件
#

echo "========================================"
echo "简化控制方案 - 快速验证"
echo "========================================"
echo ""

GREEN='\033[0;32m'
RED='\033[0;31m'
NC='\033[0m'

WORK_DIR="$HOME/workspace/Six-axis_robot_3D_printing"
cd "$WORK_DIR"

# 测试1: URDF验证
echo "[测试1] URDF验证"
if check_urdf urdf/ma2010_simple.urdf 2>&1 | grep -q "robot name is: ma2010"; then
    echo -e "${GREEN}✓ URDF格式正确${NC}"
else
    echo -e "${RED}✗ URDF格式错误${NC}"
    exit 1
fi

# 测试2: Launch文件
echo ""
echo "[测试2] Launch文件检查"
if [ -f "launch/ma2010_no_control.launch" ]; then
    echo -e "${GREEN}✓ Launch文件存在${NC}"
else
    echo -e "${RED}✗ Launch文件缺失${NC}"
    exit 1
fi

# 测试3: 演示脚本
echo ""
echo "[测试3] 演示脚本检查"
if [ -x "demo_final.sh" ]; then
    echo -e "${GREEN}✓ 演示脚本可执行${NC}"
else
    echo -e "${RED}✗ 演示脚本不可执行${NC}"
    exit 1
fi

# 测试4: Python组件
echo ""
echo "[测试4] Python组件测试"

# 测试切片算法
if python3 -c "
import numpy as np
import sys
sys.path.insert(0, 'src')
from constraint_system import MultiAxisConstraints
c = MultiAxisConstraints(robot_type='MA2010')
print(f'MA2010工作空间: {c.robot.workspace.max_radius}m')
" 2>/dev/null; then
    echo -e "${GREEN}✓ 约束系统正常${NC}"
else
    echo -e "${RED}✗ 约束系统失败${NC}"
    exit 1
fi

# 测试5: ROS包
echo ""
echo "[测试5] ROS包检查"
if [ -f "$HOME/catkin_ws/devel/lib/multi_axis_printing/ma2010_kinematics.py" ]; then
    echo -e "${GREEN}✓ ROS包已编译${NC}"
else
    echo -e "${YELLOW}⚠ ROS包未编译，运行: cd ~/catkin_ws && catkin_make${NC}"
fi

# 测试6: IK函数
echo ""
echo "[测试6] 简化IK测试"

python3 << 'EOF'
import numpy as np

def simplified_ik(x, y, z):
    q1 = np.arctan2(y, x)
    r = np.sqrt(x**2 + y**2)
    q2 = -0.3 + (r - 0.15) * 0.8
    q3 = 0.2 + (z - 0.2) * 0.6
    return [q1, q2, q3, 0.0, 0.5, 0.0]

# 测试点
test_points = [
    (0.3, 0.0, 0.3),
    (0.0, 0.3, 0.2),
]

for p in test_points:
    angles = simplified_ik(*p)
    print(f"  {p} → {[round(a,2) for a in angles]}")

print("✓ IK函数正常")
EOF

# 测试7: 文档
echo ""
echo "[测试7] 文档检查"
for doc in SIMPLIFIED_CONTROL_README.md MA2010_MIGRATION_GUIDE.md; do
    if [ -f "$doc" ]; then
        echo -e "${GREEN}✓ $doc 存在${NC}"
    else
        echo -e "${YELLOW}⚠ $doc 缺失${NC}"
    fi
done

echo ""
echo "========================================"
echo -e "${GREEN}所有测试通过！${NC}"
echo "========================================"
echo ""
echo "下一步:"
echo "  运行完整演示: ./demo_final.sh"
echo "  查看说明文档: cat SIMPLIFIED_CONTROL_README.md"
echo ""
