#!/bin/bash
#
# MA2010 快速测试脚本
# 验证MA2010系统各组件是否正常工作
#

echo "========================================"
echo "MA2010 系统测试"
echo "========================================"
echo ""

# 颜色
GREEN='\033[0;32m'
RED='\033[0;31m'
NC='\033[0m'

WORK_DIR="$HOME/workspace/Six-axis_robot_3D_printing"
cd "$WORK_DIR"
export PYTHONPATH="$WORK_DIR/src:$PYTHONPATH"

# 测试1: URDF验证
echo "[测试1] URDF验证..."
if check_urdf urdf/ma2010_standalone.urdf >/dev/null 2>&1; then
    echo -e "${GREEN}✓ URDF格式正确${NC}"
else
    echo -e "${RED}✗ URDF格式错误${NC}"
    exit 1
fi

# 测试2: 运动学求解器
echo ""
echo "[测试2] 运动学求解器..."
if python3 src/ma2010_kinematics.py >/dev/null 2>&1; then
    echo -e "${GREEN}✓ 运动学求解器正常${NC}"
else
    echo -e "${RED}✗ 运动学求解器失败${NC}"
    exit 1
fi

# 测试3: 约束系统
echo ""
echo "[测试3] MA2010约束系统..."
if python3 -c "
import sys
sys.path.insert(0, 'src')
from constraint_system import MultiAxisConstraints
c = MultiAxisConstraints(robot_type='MA2010')
print('MA2010工作空间:', c.robot.workspace.max_radius)
" 2>/dev/null; then
    echo -e "${GREEN}✓ 约束系统正常${NC}"
else
    echo -e "${RED}✗ 约束系统失败${NC}"
    exit 1
fi

# 测试4: ROS包
echo ""
echo "[测试4] ROS包编译..."
if [ -f ~/catkin_ws/devel/lib/multi_axis_printing/initialize_ma2010.py ]; then
    echo -e "${GREEN}✓ ROS包已编译${NC}"
else
    echo -e "${RED}✗ ROS包未找到，请运行: cd ~/catkin_ws && catkin_make${NC}"
    exit 1
fi

# 测试5: Mesh文件
echo ""
echo "[测试5] Mesh文件检查..."
mesh_count=$(find urdf/MA_2010_A0/meshes -name "*.stl" 2>/dev/null | wc -l)
if [ $mesh_count -gt 0 ]; then
    echo -e "${GREEN}✓ 找到 $mesh_count 个STL mesh文件${NC}"
else
    echo -e "${RED}✗ Mesh文件未找到${NC}"
    exit 1
fi

# 测试6: 启动文件
echo ""
echo "[测试6] 启动文件检查..."
if [ -f launch/ma2010_bringup.launch ]; then
    echo -e "${GREEN}✓ Gazebo启动文件存在${NC}"
else
    echo -e "${RED}✗ Gazebo启动文件未找到${NC}"
    exit 1
fi

if [ -f config/ma2010_controllers.yaml ]; then
    echo -e "${GREEN}✓ 控制器配置存在${NC}"
else
    echo -e "${RED}✗ 控制器配置未找到${NC}"
    exit 1
fi

# 测试7: 演示脚本
echo ""
echo "[测试7] 演示脚本检查..."
if [ -x demo_ma2010.sh ]; then
    echo -e "${GREEN}✓ MA2010演示脚本可执行${NC}"
else
    echo -e "${RED}✗ 演示脚本未找到或不可执行${NC}"
    exit 1
fi

# 测试8: 文档
echo ""
echo "[测试8] 迁移文档检查..."
if [ -f MA2010_MIGRATION_GUIDE.md ]; then
    echo -e "${GREEN}✓ 迁移文档存在${NC}"
else
    echo -e "${RED}✗ 迁移文档未找到${NC}"
    exit 1
fi

echo ""
echo "========================================"
echo -e "${GREEN}所有测试通过！${NC}"
echo "========================================"
echo ""
echo "下一步:"
echo "  运行完整演示: ./demo_ma2010.sh"
echo "  查看迁移文档: cat MA2010_MIGRATION_GUIDE.md"
echo ""
