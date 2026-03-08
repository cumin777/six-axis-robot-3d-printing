# 快速入门指南

## 一、首次安装 (5分钟)

### 1. 安装ROS依赖

```bash
sudo apt install ros-noetic-ur-gazebo ros-noetic-ur-description
pip3 install numpy matplotlib PyKDL urdf_parser_py
```

### 2. 编译ROS包

```bash
# 创建符号链接
cd ~/catkin_ws/src
ln -s ~/workspace/Six-axis_robot_3D_printing multi_axis_printing

# 编译
cd ~/catkin_ws
catkin_make

# 加载环境
source devel/setup.bash
```

### 3. 验证安装

```bash
# 检查包
rospack find multi_axis_printing

# 应该输出: /home/x-john/catkin_ws/src/multi_axis_printing
```

---

## 二、快速运行 (3步)

```bash
cd ~/workspace/Six-axis_robot_3D_printing
./demo.sh
```

按回车键开始，脚本将自动执行：
1. 生成非平面切片数据
2. 验证约束条件
3. 生成3D可视化
4. 启动Gazebo仿真
5. 执行机器人运动

---

## 三、单独运行各模块

### 3.1 只生成切片数据

```bash
cd ~/workspace/Six-axis_robot_3D_printing
export PYTHONPATH="$PWD/src:$PYTHONPATH"
python3 << 'EOF'
import numpy as np
import sys
sys.path.insert(0, 'src')
from src.constraint_system import MultiAxisConstraints

# ... (切片代码见demo.sh)
EOF
```

### 3.2 只检查约束

```bash
python3 src/constraint_checker.py /tmp/nonplanar_demo.csv
```

### 3.3 只启动Gazebo仿真

```bash
# 终端1: 启动Gazebo
roslaunch ur_gazebo ur5_bringup.launch

# 终端2: 初始化UR5
python3 src/initialize_ur5.py

# 终端3: 启动发布器
rosrun multi_axis_printing csv_waypoint_publisher.py \
    _csv_file:=/tmp/nonplanar_demo.csv

# 终端4: 启动跟随器
rosrun multi_axis_printing waypoint_follower_improved.py
```

---

## 四、监控命令

```bash
# 查看路径点发布状态
rostopic echo /csv_publisher/status

# 查看跟随器状态
rostopic echo /follower/status

# 查看机器人关节状态
rostopic echo /joint_states

# 可视化TF树
rosrun rqt_tf_tree rqt_tf_tree

# 查看节点图
rosrun rqt_graph rqt_graph
```

---

## 五、常见问题

### Q: 编译失败 "package not found"
```bash
cd ~/catkin_ws
rm -rf build devel
catkin_make
```

### Q: Gazebo启动失败
```bash
# 清理环境
killall gzserver gzclient
rm -rf ~/.gazebo/log/*
```

### Q: 机器人不移动
```bash
# 检查节点
rosnode list

# 检查话题
rostopic list

# 查看错误
rosnode info /improved_waypoint_follower
```

---

## 六、文件说明

| 文件 | 说明 |
|------|------|
| `demo.sh` | 主演示脚本，一键运行所有功能 |
| `README.md` | 项目详细说明文档 |
| `ANALYSIS.md` | 代码分析和技术文档 |
| `src/constraint_system.py` | 约束系统核心库 |
| `src/constraint_checker.py` | 约束检查工具 |
| `src/initialize_ur5.py` | UR5初始化脚本 |
| `src/csv_waypoint_publisher.py` | CSV路径点发布器 |
| `src/waypoint_follower_improved.py` | 路径跟随器 |
| `src/ur5_kinematics.py` | UR5运动学求解器 |
| `CMakeLists.txt` | ROS编译配置 |
| `package.xml` | ROS包描述 |

---

## 七、下一步

1. 阅读 `README.md` 了解系统架构
2. 阅读 `ANALYSIS.md` 了解技术细节
3. 运行 `demo.sh` 查看完整演示
4. 修改参数进行自定义实验

---

**文档版本**: v1.0.0
**更新时间**: 2026-03-08
