# 六轴机器人3D打印系统 - 多轴非平面切片与仿真

## 项目简介

本项目实现基于UR5六轴机器人的非平面切片算法与Gazebo仿真系统，支持：
- 非平面切片算法（跟随曲面形状）
- 机器人约束条件验证系统
- Gazebo机器人路径执行仿真
- 3D路径可视化

## 目录结构

```
Six-axis_robot_3D_printing/
├── README.md                   # 项目说明文档
├── demo.sh                     # 主演示脚本（一键运行）
├── CMakeLists.txt              # ROS catkin编译配置
├── package.xml                 # ROS包描述文件
└── src/                        # 源代码目录
    ├── constraint_system.py    # 多轴约束条件系统核心
    ├── constraint_checker.py   # 约束条件检查器
    ├── initialize_ur5.py       # UR5机器人初始化脚本
    ├── csv_waypoint_publisher.py    # CSV路径点发布器
    ├── waypoint_follower_improved.py # 路径跟随器（含IK求解）
    └── ur5_kinematics.py       # UR5运动学求解器（PyKDL）
```

## 依赖关系图

```
demo.sh
  ├── Python内嵌切片算法
  │   └── constraint_system.py (约束系统)
  ├── constraint_checker.py (约束检查)
  ├── Python内嵌可视化
  ├── Gazebo仿真
  │   ├── initialize_ur5.py
  │   ├── csv_waypoint_publisher.py
  │   └── waypoint_follower_improved.py
  │       └── ur5_kinematics.py
  └── CMakeLists.txt (ROS编译)
```

## 系统要求

- **ROS版本**: ROS1 Noetic
- **Python**: 3.8+
- **Gazebo**: 11.0+
- **UR5机器人**: ur_gazebo包
- **Python依赖**:
  - numpy
  - matplotlib
  - PyKDL
  - urdf_parser_py

## 安装与使用

### 1. 安装依赖

```bash
# 安装ROS1 Noetic (如果未安装)
sudo apt install ros-noetic-desktop-full

# 安装UR5机器人包
sudo apt install ros-noetic-ur-gazebo ros-noetic-ur-description

# 安装Python依赖
pip3 install numpy matplotlib PyKDL urdf_parser_py
```

### 2. 编译ROS包

```bash
# 创建catkin工作空间（如果不存在）
cd ~/catkin_ws/src

# 创建符号链接到本项目
ln -s ~/workspace/Six-axis_robot_3D_printing multi_axis_printing

# 编译
cd ~/catkin_ws
catkin_make

# 加载环境
source devel/setup.bash
```

### 3. 运行演示

```bash
cd ~/workspace/Six-axis_robot_3D_printing
chmod +x demo.sh
./demo.sh
```

## 核心模块说明

### 1. constraint_system.py

多轴机器人约束条件系统核心模块。

**主要类**:
- `MultiAxisConstraints`: 多轴系统约束（机械臂+转台）
- `RobotConstraints`: 机器人约束集合
- `WorkspaceBoundary`: 工作空间边界约束
- `OrientationConstraint`: 姿态约束

**功能**:
- 定义UR5机器人的工作空间、关节限位、速度约束
- 提供约束条件检查接口
- 支持自定义约束参数

### 2. constraint_checker.py

约束条件检查器命令行工具。

**功能**:
- 读取CSV格式切片数据
- 检查数据是否满足UR5约束条件
- 自动检测单位（米/毫米）并转换
- 自动缩放尺寸以适配工作空间

**用法**:
```bash
python3 constraint_checker.py /tmp/nonplanar_demo.csv
```

### 3. initialize_ur5.py

UR5机器人初始化脚本。

**功能**:
- 发送UR5到安全初始位置
- 发布JointTrajectory消息到轨迹控制器

**初始位置**:
```
shoulder_pan:     0.0°
shoulder_lift:  -90.0°
elbow:           90.0°
wrist_1:        -90.0°
wrist_2:          0.0°
wrist_3:          0.0°
```

### 4. csv_waypoint_publisher.py

CSV路径点发布器ROS节点。

**功能**:
- 读取CSV格式切片数据 (layer,x,y,z,nx,ny,nz)
- 按层发布路径点为MarkerArray消息
- 计算每个点的法向量四元数表示
- 发布到 `/slicing/waypoints` 话题

**ROS参数**:
- `~csv_file`: CSV文件路径（默认: /tmp/nonplanar_demo.csv）
- `~publish_rate`: 发布频率Hz（默认: 1.0）
- `~points_per_layer`: 每层采样点数（默认: 50）
- `~start_layer`: 起始层（默认: 0）
- `~end_layer`: 结束层（默认: -1表示所有层）

**发布话题**:
- `/slicing/waypoints` (visualization_msgs/MarkerArray)
- `/csv_publisher/status` (std_msgs/String)

### 5. waypoint_follower_improved.py

路径跟随器ROS节点（含IK求解）。

**功能**:
- 订阅 `/slicing/waypoints` 获取路径点
- 使用PyKDL求解UR5逆运动学
- 生成JointTrajectory控制机器人运动
- 支持平滑轨迹插值

**ROS参数**:
- `~base_frame`: 基坐标系（默认: base_link）
- `~end_effector_frame`: 末端执行器（默认: tcp_link）
- `~execution_speed`: 每点执行时间秒（默认: 0.1）
- `~smoothing_enabled`: 启用平滑（默认: true）

**订阅话题**:
- `/slicing/waypoints` (visualization_msgs/MarkerArray)
- `/joint_states` (sensor_msgs/JointState)

**发布话题**:
- `/eff_joint_traj_controller/command` (trajectory_msgs/JointTrajectory)
- `/follower/status` (std_msgs/String)

### 6. ur5_kinematics.py

UR5运动学求解器（基于PyKDL）。

**功能**:
- 正运动学：关节角度 → 末端位姿
- 逆运动学：末端位姿 → 关节角度
- 支持KDL求解器和简化几何IK

**DH参数** (标准UR5):
```
d1 = 0.089159 m
a2 = -0.42500 m
a3 = -0.39225 m
d4 = 0.10915 m
d5 = 0.09465 m
d6 = 0.0823 m
```

## CSV数据格式

切片数据CSV文件格式 (layer,x,y,z,nx,ny,nz):

```csv
layer,x,y,z,nx,ny,nz
0,-0.413347,0.009769,0.019701,-0.580113,0.013710,0.814421
0,-0.418092,0.007442,0.013111,-0.580183,0.010327,0.814421
...
```

- **layer**: 层编号（从0开始）
- **x,y,z**: 位置坐标（单位：米）
- **nx,ny,nz**: 法向量（归一化）

## ROS话题列表

| 话题名称 | 消息类型 | 方向 | 说明 |
|---------|---------|------|------|
| /slicing/waypoints | visualization_msgs/MarkerArray | 发布者→跟随器 | 路径点数据 |
| /csv_publisher/status | std_msgs/String | 发布器 | 发布状态 |
| /follower/status | std_msgs/String | 跟随器 | 执行状态 |
| /joint_states | sensor_msgs/JointState | Gazebo→跟随器 | 关节状态反馈 |
| /eff_joint_traj_controller/command | trajectory_msgs/JointTrajectory | 跟随器→控制器 | 关节轨迹命令 |

## UR5机器人约束参数

| 约束类型 | 参数 | 值 |
|---------|------|-----|
| 工作空间半径 | min | 0.1 m |
| 工作空间半径 | max | 0.85 m |
| 工作空间高度 | min | -0.2 m |
| 工作空间高度 | max | 1.2 m |
| 最大线速度 | - | 0.5 m/s |
| 最大角速度 | - | 1.0 rad/s |
| 最大倾斜角 | - | 45° |

## 演示流程

demo.sh执行以下步骤：

1. **清理环境** - 清理残留ROS进程
2. **配置环境** - 设置Python路径
3. **生成切片数据** - 非平面切片算法生成25层圆锥切片
4. **约束验证** - 检查数据是否满足UR5约束
5. **3D可视化** - matplotlib显示3D路径和法向量
6. **Gazebo仿真** - 启动UR5机器人并执行路径
7. **结果统计** - 显示执行统计信息

## 常见问题

### Q: 机器人不移动？
A: 检查以下几点：
1. Gazebo是否正常启动
2. `rostopic echo /joint_states` 是否有数据
3. 路径点是否在工作空间内
4. IK求解是否成功

### Q: 约束检查失败？
A: 检查数据单位：
- 位置应为米（m），不是毫米（mm）
- 法向量应为归一化单位向量

### Q: 编译失败？
A: 确保已安装所有依赖：
```bash
sudo apt install ros-noetic-catkin python3-catkin-tools
```

## 技术栈

- **ROS1 Noetic**: 机器人操作系统
- **Gazebo 11**: 物理仿真器
- **PyKDL**: 运动学求解库
- **NumPy**: 数值计算
- **Matplotlib**: 数据可视化

## 参考文献

1. UR5机器人技术参数: Universal Robots
2. 非平面切片算法: WAAM项目
3. PyKDL文档: orocos-kdl.github.io

## 许可证

本项目仅供学术研究使用。

## 作者

多轴联动3D打印课题组

## 更新日志

- 2026-03-08: 初始版本，集成约束系统和Gazebo仿真
