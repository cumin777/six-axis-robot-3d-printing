# MA2010机器人迁移指南
## 完全复现waan项目六轴机器人实现

---

## 一、概述

本文档详细说明如何将当前系统从UR5机器人迁移到YASKAWA MA2010六轴机器人，实现与waan项目的完全对齐。

### 1.1 为什么选择MA2010

| 对比项 | UR5 | MA2010 (waan) |
|--------|-----|---------------|
| **来源** | Universal Robots | YASKAWA (安川) |
| **自由度** | 6轴 | 6轴 |
| **载重** | 5kg | 10kg |
| **工作半径** | 0.85m | ~2.0m |
| **用途** | 轻型协作机器人 | 工业级焊接机器人 |
| **waan使用** | ❌ | ✅ 主要打印机器人 |
| **末端执行器** | 通用夹爪 | 焊枪 (WAAM) |

**关键优势**:
- MA2010是waan项目实际使用的机器人
- 完整URDF和mesh文件已就绪
- 工业级载重和覆盖范围
- 配置参数齐全

---

## 二、MA2010技术规格

### 2.1 DH参数 (从waan配置提取)

根据Robot Raconteur配置文件，MA2010使用标准DH参数：

```
关节  H (轴方向)           P (位置, mm)      关节名称
--------------------------------------------------------------------
1     [0, 0, 1]          [0, 0, 0]        joint_1_s  (基座旋转)
2     [0, 1, 0]          [150, 0, 0]      joint_2_l  (肩部)
3     [0, -1, 0]         [0, 0, 760]      joint_3_u  (肘部)
4     [-1, 0, 0]         [0, 0, 200]      joint_4_r  (腕部1)
5     [0, -1, 0]         [1082, 0, 0]     joint_5_b  (腕部2)
6     [-1, 0, 0]         [100, 0, 0]      joint_6_t  (腕部3)
```

**坐标系说明**:
- 基座高度: 505mm (从base_link到第1关节)
- 末端工具偏移: 100mm (从link_6_t到tool0)

### 2.2 关节限制

| 关节 | 名称 | 角度范围 (rad) | 角度范围 (度) | 最大速度 (rad/s) | 最大力矩 (Nm) |
|------|------|----------------|---------------|------------------|---------------|
| 1 | joint_1_s | [-3.142, 3.142] | [-180°, 180°] | 3.44 | 3087 |
| 2 | joint_2_l | [-1.833, 2.705] | [-105°, 155°] | 3.32 | 2744 |
| 3 | joint_3_u | [-1.501, 2.793] | [-86°, 160°] | 3.67 | 875 |
| 4 | joint_4_r | [-2.618, 2.618] | [-150°, 150°] | 7.16 | 78 |
| 5 | joint_5_b | [-2.356, 1.571] | [-135°, 90°] | 7.16 | 60 |
| 6 | joint_6_t | [-3.665, 3.665] | [-210°, 210°] | 10.65 | 30 |

### 2.3 工作空间估算

基于DH参数和关节限制，MA2010工作空间约为：
- **最大半径**: 约2000mm (2.0m)
- **最小半径**: 约500mm
- **高度范围**: 地面到约2500mm
- **载重**: 10kg (焊枪+线缆)

---

## 三、迁移实施步骤

### 步骤1: 复制URDF和Mesh文件 (5分钟)

```bash
# 1. 创建urdf目录
cd ~/workspace/Six-axis_robot_3D_printing
mkdir -p urdf/MA2010

# 2. 复制URDF文件
cp ~/workspace/waan/config/urdf/MA_2010_A0.urdf \
   ~/workspace/Six-axis_robot_3D_printing/urdf/MA2010/

# 3. 复制mesh文件
cp -r ~/workspace/waan/config/urdf/MA_2010_A0 \
   ~/workspace/Six-axis_robot_3D_printing/urdf/

# 4. 复制焊枪模型 (可选)
cp ~/workspace/waan/config/urdf/MA_2010_A0/meshes/visual/torch.stl \
   ~/workspace/Six-axis_robot_3D_printing/urdf/MA2010/

# 验证
ls -l ~/workspace/Six-axis_robot_3D_printing/urdf/MA_2010_A0/meshes/visual/
# 应该看到: base_link.stl, link_1_s.stl, ..., link_6_t.stl, torch.stl
```

### 步骤2: 创建独立的MA2010 URDF (10分钟)

由于原始URDF引用ROS包路径，需要创建独立版本：

**文件**: `urdf/ma2010_standalone.urdf`

```xml
<?xml version="1.0"?>
<robot name="ma2010">
  <!-- 材质定义 -->
  <material name="yaskawa_blue">
    <color rgba="0.129 0.149 0.749 1"/>
  </material>

  <!-- base_link -->
  <link name="base_link">
    <visual>
      <geometry>
        <!-- 使用相对路径或Gazebo模型路径 -->
        <mesh filename="../urdf/MA_2010_A0/meshes/visual/base_link.stl"/>
      </geometry>
      <material name="yaskawa_blue"/>
    </visual>
    <collision>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/collision/base_link.stl"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="50.0"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <inertia ixx="1.0" ixy="0.0" ixz="0.0" iyy="1.0" iyz="0.0" izz="1.0"/>
    </inertial>
  </link>

  <!-- link_1_s -->
  <link name="link_1_s">
    <visual>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/visual/link_1_s.stl"/>
      </geometry>
      <material name="yaskawa_blue"/>
    </visual>
    <collision>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/collision/link_1_s.stl"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="30.0"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <inertia ixx="0.5" ixy="0.0" ixz="0.0" iyy="0.5" iyz="0.0" izz="0.5"/>
    </inertial>
  </link>

  <!-- joint_1_s -->
  <joint name="joint_1_s" type="revolute">
    <parent link="base_link"/>
    <child link="link_1_s"/>
    <origin rpy="0 0 0" xyz="0 0 0.505"/>
    <axis xyz="0 0 1"/>
    <limit effort="3087" lower="-3.1416" upper="3.1416" velocity="3.4383"/>
    <dynamics damping="0.7" friction="0.0"/>
  </joint>

  <!-- link_2_l -->
  <link name="link_2_l">
    <visual>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/visual/link_2_l.stl"/>
      </geometry>
      <material name="yaskawa_blue"/>
    </visual>
    <collision>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/collision/link_2_l.stl"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="40.0"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <inertia ixx="0.8" ixy="0.0" ixz="0.0" iyy="0.8" iyz="0.0" izz="0.8"/>
    </inertial>
  </link>

  <!-- joint_2_l -->
  <joint name="joint_2_l" type="revolute">
    <parent link="link_1_s"/>
    <child link="link_2_l"/>
    <origin rpy="0 0 0" xyz="0.150 0 0"/>
    <axis xyz="0 1 0"/>
    <limit effort="2744" lower="-1.8326" upper="2.7052" velocity="3.3161"/>
    <dynamics damping="0.7" friction="0.0"/>
  </joint>

  <!-- link_3_u -->
  <link name="link_3_u">
    <visual>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/visual/link_3_u.stl"/>
      </geometry>
      <material name="yaskawa_blue"/>
    </visual>
    <collision>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/collision/link_3_u.stl"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="25.0"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <inertia ixx="0.4" ixy="0.0" ixz="0.0" iyy="0.4" iyz="0.0" izz="0.4"/>
    </inertial>
  </link>

  <!-- joint_3_u -->
  <joint name="joint_3_u" type="revolute">
    <parent link="link_2_l"/>
    <child link="link_3_u"/>
    <origin rpy="0 0 0" xyz="0 0 0.760"/>
    <axis xyz="0 -1 0"/>
    <limit effort="875" lower="-1.5009" upper="2.7925" velocity="3.6652"/>
    <dynamics damping="0.7" friction="0.0"/>
  </joint>

  <!-- link_4_r -->
  <link name="link_4_r">
    <visual>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/visual/link_4_r.stl"/>
      </geometry>
      <material name="yaskawa_blue"/>
    </visual>
    <collision>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/collision/link_4_r.stl"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="10.0"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <inertia ixx="0.2" ixy="0.0" ixz="0.0" iyy="0.2" iyz="0.0" izz="0.2"/>
    </inertial>
  </link>

  <!-- joint_4_r -->
  <joint name="joint_4_r" type="revolute">
    <parent link="link_3_u"/>
    <child link="link_4_r"/>
    <origin rpy="0 0 0" xyz="0 0 0.200"/>
    <axis xyz="-1 0 0"/>
    <limit effort="78" lower="-2.6180" upper="2.6180" velocity="7.1558"/>
    <dynamics damping="0.7" friction="0.0"/>
  </joint>

  <!-- link_5_b -->
  <link name="link_5_b">
    <visual>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/visual/link_5_b.stl"/>
      </geometry>
      <material name="yaskawa_blue"/>
    </visual>
    <collision>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/collision/link_5_b.stl"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="5.0"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <inertia ixx="0.1" ixy="0.0" ixz="0.0" iyy="0.1" iyz="0.0" izz="0.1"/>
    </inertial>
  </link>

  <!-- joint_5_b -->
  <joint name="joint_5_b" type="revolute">
    <parent link="link_4_r"/>
    <child link="link_5_b"/>
    <origin rpy="0 0 0" xyz="1.082 0 0"/>
    <axis xyz="0 -1 0"/>
    <limit effort="60" lower="-2.3562" upper="1.5708" velocity="7.1558"/>
    <dynamics damping="0.7" friction="0.0"/>
  </joint>

  <!-- link_6_t -->
  <link name="link_6_t">
    <visual>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/visual/link_6_t.stl"/>
      </geometry>
      <material name="yaskawa_blue"/>
    </visual>
    <collision>
      <geometry>
        <mesh filename="../urdf/MA_2010_A0/meshes/collision/link_6_t.stl"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="2.0"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <inertia ixx="0.05" ixy="0.0" ixz="0.0" iyy="0.05" iyz="0.0" izz="0.05"/>
    </inertial>
  </link>

  <!-- joint_6_t -->
  <joint name="joint_6_t" type="revolute">
    <parent link="link_5_b"/>
    <child link="link_6_t"/>
    <origin rpy="0 0 0" xyz="0 0 0"/>
    <axis xyz="-1 0 0"/>
    <limit effort="30" lower="-3.6652" upper="3.6652" velocity="10.6465"/>
    <dynamics damping="0.7" friction="0.0"/>
  </joint>

  <!-- tool0 (末端法兰) -->
  <link name="tool0"/>
  <joint name="joint_6_t-tool0" type="fixed">
    <origin rpy="0 0 0" xyz="0.100 0 0"/>
    <parent link="link_6_t"/>
    <child link="tool0"/>
  </joint>

  <!-- base_link (世界坐标系) -->
  <link name="base"/>
  <joint name="base_link-base" type="fixed">
    <origin rpy="0 0 0" xyz="0 0 0.505"/>
    <parent link="base_link"/>
    <child link="base"/>
  </joint>
</robot>
```

### 步骤3: 创建MA2010运动学求解器 (30分钟)

**文件**: `src/ma2010_kinematics.py`

```python
#!/usr/bin/env python3
"""
MA2010 Kinematics Solver
基于waan项目DH参数的逆运动学求解
"""

import numpy as np
import rospy
import sys
from pathlib import Path

# 尝试导入PyKDL
try:
    import PyKDL
    from urdf_parser_py.urdf import URDF
    KDL_AVAILABLE = True
except ImportError:
    KDL_AVAILABLE = False
    rospy.logwarn("[MA2010] PyKDL not available, using geometric IK")


class MA2010Kinematics:
    """MA2010机器人运动学求解器"""

    def __init__(self):
        self.robot_name = "MA2010"
        self.num_joints = 6

        # MA2010关节名称 (从URDF)
        self.joint_names = [
            'joint_1_s',   # 基座旋转
            'joint_2_l',   # 肩部
            'joint_3_u',   # 肘部
            'joint_4_r',   # 腕部1
            'joint_5_b',   # 腕部2
            'joint_6_t'    # 腕部3
        ]

        # 关节限制 (rad)
        self.joint_limits = [
            (-3.1416, 3.1416),   # joint_1_s
            (-1.8326, 2.7052),   # joint_2_l
            (-1.5009, 2.7925),   # joint_3_u
            (-2.6180, 2.6180),   # joint_4_r
            (-2.3562, 1.5708),   # joint_5_b
            (-3.6652, 3.6652)    # joint_6_t
        ]

        # DH参数 (从waan配置)
        # d: 沿Z轴的偏移, a: 沿X轴的长度, alpha: 绕X轴的旋转
        self.dh_params = {
            'd': [0.505, 0.0, 0.760, 0.200, 0.0, 0.100],  # meters
            'a': [0.0, 0.150, 0.0, 0.0, 1.082, 0.0],      # meters
            'alpha': [0, np.pi/2, -np.pi/2, np.pi/2, -np.pi/2, np.pi]
        }

        # 初始化PyKDL求解器
        if KDL_AVAILABLE:
            self._init_kdl_solver()

    def _init_kdl_solver(self):
        """初始化PyKDL求解器"""
        try:
            # 读取URDF文件
            urdf_path = Path(__file__).parent.parent / "urdf" / "ma2010_standalone.urdf"
            if not urdf_path.exists():
                urdf_path = Path(__file__).parent.parent / "urdf" / "MA_2010_A0.urdf"

            if not urdf_path.exists():
                rospy.logwarn(f"[MA2010] URDF not found at {urdf_path}")
                self.kdl_solver = None
                return

            # 解析URDF
            self.robot_urdf = URDF.from_xml_file(str(urdf_path))

            # 创建KDL链
            self.kdl_chain = PyKDL.Chain()
            self._add_kdl_segments()

            # 创建IK求解器 (LMA算法)
            self.kdl_ik_solver = PyKDL.ChainIkSolverPos_LMA(self.kdl_chain)
            self.kdl_fk_solver = PyKDL.ChainFkSolverPos_recursive(self.kdl_chain)

            rospy.loginfo("[MA2010] PyKDL solver initialized")

        except Exception as e:
            rospy.logerr(f"[MA2010] Failed to init KDL: {e}")
            self.kdl_solver = None

    def _add_kdl_segments(self):
        """从DH参数构建KDL链"""
        # 简化版本：使用固定DH参数
        # 实际应从URDF解析

        # Joint 1
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotZ),
            PyKDL.Frame().DH(0, 0, 0.505, 0)
        ))

        # Joint 2
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotY),
            PyKDL.Frame().DH(0.150, np.pi/2, 0, 0)
        ))

        # Joint 3
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotY),
            PyKDL.Frame().DH(0, -np.pi/2, 0.760, 0)
        ))

        # Joint 4
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotX),
            PyKDL.Frame().DH(0, np.pi/2, 0.200, 0)
        ))

        # Joint 5
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotY),
            PyKDL.Frame().DH(1.082, -np.pi/2, 0, 0)
        ))

        # Joint 6
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotX),
            PyKDL.Frame().DH(0.100, np.pi/2, 0, 0)
        ))

    def forward_kinematics(self, joint_angles):
        """
        正运动学：关节角度 -> 末端位姿

        参数:
            joint_angles: 6个关节角度 [rad]

        返回:
            position: [x, y, z] (mm)
            orientation: 3x3旋转矩阵
        """
        if KDL_AVAILABLE and self.kdl_fk_solver:
            return self._kdl_forward(joint_angles)
        else:
            return self._geometric_forward(joint_angles)

    def _kdl_forward(self, joint_angles):
        """PyKDL正运动学"""
        jnt_array = PyKDL.JntArray(self.num_joints)
        for i, q in enumerate(joint_angles):
            jnt_array[i] = q

        frame = PyKDL.Frame()
        self.kdl_fk_solver.JntToCart(jnt_array, frame)

        # 提取位置 (转换为mm)
        position = [
            frame.p.x() * 1000,
            frame.p.y() * 1000,
            frame.p.z() * 1000
        ]

        # 提取旋转矩阵
        rot_matrix = np.identity(3)
        for i in range(3):
            for j in range(3):
                rot_matrix[i, j] = frame.M[i, j]

        return position, rot_matrix

    def _geometric_forward(self, joint_angles):
        """简化几何正运动学"""
        # 基于DH参数的前向变换
        # 简化实现，仅用于备用

        q1, q2, q3, q4, q5, q6 = joint_angles

        # 累积变换矩阵
        T = np.eye(4)

        # 应用每个关节的DH变换
        for i in range(6):
            d = self.dh_params['d'][i]
            a = self.dh_params['a'][i]
            alpha = self.dh_params['alpha'][i]
            theta = joint_angles[i]

            # DH变换矩阵
            T_i = np.array([
                [np.cos(theta), -np.sin(theta)*np.cos(alpha), np.sin(theta)*np.sin(alpha), a*np.cos(theta)],
                [np.sin(theta), np.cos(theta)*np.cos(alpha), -np.cos(theta)*np.sin(alpha), a*np.sin(theta)],
                [0, np.sin(alpha), np.cos(alpha), d],
                [0, 0, 0, 1]
            ])

            T = T @ T_i

        # 提取位置
        position = (T[:3, 3] * 1000).tolist()

        # 提取旋转矩阵
        rotation = T[:3, :3]

        return position, rotation

    def inverse_kinematics(self, pose_stamped, init_joints=None):
        """
        逆运动学：末端位姿 -> 关节角度

        参数:
            pose_stamped: geometry_msgs/PoseStamped
                position单位: mm (注意!)
                orientation: 四元数
            init_joints: 初始关节角度 (可选)

        返回:
            joint_angles: [6个关节角度, rad] 或 None (如果失败)
        """
        # 提取位置和姿态
        position = [
            pose_stamped.pose.position.x,
            pose_stamped.pose.position.y,
            pose_stamped.pose.position.z
        ]

        # 转换为米 (PyKDL使用米)
        position_m = [p / 1000.0 for p in position]

        # 提取四元数
        quat = [
            pose_stamped.pose.orientation.x,
            pose_stamped.pose.orientation.y,
            pose_stamped.pose.orientation.z,
            pose_stamped.pose.orientation.w
        ]

        if KDL_AVAILABLE and hasattr(self, 'kdl_ik_solver') and self.kdl_ik_solver:
            return self._kdl_inverse(position_m, quat, init_joints)
        else:
            return self._geometric_inverse(position, quat, init_joints)

    def _kdl_inverse(self, position_m, quat, init_joints):
        """PyKDL逆运动学"""
        # 创建目标帧
        target_frame = PyKDL.Frame()
        target_frame.p = PyKDL.Vector(position_m[0], position_m[1], position_m[2])

        # 四元数转旋转矩阵
        x, y, z, w = quat
        target_frame.M = PyKDL.Rotation.Quaternion(x, y, z, w)

        # 初始关节位置
        jnt_array = PyKDL.JntArray(self.num_joints)
        if init_joints is not None:
            for i, q in enumerate(init_joints):
                jnt_array[i] = q
        else:
            # 默认中间位置
            mid_joints = [0.0, 0.5, 0.5, 0.0, 0.5, 0.0]
            for i, q in enumerate(mid_joints):
                jnt_array[i] = q

        # 求解IK
        result = self.kdl_ik_solver.CartToJnt(jnt_array, target_frame)

        if result >= 0:
            # 成功
            joint_angles = [jnt_array[i] for i in range(self.num_joints)]

            # 检查关节限制
            for i, (q, (min_q, max_q)) in enumerate(zip(joint_angles, self.joint_limits)):
                if q < min_q or q > max_q:
                    rospy.logwarn(f"[MA2010] Joint {i} out of limits: {q:.3f} not in [{min_q:.3f}, {max_q:.3f}]")
                    # 钳位到限制
                    joint_angles[i] = np.clip(q, min_q, max_q)

            return joint_angles
        else:
            rospy.logwarn(f"[MA2010] IK failed with code {result}")
            return None

    def _geometric_inverse(self, position, quat, init_joints):
        """
        简化几何逆运动学 (备用方案)

        注意: 这是简化实现，仅提供基本功能
        """
        x, y, z = position

        # Joint 1: 基座旋转
        q1 = np.arctan2(y, x)

        # 简化计算: 假设其他关节固定值
        # 实际应使用完整的迭代求解

        q2 = -0.5  # 肩部
        q3 = 0.5   # 肘部
        q4 = 0.0   # 腕部1
        q5 = 0.5   # 腕部2
        q6 = 0.0   # 腕部3

        rospy.logwarn("[MA2010] Using simplified geometric IK (not accurate)")

        return [q1, q2, q3, q4, q5, q6]


def test_kinematics():
    """测试运动学"""
    print("=" * 60)
    print("MA2010 Kinematics Test")
    print("=" * 60)

    kin = MA2010Kinematics()

    # 测试关节角度 (零位)
    test_joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    print(f"\nTest joints: {test_joints}")

    # 正运动学
    pos, rot = kin.forward_kinematics(test_joints)
    print(f"Forward kinematics:")
    print(f"  Position: [{pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}] mm")
    print(f"  Rotation:\n{rot}")

    print(f"\nJoint limits:")
    for i, name in enumerate(kin.joint_names):
        min_q, max_q = kin.joint_limits[i]
        print(f"  {name}: [{min_q:.3f}, {max_q:.3f}] rad = [{np.degrees(min_q):.1f}, {np.degrees(max_q):.1f}] deg")

    print("\n" + "=" * 60)


if __name__ == "__main__":
    test_kinematics()
```

### 步骤4: 更新约束系统 (15分钟)

**文件**: `src/constraint_system.py`

在`RobotConstraints`类中添加MA2010配置：

```python
@dataclass
class MA2010Constraints(RobotConstraints):
    """MA2010机器人约束"""

    def __init__(self):
        # 工作空间 (基于DH参数和关节限制估算)
        workspace = WorkspaceBoundary(
            min_radius=0.5,    # 最小半径 500mm
            max_radius=2.0,    # 最大半径 2000mm
            min_height=-0.5,   # 最低点 -500mm
            max_height=2.5     # 最高点 2500mm
        )

        # 关节限制
        joint_limits = JointLimits(
            joint_1_min=-np.pi, joint_1_max=np.pi,
            joint_2_min=-1.833, joint_2_max=2.705,
            joint_3_min=-1.501, joint_3_max=2.793,
            joint_4_min=-2.618, joint_4_max=2.618,
            joint_5_min=-2.356, joint_5_max=1.571,
            joint_6_min=-3.665, joint_6_max=3.665
        )

        # 速度约束
        velocity = VelocityConstraints(
            max_linear_velocity=1.0,      # 1.0 m/s (工业机器人较快)
            max_angular_velocity=2.0      # 2.0 rad/s
        )

        # 姿态约束
        orientation = OrientationConstraint(
            max_tilt_angle=np.deg2rad(60)  # MA2010腕部灵活性高
        )

        super().__init__(workspace, joint_limits, velocity, orientation)


# 在create_custom_constraints中添加
def create_custom_constraints(robot_type: str) -> MultiAxisConstraints:
    if robot_type.upper() == "UR5":
        robot = UR5Constraints()
    elif robot_type.upper() == "MA2010":
        robot = MA2010Constraints()
    else:
        raise ValueError(f"Unknown robot type: {robot_type}")

    return MultiAxisConstraints(robot=robot)
```

### 步骤5: 更新路径跟随器 (10分钟)

**文件**: `src/waypoint_follower_ma2010.py`

```python
#!/usr/bin/env python3
"""
Waypoint Follower for MA2010 Robot
"""

import rospy
from std_msgs.msg import Header, String
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from visualization_msgs.msg import MarkerArray

import sys
from pathlib import Path
pkg_path = Path(__file__).parent
sys.path.insert(0, str(pkg_path))

from ma2010_kinematics import MA2010Kinematics


class MA2010WaypointFollower:
    """MA2010路径跟随器"""

    def __init__(self):
        rospy.init_node('ma2010_waypoint_follower', anonymous=True)

        # 参数
        self.execution_speed = rospy.get_param('~execution_speed', 0.1)
        self.base_frame = rospy.get_param('~base_frame', 'base_link')

        # 初始化运动学
        self.kin = MA2010Kinematics()

        # MA2010关节名称
        self.joint_names = [
            'joint_1_s',
            'joint_2_l',
            'joint_3_u',
            'joint_4_r',
            'joint_5_b',
            'joint_6_t'
        ]

        # 当前关节状态
        self.current_joint_state = [0.0] * 6
        self.waypoints = []
        self.is_executing = False

        # 发布者
        self.traj_pub = rospy.Publisher(
            '/joint_trajectory_controller/command',
            JointTrajectory,
            queue_size=10
        )
        self.status_pub = rospy.Publisher(
            '/follower/status',
            String,
            queue_size=10
        )

        # 订阅者
        self.joint_state_sub = rospy.Subscriber(
            '/joint_states',
            JointState,
            self.joint_state_callback
        )

        self.marker_sub = rospy.Subscriber(
            '/slicing/waypoints',
            MarkerArray,
            self.marker_callback
        )

        rospy.loginfo("[MA2010] Waypoint follower initialized")

    def joint_state_callback(self, msg):
        """更新当前关节状态"""
        for i, name in enumerate(self.joint_names):
            if name in msg.name:
                idx = msg.name.index(name)
                self.current_joint_state[i] = msg.position[idx]

    def marker_callback(self, msg):
        """接收路径点"""
        if self.is_executing:
            return

        self.waypoints = self.extract_waypoints(msg)

        if self.waypoints:
            rospy.loginfo(f"[MA2010] Received {len(self.waypoints)} waypoints")
            rospy.Timer(rospy.Duration(1.0), self.start_execution, oneshot=True)

    def extract_waypoints(self, marker_array):
        """提取waypoints"""
        waypoints = []
        for marker in marker_array.markers:
            if marker.type == marker.SPHERE and marker.ns == "waypoints":
                pose = PoseStamped()
                pose.header.frame_id = "base_link"
                pose.pose.position = marker.pose.position  # 保持米
                pose.pose.orientation = marker.pose.orientation
                waypoints.append(pose)
        return waypoints

    def start_execution(self, event=None):
        """开始执行"""
        if not self.waypoints:
            return

        self.is_executing = True
        self.execute_trajectory()

    def execute_trajectory(self):
        """执行轨迹"""
        trajectory = JointTrajectory()
        trajectory.header = Header()
        trajectory.header.stamp = rospy.Time.now()
        trajectory.joint_names = self.joint_names

        current_joints = self.current_joint_state.copy()

        for idx, waypoint in enumerate(self.waypoints):
            # IK求解
            joint_angles = self.kin.inverse_kinematics(waypoint, current_joints)

            if joint_angles is None:
                rospy.logwarn(f"[MA2010] IK failed at waypoint {idx}")
                continue

            current_joints = joint_angles

            # 创建轨迹点
            point = JointTrajectoryPoint()
            point.positions = joint_angles
            point.velocities = [0.0] * 6
            point.time_from_start = rospy.Duration((idx + 1) * self.execution_speed)

            trajectory.points.append(point)

            if idx % 10 == 0:
                rospy.loginfo(f"[MA2010] Processed {idx+1}/{len(self.waypoints)} waypoints")

        # 发布轨迹
        if len(trajectory.points) > 0:
            self.traj_pub.publish(trajectory)
            rospy.loginfo(f"[MA2010] Published trajectory with {len(trajectory.points)} points")

        self.is_executing = False

    def run(self):
        """主循环"""
        rospy.loginfo("[MA2010] Ready")
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()


if __name__ == '__main__':
    try:
        node = MA2010WaypointFollower()
        node.run()
    except rospy.ROSInterruptException:
        pass
```

### 步骤6: 创建Gazebo启动文件 (10分钟)

**文件**: `launch/ma2010_bringup.launch`

```xml
<?xml version="1.0"?>
<launch>
  <!-- Gazebo参数 -->
  <arg name="paused" default="false"/>
  <arg name="use_sim_time" default="true"/>
  <arg name="gui" default="true"/>
  <arg name="headless" default="false"/>
  <arg name="debug" default="false"/>

  <!-- 启动Gazebo -->
  <include file="$(find gazebo_ros)/launch/empty_world.launch">
    <arg name="world_name" value="$(find multi_axis_printing)/worlds/empty.world"/>
    <arg name="paused" value="$(arg paused)"/>
    <arg name="use_sim_time" value="$(arg use_sim_time)"/>
    <arg name="gui" value="$(arg gui)"/>
    <arg name="headless" value="$(arg headless)"/>
    <arg name="debug" value="$(arg debug)"/>
  </include>

  <!-- 加载MA2010机器人 -->
  <param name="robot_description"
         command="$(find xacro)/xacro $(find multi_axis_printing)/urdf/ma2010_standalone.urdf"/>

  <!-- 机器人状态发布器 -->
  <node name="joint_state_publisher" pkg="joint_state_publisher" type="joint_state_publisher">
    <param name="use_gui" value="false"/>
  </node>

  <!-- 机器人spawn -->
  <node name="spawn_ma2010" pkg="gazebo_ros" type="spawn_model"
        args="-urdf -model ma2010 -param robot_description"
        output="screen"/>

  <!-- 控制器 -->
  <rosparam file="$(find multi_axis_printing)/config/ma2010_controllers.yaml" command="load"/>
  <node name="controller_spawner" pkg="controller_manager" type="spawner"
        args="joint_state_controller joint_trajectory_controller --timeout 5.0"/>

</launch>
```

**文件**: `config/ma2010_controllers.yaml`

```yaml
joint_state_controller:
  type: joint_state_controller/JointStateController
  publish_rate: 50

joint_trajectory_controller:
  type: effort_controllers/JointTrajectoryController
  joints:
    - joint_1_s
    - joint_2_l
    - joint_3_u
    - joint_4_r
    - joint_5_b
    - joint_6_t
  constraints:
    goal_time: 0.6
    stopped_velocity_tolerance: 0.05
    joint_1_s:
      trajectory: 0.1
      goal: 0.1
    joint_2_l:
      trajectory: 0.1
      goal: 0.1
    joint_3_u:
      trajectory: 0.1
      goal: 0.1
    joint_4_r:
      trajectory: 0.1
      goal: 0.1
    joint_5_b:
      trajectory: 0.1
      goal: 0.1
    joint_6_t:
      trajectory: 0.1
      goal: 0.1
  gains:
    joint_1_s: {p: 1000.0, i: 0.0, d: 0.1}
    joint_2_l: {p: 1000.0, i: 0.0, d: 0.1}
    joint_3_u: {p: 1000.0, i: 0.0, d: 0.1}
    joint_4_r: {p: 500.0, i: 0.0, d: 0.1}
    joint_5_b: {p: 500.0, i: 0.0, d: 0.1}
    joint_6_t: {p: 200.0, i: 0.0, d: 0.1}
```

### 步骤7: 更新主演示脚本 (5分钟)

**文件**: `demo_ma2010.sh`

```bash
#!/bin/bash
# MA2010机器人演示脚本

# 颜色定义
GREEN='\033[0;32m'
NC='\033[0m'

echo "========================================"
echo "MA2010 六轴机器人3D打印演示"
echo "基于waan项目配置"
echo "========================================"

# 步骤1: 生成切片数据
echo -e "\n[1/5] 生成非平面切片数据..."
python3 -c "
import numpy as np
import sys
sys.path.insert(0, 'src')
from constraint_system import MultiAxisConstraints

# 使用MA2010约束
constraints = MultiAxisConstraints(robot_type='MA2010')

# 生成测试数据 (圆锥)
# ... (与原demo相同的切片代码)
"

# 步骤2: 约束检查
echo -e "\n[2/5] 检查MA2010约束..."
python3 src/constraint_checker.py /tmp/nonplanar_demo.csv

# 步骤3: 启动Gazebo
echo -e "\n[3/5] 启动Gazebo + MA2010..."
roslaunch multi_axis_printing ma2010_bringup.launch &
GAZEBO_PID=$!

# 等待Gazebo启动
echo "等待Gazebo启动..."
for i in {1..30}; do
    sleep 1
    echo -n "."
    if timeout 1 rostopic echo /joint_states >/dev/null 2>&1; then
        echo ""
        echo -e "${GREEN}✓ Gazebo启动完成${NC}"
        break
    fi
done

# 步骤4: 初始化MA2010
echo -e "\n[4/5] 初始化MA2010位置..."
python3 src/initialize_ma2010.py

sleep 2

# 步骤5: 启动路径跟随
echo -e "\n[5/5] 启动路径跟随器..."
rosrun multi_axis_printing csv_waypoint_publisher.py _csv_file:=/tmp/nonplanar_demo.csv &
PUBLISHER_PID=$!

sleep 2

rosrun multi_axis_printing waypoint_follower_ma2010.py &
FOLLOWER_PID=$!

echo ""
echo -e "${GREEN}✓ 所有节点已启动${NC}"
echo ""
echo "监控命令:"
echo "  rostopic echo /joint_states"
echo "  rostopic echo /follower/status"
echo ""
echo "按Ctrl+C退出"

# 等待
wait
```

---

## 四、文件结构总结

迁移后的目录结构：

```
~/workspace/Six-axis_robot_3D_printing/
├── urdf/
│   ├── MA_2010_A0/              # 从waan复制
│   │   └── meshes/
│   │       ├── visual/          # STL mesh文件
│   │       └── collision/
│   ├── ma2010_standalone.urdf   # 独立URDF
│   └── MA_2010_A0.urdf          # 原始URDF
├── src/
│   ├── ma2010_kinematics.py     # MA2010运动学
│   ├── waypoint_follower_ma2010.py  # MA2010路径跟随
│   ├── initialize_ma2010.py     # MA2010初始化
│   ├── constraint_system.py     # 已更新 (添加MA2010)
│   └── constraint_checker.py    # 无需修改
├── launch/
│   └── ma2010_bringup.launch    # Gazebo启动
├── config/
│   └── ma2010_controllers.yaml  # 控制器配置
├── demo_ma2010.sh               # MA2010演示脚本
└── MA2010_MIGRATION_GUIDE.md    # 本文档
```

---

## 五、测试验证

### 5.1 单元测试

```bash
# 测试运动学求解器
cd ~/workspace/Six-axis_robot_3D_printing
python3 src/ma2010_kinematics.py

# 预期输出:
# MA2010 Kinematics Test
# Test joints: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
# Forward kinematics:
#   Position: [XXX, XXX, XXX] mm
#   Rotation: ...
```

### 5.2 URDF验证

```bash
# 检查URDF语法
check_urdf urdf/ma2010_standalone.urdf

# 预期: "robot is OK"
```

### 5.3 Gazebo测试

```bash
# 启动Gazebo
roslaunch multi_axis_printing ma2010_bringup.launch

# 检查机器人是否正确显示
# 应该看到蓝色MA2010机器人
```

### 5.4 完整流程测试

```bash
# 运行完整演示
./demo_ma2010.sh
```

---

## 六、对比: UR5 vs MA2010

| 特性 | UR5 (当前) | MA2010 (迁移后) |
|------|-----------|----------------|
| **制造商** | Universal Robots | YASKAWA |
| **载重** | 5kg | 10kg |
| **工作半径** | 0.85m | ~2.0m |
| **关节1范围** | ±180° | ±180° |
| **关节2范围** | ±90° | -105° ~ 155° |
| **关节3范围** | ±180° | -86° ~ 160° |
| **关节4-6** | ±180° | ±150° / ±135° / ±210° |
| **DH参数** | UR5标准 | waan配置 |
| **URDF** | ros-noetic-ur-gazebo | waan项目 |
| **IK求解** | PyKDL (UR5) | PyKDL (MA2010) |
| **waan对齐** | ❌ | ✅ |

---

## 七、故障排查

### 问题1: URDF加载失败

**症状**: `Could not find mesh file`

**解决**:
```bash
# 检查mesh文件路径
ls -l ~/workspace/Six-axis_robot_3D_printing/urdf/MA_2010_A0/meshes/visual/

# 修改URDF中的路径
# 将: package://motoman_ma2010_support/meshes/...
# 改为: model://MA2010/meshes/...
```

### 问题2: IK求解失败

**症状**: `IK failed with code -1`

**原因**: 目标点超出工作空间

**解决**:
```bash
# 使用MA2010约束重新检查数据
python3 src/constraint_checker.py /tmp/nonplanar_demo.csv --robot MA2010
```

### 问题3: 控制器不工作

**症状**: 机器人在Gazebo中不动

**解决**:
```bash
# 检查控制器
rosrun rqt_controller_manager rqt_controller_manager

# 手动启动控制器
rosservice call /controller_manager/load_controller "name: 'joint_trajectory_controller'"
rosservice call /controller_manager/start_controller "name: 'joint_trajectory_controller'"
```

---

## 八、时间估算

| 步骤 | 预计时间 | 难度 |
|------|---------|------|
| 复制URDF/mesh | 5分钟 | 简单 |
| 创建独立URDF | 10分钟 | 中等 |
| 运动学求解器 | 30分钟 | 中等 |
| 更新约束系统 | 15分钟 | 简单 |
| 路径跟随器 | 10分钟 | 简单 |
| Gazebo启动文件 | 10分钟 | 中等 |
| 测试调试 | 1-2小时 | 中等 |
| **总计** | **2-3小时** | |

---

## 九、下一步

1. **执行迁移**: 按照本文档步骤1-7执行
2. **验证功能**: 运行完整测试流程
3. **对比测试**: 对比UR5和MA2010的打印效果
4. **文档更新**: 更新README和演示视频

---

## 十、参考资料

- **waan项目**: `~/workspace/waan/`
- **MA2010配置**: `~/workspace/waan/config/MA2010_A0_robot_default_config.yml`
- **ROS Industrial Motoman**: https://github.com/ros-industrial/motoman
- **PyKDL文档**: http://docs.ros.org/en/kinetic/api/orocos_kdl/html/

---

**文档版本**: v1.0
**创建日期**: 2026-03-08
**作者**: 基于waan项目MA2010配置
