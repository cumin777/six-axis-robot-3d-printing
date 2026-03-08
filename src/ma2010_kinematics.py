#!/usr/bin/env python3
"""
MA2010 Kinematics Solver
基于waan项目DH参数的逆运动学求解

DH参数 (从waan配置提取):
  H (轴方向)           P (位置, mm)      关节
  [0, 0, 1]          [0, 0, 0]        joint_1_s  (基座旋转)
  [0, 1, 0]          [150, 0, 0]      joint_2_l  (肩部)
  [0, -1, 0]         [0, 0, 760]      joint_3_u  (肘部)
  [-1, 0, 0]         [0, 0, 200]      joint_4_r  (腕部1)
  [0, -1, 0]         [1082, 0, 0]     joint_5_b  (腕部2)
  [-1, 0, 0]         [100, 0, 0]      joint_6_t  (腕部3)

参考: ~/workspace/waan/config/MA2010_A0_robot_default_config.yml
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

        # 关节限制 (rad) - 从waan配置
        self.joint_limits = [
            (-3.1416, 3.1416),   # joint_1_s: [-180°, 180°]
            (-1.8326, 2.7052),   # joint_2_l: [-105°, 155°]
            (-1.5009, 2.7925),   # joint_3_u: [-86°, 160°]
            (-2.6180, 2.6180),   # joint_4_r: [-150°, 150°]
            (-2.3562, 1.5708),   # joint_5_b: [-135°, 90°]
            (-3.6652, 3.6652)    # joint_6_t: [-210°, 210°]
        ]

        # DH参数 (从waan配置，单位转换为米)
        self.dh_params = {
            'a': [0.0, 0.150, 0.0, 0.0, 1.082, 0.0],      # 米
            'd': [0.505, 0.0, 0.760, 0.200, 0.0, 0.100],   # 米
            'alpha': [0, np.pi/2, -np.pi/2, np.pi/2, -np.pi/2, np.pi]
        }

        # 初始化PyKDL求解器
        self.kdl_ik_solver = None
        self.kdl_fk_solver = None
        if KDL_AVAILABLE:
            self._init_kdl_solver()

    def _init_kdl_solver(self):
        """初始化PyKDL求解器"""
        try:
            # 查找URDF文件
            urdf_paths = [
                Path(__file__).parent.parent / "urdf" / "ma2010_standalone.urdf",
                Path(__file__).parent.parent / "urdf" / "MA_2010_A0.urdf",
            ]

            urdf_path = None
            for path in urdf_paths:
                if path.exists():
                    urdf_path = path
                    break

            if urdf_path is None:
                rospy.logwarn(f"[MA2010] URDF not found, using geometric IK")
                return

            # 解析URDF
            self.robot_urdf = URDF.from_xml_file(str(urdf_path))

            # 创建KDL链
            self.kdl_chain = PyKDL.Chain()
            self._build_kdl_chain()

            # 创建IK求解器 (LMA算法，适合冗余和复杂机械臂)
            self.kdl_ik_solver = PyKDL.ChainIkSolverPos_LMA(self.kdl_chain)

            # 创建FK求解器
            self.kdl_fk_solver = PyKDL.ChainFkSolverPos_recursive(self.kdl_chain)

            rospy.loginfo("[MA2010] PyKDL solver initialized successfully")

        except Exception as e:
            rospy.logerr(f"[MA2010] Failed to init KDL solver: {e}")
            rospy.logwarn("[MA2010] Falling back to geometric IK")

    def _build_kdl_chain(self):
        """从DH参数构建KDL链"""
        # 根据MA2010的DH参数构建KDL segments

        # Joint 1 (S-axis): base rotation, Z轴旋转
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotZ),
            PyKDL.Frame(PyKDL.Rotation(), PyKDL.Vector(0, 0, 0.505))
        ))

        # Joint 2 (L-axis): shoulder, Y轴旋转
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotY),
            PyKDL.Frame(PyKDL.Rotation(), PyKDL.Vector(0.150, 0, 0))
        ))

        # Joint 3 (U-axis): elbow, Y轴旋转 (负方向)
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotY),
            PyKDL.Frame(PyKDL.Rotation(), PyKDL.Vector(0, 0, 0.760))
        ))

        # Joint 4 (R-axis): wrist 1, X轴旋转 (负方向)
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotX),
            PyKDL.Frame(PyKDL.Rotation(), PyKDL.Vector(0, 0, 0.200))
        ))

        # Joint 5 (B-axis): wrist 2, Y轴旋转 (负方向)
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotY),
            PyKDL.Frame(PyKDL.Rotation(), PyKDL.Vector(1.082, 0, 0))
        ))

        # Joint 6 (T-axis): wrist 3, X轴旋转 (负方向)
        self.kdl_chain.addSegment(PyKDL.Segment(
            PyKDL.Joint(PyKDL.Joint.RotX),
            PyKDL.Frame(PyKDL.Rotation(), PyKDL.Vector(0.100, 0, 0))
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
        result = self.kdl_fk_solver.JntToCart(jnt_array, frame)

        if result < 0:
            rospy.logerr(f"[MA2010] FK failed: {result}")
            return None, None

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
        """
        简化几何正运动学
        基于DH参数的前向变换
        """
        q1, q2, q3, q4, q5, q6 = joint_angles

        # DH参数
        a = self.dh_params['a']
        d = self.dh_params['d']
        alpha = self.dh_params['alpha']

        # 累积变换矩阵
        T = np.eye(4)

        # 应用每个关节的DH变换
        # 标准DH变换矩阵
        # T = RotZ(q) * TransZ(d) * TransX(a) * RotX(alpha)
        for i in range(6):
            theta = joint_angles[i]

            c_th = np.cos(theta)
            s_th = np.sin(theta)
            c_al = np.cos(alpha[i])
            s_al = np.sin(alpha[i])

            T_i = np.array([
                [c_th, -s_th * c_al, s_th * s_al, a[i] * c_th],
                [s_th, c_th * c_al, -c_th * s_al, a[i] * s_th],
                [0, s_al, c_al, d[i]],
                [0, 0, 0, 1]
            ])

            T = T @ T_i

        # 提取位置 (mm)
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
        # 提取位置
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

        if KDL_AVAILABLE and self.kdl_ik_solver:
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
            # 默认中间位置 (接近waan的初始位置)
            mid_joints = [0.0, -0.5, 0.5, 0.0, 0.5, 0.0]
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
                    rospy.logwarn(f"[MA2010] Joint {i} ({self.joint_names[i]}) "
                                f"out of limits: {np.degrees(q):.1f}° not in "
                                f"[{np.degrees(min_q):.1f}°, {np.degrees(max_q):.1f}°]")
                    # 钳位到限制
                    joint_angles[i] = np.clip(q, min_q, max_q)

            return joint_angles
        else:
            rospy.logwarn(f"[MA2010] IK failed with code {result} "
                         f"(target pos: [{position_m[0]:.3f}, {position_m[1]:.3f}, {position_m[2]:.3f}] m)")
            return None

    def _geometric_inverse(self, position, quat, init_joints):
        """
        简化几何逆运动学 (备用方案)

        注意: 这是简化实现，仅提供基本功能
        """
        x, y, z = position

        # Joint 1: 基座旋转 (指向目标)
        q1 = np.arctan2(y, x)

        # 计算到目标的水平距离
        r = np.sqrt(x**2 + y**2)

        # 简化计算: 假设目标在工作空间内
        # 实际应使用完整的迭代求解或解析解
        q2 = -0.5  # 肩部
        q3 = 0.5   # 肘部
        q4 = 0.0   # 腕部1
        q5 = 0.5   # 腕部2
        q6 = 0.0   # 腕部3

        rospy.logwarn("[MA2010] Using simplified geometric IK (not accurate)")
        rospy.logwarn("[MA2010] Install PyKDL for accurate IK: "
                     "pip3 install PyKDL urdf_parser_py")

        return [q1, q2, q3, q4, q5, q6]


def test_kinematics():
    """测试运动学"""
    print("=" * 60)
    print("MA2010 Kinematics Test")
    print("=" * 60)

    kin = MA2010Kinematics()

    # 测试关节角度 (零位)
    test_joints = [0.0, -0.5, 0.5, 0.0, 0.5, 0.0]

    print(f"\nTest joints (rad): {test_joints}")
    print(f"Test joints (deg): {[np.degrees(q) for q in test_joints]}")

    # 正运动学
    pos, rot = kin.forward_kinematics(test_joints)
    if pos is not None:
        print(f"\nForward kinematics:")
        print(f"  Position: [{pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}] mm")
        print(f"  Rotation matrix:\n{rot}")

    print(f"\nJoint limits:")
    for i, name in enumerate(kin.joint_names):
        min_q, max_q = kin.joint_limits[i]
        print(f"  {name:12s}: [{min_q:8.4f}, {max_q:8.4f}] rad "
              f"= [{np.degrees(min_q):7.1f}°, {np.degrees(max_q):7.1f}°]")

    print(f"\nDH parameters:")
    print(f"  a (m)   : {kin.dh_params['a']}")
    print(f"  d (m)   : {kin.dh_params['d']}")
    print(f"  alpha   : {[np.degrees(a) for a in kin.dh_params['alpha']]}°")

    print("\n" + "=" * 60)


if __name__ == "__main__":
    test_kinematics()
