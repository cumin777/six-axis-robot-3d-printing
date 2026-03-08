#!/usr/bin/env python3
"""
多轴3D打印路径规划约束条件系统
支持机械臂和转台的约束设置与验证
"""

import numpy as np
from typing import List, Tuple, Dict, Optional, Union
from dataclasses import dataclass, field
from enum import Enum


class ConstraintType(Enum):
    """约束类型枚举"""
    JOINT_LIMIT = "joint_limit"           # 关节限位
    WORKSPACE = "workspace"               # 工作空间
    VELOCITY = "velocity"                 # 速度约束
    ACCELERATION = "acceleration"         # 加速度约束
    ORIENTATION = "orientation"           # 姿态约束
    SINGULARITY = "singularity"           # 奇异点
    COLLISION = "collision"               # 碰撞检测
    TURNTABLE = "turntable"               # 转台约束


@dataclass
class JointLimit:
    """关节限位约束"""
    joint_name: str
    min_angle: float  # 弧度
    max_angle: float  # 弧度
    max_velocity: float = 2.0  # rad/s
    max_acceleration: float = 5.0  # rad/s²

    def check(self, angle: float) -> Tuple[bool, float]:
        """
        检查关节角度是否在限位内
        返回: (是否满足, 超出量)
        """
        if angle < self.min_angle:
            return False, self.min_angle - angle
        if angle > self.max_angle:
            return False, angle - self.max_angle
        return True, 0.0

    def clip(self, angle: float) -> float:
        """将角度裁剪到有效范围内"""
        return np.clip(angle, self.min_angle, self.max_angle)


@dataclass
class WorkspaceBoundary:
    """工作空间边界约束"""
    min_radius: float = 0.0  # 最小半径
    max_radius: float = 1.5  # 最大半径
    min_height: float = -0.5  # 最小高度
    max_height: float = 2.0   # 最大高度

    def check(self, position: np.ndarray) -> Tuple[bool, str]:
        """
        检查位置是否在工作空间内
        position: [x, y, z]
        """
        x, y, z = position
        radius = np.sqrt(x**2 + y**2)
        height = z

        violations = []
        if radius < self.min_radius:
            violations.append(f"半径过小: {radius:.3f} < {self.min_radius}")
        if radius > self.max_radius:
            violations.append(f"半径过大: {radius:.3f} > {self.max_radius}")
        if height < self.min_height:
            violations.append(f"高度过低: {height:.3f} < {self.min_height}")
        if height > self.max_height:
            violations.append(f"高度过高: {height:.3f} > {self.max_height}")

        if violations:
            return False, "; ".join(violations)
        return True, ""


@dataclass
class VelocityConstraint:
    """速度约束"""
    max_linear_velocity: float = 0.5  # m/s
    max_angular_velocity: float = 1.0  # rad/s

    def check_linear(self, velocity: np.ndarray) -> Tuple[bool, float]:
        """检查线速度"""
        speed = np.linalg.norm(velocity)
        return speed <= self.max_linear_velocity, speed


@dataclass
class OrientationConstraint:
    """姿态约束（用于打印头方向）"""
    max_tilt_angle: float = np.pi / 4  # 最大倾斜角度45度
    preferred_direction: np.ndarray = field(default_factory=lambda: np.array([0, 0, -1]))

    def check(self, normal: np.ndarray) -> Tuple[bool, float]:
        """
        检查法向量是否满足姿态约束
        normal: 单位法向量
        返回: (是否满足, 偏离角度)
        """
        # 计算法向量与首选方向的夹角
        dot_product = np.clip(np.dot(normal, self.preferred_direction), -1.0, 1.0)
        angle = np.arccos(abs(dot_product))

        return angle <= self.max_tilt_angle, angle


@dataclass
class SingularityConstraint:
    """奇异点约束"""
    min_condition_number: float = 0.01  # 最小条件数
    min_manipulability: float = 0.01    # 最小可操作度

    def check_manipulability(self, jacobian: np.ndarray) -> Tuple[bool, float]:
        """
        基于可操作度检查奇异点
        manipulability = sqrt(det(J*J^T))
        """
        try:
            manipulability = np.sqrt(np.linalg.det(jacobian @ jacobian.T))
            return manipulability > self.min_manipulability, manipulability
        except:
            return False, 0.0


@dataclass
class TurntableConstraint:
    """转台约束"""
    min_angle: float = -np.pi  # -180度
    max_angle: float = np.pi   # +180度
    max_velocity: float = 1.0  # rad/s
    preferred_range: Optional[Tuple[float, float]] = None

    def __post_init__(self):
        if self.preferred_range is None:
            # 默认首选范围：中心±90度
            self.preferred_range = (-np.pi/2, np.pi/2)

    def check(self, angle: float) -> Tuple[bool, float, bool]:
        """
        检查转台角度
        返回: (是否满足, 超出量, 是否在首选范围)
        """
        # 首先检查是否在硬限位内
        if angle < self.min_angle:
            return False, self.min_angle - angle, False
        if angle > self.max_angle:
            return False, angle - self.max_angle, False

        # 检查是否在首选范围内
        in_preferred = self.preferred_range[0] <= angle <= self.preferred_range[1]
        return True, 0.0, in_preferred


class RobotConstraints:
    """机器人约束集合"""

    def __init__(self, robot_type: str = "UR5"):
        self.robot_type = robot_type
        self.joint_limits: Dict[str, JointLimit] = {}
        self.workspace = WorkspaceBoundary()
        self.velocity = VelocityConstraint()
        self.orientation = OrientationConstraint()
        self.singularity = SingularityConstraint()

        # 根据机器人类型设置默认约束
        self._setup_default_constraints()

    def _setup_default_constraints(self):
        """设置默认约束（UR5、UR10或MA2010）"""
        if self.robot_type == "UR5":
            # UR5关节限位（弧度）
            self.joint_limits = {
                "shoulder_pan": JointLimit("shoulder_pan", -np.pi, np.pi),
                "shoulder_lift": JointLimit("shoulder_lift", -np.pi/2, np.pi/2),
                "elbow": JointLimit("elbow", -np.pi, np.pi),
                "wrist_1": JointLimit("wrist_1", -np.pi, np.pi),
                "wrist_2": JointLimit("wrist_2", -np.pi, np.pi),
                "wrist_3": JointLimit("wrist_3", -np.pi, np.pi),
            }

            # 工作空间（UR5 reach = 0.85m）
            self.workspace = WorkspaceBoundary(
                min_radius=0.1,
                max_radius=0.85,
                min_height=-0.2,
                max_height=1.2
            )
        elif self.robot_type == "UR10":
            # UR10参数
            self.joint_limits = {
                "shoulder_pan": JointLimit("shoulder_pan", -np.pi, np.pi),
                "shoulder_lift": JointLimit("shoulder_lift", -np.pi/2, np.pi/2),
                "elbow": JointLimit("elbow", -np.pi, np.pi),
                "wrist_1": JointLimit("wrist_1", -np.pi, np.pi),
                "wrist_2": JointLimit("wrist_2", -np.pi, np.pi),
                "wrist_3": JointLimit("wrist_3", -np.pi, np.pi),
            }
            self.workspace = WorkspaceBoundary(
                min_radius=0.15,
                max_radius=1.3,
                min_height=-0.3,
                max_height=2.0
            )
        elif self.robot_type == "MA2010":
            # MA2010关节限位（从waan配置提取，弧度）
            self.joint_limits = {
                "joint_1_s": JointLimit("joint_1_s", -3.1416, 3.1416),      # [-180°, 180°]
                "joint_2_l": JointLimit("joint_2_l", -1.8326, 2.7052),      # [-105°, 155°]
                "joint_3_u": JointLimit("joint_3_u", -1.5009, 2.7925),      # [-86°, 160°]
                "joint_4_r": JointLimit("joint_4_r", -2.6180, 2.6180),      # [-150°, 150°]
                "joint_5_b": JointLimit("joint_5_b", -2.3562, 1.5708),      # [-135°, 90°]
                "joint_6_t": JointLimit("joint_6_t", -3.6652, 3.6652),      # [-210°, 210°]
            }

            # 工作空间（MA2010 reach ~2.0m）
            self.workspace = WorkspaceBoundary(
                min_radius=0.5,    # 最小半径 500mm
                max_radius=2.0,    # 最大半径 2000mm
                min_height=-0.5,   # 最低点 -500mm
                max_height=2.5     # 最高点 2500mm
            )

            # MA2010速度约束（工业机器人，比UR5快）
            self.velocity = VelocityConstraint(
                max_linear_velocity=1.0,      # 1.0 m/s
                max_angular_velocity=2.0      # 2.0 rad/s
            )

            # MA2010姿态约束（腕部灵活性高）
            self.orientation = OrientationConstraint(
                max_tilt_angle=np.deg2rad(60)  # 60度
            )

    def check_joint_angles(self, joint_angles: Dict[str, float]) -> Tuple[bool, Dict[str, str]]:
        """
        检查所有关节角度
        joint_angles: {joint_name: angle}
        返回: (全部满足, 违规信息字典)
        """
        all_ok = True
        violations = {}

        for joint_name, angle in joint_angles.items():
            if joint_name in self.joint_limits:
                ok, excess = self.joint_limits[joint_name].check(angle)
                if not ok:
                    all_ok = False
                    violations[joint_name] = f"超出限位 {excess*180/np.pi:.1f}°"

        return all_ok, violations

    def check_workspace(self, position: np.ndarray) -> Tuple[bool, str]:
        """检查位置是否在工作空间内"""
        return self.workspace.check(position)


class MultiAxisConstraints:
    """多轴系统约束（机械臂+转台）"""

    def __init__(self, robot_type: str = "UR5", turntable_type: str = "default"):
        self.robot = RobotConstraints(robot_type)
        self.turntable = TurntableConstraint()

    def check_all(self,
                  joint_angles: Dict[str, float],
                  end_effector_pos: np.ndarray,
                  turntable_angle: float,
                  end_effector_normal: Optional[np.ndarray] = None) -> Dict[str, any]:
        """
        检查所有约束条件

        参数:
            joint_angles: 机器人关节角度 {name: angle}
            end_effector_pos: 末端执行器位置 [x, y, z]
            turntable_angle: 转台角度
            end_effector_normal: 末端法向量（可选）

        返回:
            {
                "all_satisfied": bool,
                "violations": {constraint_type: message},
                "warnings": {constraint_type: message}
            }
        """
        result = {
            "all_satisfied": True,
            "violations": {},
            "warnings": {}
        }

        # 1. 检查机器人关节限位
        joint_ok, joint_violations = self.robot.check_joint_angles(joint_angles)
        if not joint_ok:
            result["all_satisfied"] = False
            result["violations"]["joint_limits"] = joint_violations

        # 2. 检查工作空间
        workspace_ok, workspace_msg = self.robot.check_workspace(end_effector_pos)
        if not workspace_ok:
            result["all_satisfied"] = False
            result["violations"]["workspace"] = workspace_msg

        # 3. 检查转台
        turntable_ok, excess, in_preferred = self.turntable.check(turntable_angle)
        if not turntable_ok:
            result["all_satisfied"] = False
            result["violations"]["turntable"] = f"超出限位 {excess*180/np.pi:.1f}°"
        elif not in_preferred:
            result["warnings"]["turntable"] = f"不在首选范围"

        # 4. 检查姿态（如果提供了法向量）
        if end_effector_normal is not None:
            orientation_ok, angle = self.robot.orientation.check(end_effector_normal)
            if not orientation_ok:
                result["all_satisfied"] = False
                result["violations"]["orientation"] = f"倾斜角过大 {angle*180/np.pi:.1f}°"

        return result

    def get_summary(self) -> str:
        """获取约束条件摘要"""
        summary = f"""
=== 多轴系统约束条件摘要 ===

机器人类型: {self.robot.robot_type}

关节限位:
"""
        for name, limit in self.robot.joint_limits.items():
            summary += f"  {name}: [{limit.min_angle*180/np.pi:.1f}°, {limit.max_angle*180/np.pi:.1f}°]\n"

        summary += f"\n工作空间:\n"
        summary += f"  半径: [{self.robot.workspace.min_radius:.2f}, {self.robot.workspace.max_radius:.2f}] m\n"
        summary += f"  高度: [{self.robot.workspace.min_height:.2f}, {self.robot.workspace.max_height:.2f}] m\n"

        summary += f"\n速度约束:\n"
        summary += f"  最大线速度: {self.robot.velocity.max_linear_velocity} m/s\n"
        summary += f"  最大角速度: {self.robot.velocity.max_angular_velocity} rad/s\n"

        summary += f"\n转台约束:\n"
        summary += f"  角度范围: [{self.turntable.min_angle*180/np.pi:.1f}°, {self.turntable.max_angle*180/np.pi:.1f}°]\n"
        summary += f"  最大速度: {self.turntable.max_velocity} rad/s\n"

        summary += f"\n姿态约束:\n"
        summary += f"  最大倾斜角: {self.robot.orientation.max_tilt_angle*180/np.pi:.1f}°\n"

        return summary


def create_custom_constraints(
    joint_limits: Optional[Dict[str, Tuple[float, float]]] = None,
    workspace: Optional[Dict[str, float]] = None,
    turntable_range: Optional[Tuple[float, float]] = None,
) -> MultiAxisConstraints:
    """
    创建自定义约束条件

    参数:
        joint_limits: {joint_name: (min_angle, max_angle)} 单位: 度
        workspace: {min_radius, max_radius, min_height, max_height} 单位: 米
        turntable_range: (min_angle, max_angle) 单位: 度

    返回:
        MultiAxisConstraints对象
    """
    constraints = MultiAxisConstraints()

    # 自定义关节限位
    if joint_limits:
        for name, (min_deg, max_deg) in joint_limits.items():
            constraints.robot.joint_limits[name] = JointLimit(
                name,
                np.radians(min_deg),
                np.radians(max_deg)
            )

    # 自定义工作空间
    if workspace:
        constraints.robot.workspace = WorkspaceBoundary(
            min_radius=workspace.get("min_radius", 0.0),
            max_radius=workspace.get("max_radius", 1.5),
            min_height=workspace.get("min_height", -0.5),
            max_height=workspace.get("max_height", 2.0)
        )

    # 自定义转台范围
    if turntable_range:
        min_deg, max_deg = turntable_range
        constraints.turntable.min_angle = np.radians(min_deg)
        constraints.turntable.max_angle = np.radians(max_deg)

    return constraints


# ==================== 使用示例 ====================

def example_ur5_constraints():
    """UR5约束示例"""
    print("="*60)
    print("UR5机器人约束条件示例")
    print("="*60)

    # 创建默认UR5约束
    constraints = MultiAxisConstraints(robot_type="UR5")
    print(constraints.get_summary())

    # 测试约束检查
    print("\n--- 约束检查测试 ---\n")

    # 测试1: 正常情况
    joint_angles = {
        "shoulder_pan": 0.0,
        "shoulder_lift": 0.0,
        "elbow": 0.0,
        "wrist_1": 0.0,
        "wrist_2": 0.0,
        "wrist_3": 0.0
    }
    end_effector_pos = np.array([0.5, 0.0, 0.3])
    turntable_angle = 0.0
    normal = np.array([0, 0, -1])

    result = constraints.check_all(joint_angles, end_effector_pos, turntable_angle, normal)
    print("测试1 - 正常情况:")
    print(f"  全部满足: {result['all_satisfied']}")

    # 测试2: 关节超限
    joint_angles["shoulder_pan"] = np.radians(200)  # 超出180度
    result = constraints.check_all(joint_angles, end_effector_pos, turntable_angle, normal)
    print("\n测试2 - 关节超限:")
    print(f"  全部满足: {result['all_satisfied']}")
    print(f"  违规: {result['violations']}")

    # 测试3: 超出工作空间
    joint_angles["shoulder_pan"] = 0.0  # 恢复正常
    end_effector_pos = np.array([1.5, 0.0, 0.3])  # 超出0.85m
    result = constraints.check_all(joint_angles, end_effector_pos, turntable_angle, normal)
    print("\n测试3 - 超出工作空间:")
    print(f"  全部满足: {result['all_satisfied']}")
    print(f"  违规: {result['violations']}")


def example_custom_constraints():
    """自定义约束示例"""
    print("\n" + "="*60)
    print("自定义约束条件示例")
    print("="*60)

    # 创建自定义约束
    constraints = create_custom_constraints(
        joint_limits={
            "joint_1": (-180, 180),  # 度
            "joint_2": (-90, 90),
            "joint_3": (-180, 180),
        },
        workspace={
            "min_radius": 0.2,  # 米
            "max_radius": 1.2,
            "min_height": 0.0,
            "max_height": 1.5
        },
        turntable_range=(-120, 120)  # 度
    )

    print(constraints.get_summary())


if __name__ == "__main__":
    example_ur5_constraints()
    example_custom_constraints()
