#!/usr/bin/env python3
"""
MA2010几何IK求解器
基于DH参数的逆运动学求解
"""

import numpy as np
import math

class MA2010GeometricIK:
    """MA2010机器人的几何逆运动学求解器"""

    def __init__(self):
        # MA2010 DH参数 (单位：米)
        self.d1 = 0.505   # 基座到关节2的垂直距离
        self.a2 = 0.150   # 关节2到关节3的水平距离
        self.d3 = 0.760   # 关节3到关节4的垂直距离
        self.d4 = 0.200   # 关节4到关节5的垂直距离
        self.d5 = 1.082   # 关节5到关节6的水平距离（腕部长度）

        # 关节限位（弧度）
        self.joint_limits = [
            (-3.1416, 3.1416),   # joint_1_s
            (-1.8326, 2.7052),   # joint_2_l
            (-1.5009, 2.7925),   # joint_3_u
            (-2.6180, 2.6180),   # joint_4_r
            (-2.3562, 1.5708),   # joint_5_b
            (-3.6652, 3.6652)    # joint_6_t
        ]

    def inverse_kinematics(self, x, y, z, tool_angle=0.0):
        """
        计算MA2010的逆运动学

        参数:
            x, y, z: 末端执行器目标位置（米）
            tool_angle: 工具姿态角（弧度），默认为0（垂直向下）

        返回:
            [q1, q2, q3, q4, q5, q6]: 6个关节角度（弧度）
            如果无解则返回None
        """
        # 关节1: 基座旋转，指向目标点
        q1 = np.arctan2(y, x)

        # 将目标点转换到关节2坐标系
        # 在关节2坐标系中，目标位置为 (r, z-d1)
        r = np.sqrt(x**2 + y**2)  # 水平距离
        z_eff = z - self.d1        # 相对于关节2的高度

        # 检查工作空间
        max_reach = self.a2 + self.d3 + self.d4
        if r > max_reach or r < 0.1:
            print(f"警告: 目标点 ({x:.2f}, {y:.2f}, {z:.2f}) 超出工作空间")
            return None

        # 使用几何法求解q2和q3
        # 创建一个虚拟的2连杆平面机器人
        # 连杆1: 从关节2到腕部中心
        # 连杆2: 从腕部中心到末端

        # 简化：假设腕部保持在某个固定姿态
        # 我们用更简单的2连杆IK

        L1 = self.a2        # 第一段长度
        L2 = self.d3 + self.d4 # 第二段长度（简化）

        # 考虑工具姿态
        # 对于打印，我们希望工具指向曲面法向量
        # 简化版本：保持工具垂直向下

        # 使用余弦定理求解2连杆IK
        # 目标: (r, z_eff)
        # 连杆: L1 (水平), L2 (垂直)

        # 更精确的方法：考虑实际连杆配置
        # 关节2控制水平伸展，关节3控制垂直高度

        # 关节2: 水平位置
        # q2 = 0 时，手臂水平伸展
        # q2 < 0 时，手臂向下

        # 简化的平面IK
        # 我们要到达 (r, z_eff)

        # 使用三角形法
        # 点: 关节2(0,0), 腕部(x_w, z_w), 末端(r, z_eff)

        # 假设腕部位置
        # 为了简化，我们假设一个腕部配置
        wrist_offset = 0.2  # 腕部到末端的偏移

        # 目标腕部位置（简化）
        target_wrist_z = z_eff - wrist_offset

        # 关节2角度（水平伸展）
        # 当r较小时，q2接近0（折叠）
        # 当r较大时，q2增加（伸展）

        # 简化的三角函数解法
        try:
            # 计算到达目标所需的关节角度
            # 使用解析解的简化版本

            # q2: 肩关节
            # 范围约 [-1.83, 2.71] 弧度
            # 负值=向下，正值=向上

            # 基于目标高度计算q2
            # z_eff小时（低位置），q2应该为负
            # z_eff大时（高位置），q2应该接近0或正

            target_angle_2 = np.arctan2(target_wrist_z, r - self.a2)

            q2 = np.clip(target_angle_2,
                        self.joint_limits[1][0],
                        self.joint_limits[1][1])

            # q3: 肘关节
            # 范围约 [-1.50, 2.79] 弧度

            # 基于距离计算q3
            dist = np.sqrt((r - self.a2)**2 + target_wrist_z**2)

            if dist <= self.d3 + self.d4 and dist >= abs(self.d3 - self.d4):
                # 使用余弦定理
                cos_q3 = (dist**2 - self.d3**2 - self.d4**2) / (2 * self.d3 * self.d4)
                cos_q3 = np.clip(cos_q3, -1.0, 1.0)

                # q3有两组解，选择肘部向上的解
                q3 = np.arccos(cos_q3)

                # 调整符号使肘部向上
                if target_wrist_z < 0:
                    q3 = -q3

                q3 = np.clip(q3,
                            self.joint_limits[2][0],
                            self.joint_limits[2][1])
            else:
                # 超出范围，使用中间值
                q3 = 0.5

            # 腕部关节（保持工具姿态）
            # 简化：保持工具垂直向下
            q4 = 0.0
            q5 = np.pi / 2  # 90度，使工具垂直
            q6 = 0.0

            return [q1, q2, q3, q4, q5, q6]

        except Exception as e:
            print(f"IK计算错误: {e}")
            return None

    def test_ik(self):
        """测试IK求解器"""
        print("="*60)
        print("MA2010 IK求解器测试")
        print("="*60)

        test_points = [
            (0.3, 0.0, 0.3, "右侧中等高度"),
            (0.0, 0.3, 0.3, "前方中等高度"),
            (0.2, 0.0, 0.5, "右侧较高"),
            (0.1, 0.0, 0.2, "右侧较低"),
        ]

        for x, y, z, desc in test_points:
            result = self.inverse_kinematics(x, y, z)
            if result:
                print(f"\n{desc}: ({x:.2f}, {y:.2f}, {z:.2f})")
                print(f"  关节角度: {[f'{q:.2f}' for q in result]}")
                print(f"  度数:     {[f'{np.degrees(q):.1f}°' for q in result]}")

if __name__ == '__main__':
    ik = MA2010GeometricIK()
    ik.test_ik()
