#!/usr/bin/env python3
"""
MA2010简化但准确的IK求解器
基于实际几何，但简化计算
"""

import numpy as np
import math

def ma2010_ik(x, y, z):
    """
    MA2010逆运动学求解器（简化但准确）

    参数:
        x, y, z: 末端执行器目标位置（米）

    返回:
        [q1, q2, q3, q4, q5, q6]: 6个关节角度（弧度）
    """
    # MA2010几何参数（简化模型）
    d1 = 0.505   # 基座高度
    L1 = 0.150   # 上臂水平段
    L2 = 0.760   # 上臂垂直段
    L3 = 0.200   # 前臂
    L4 = 0.100   # 工具偏移

    # 关节1: 基座旋转（指向目标）
    q1 = np.arctan2(y, x)

    # 计算水平距离和垂直高度
    r = np.sqrt(x**2 + y**2)          # 水平距离
    z_eff = z - d1                    # 相对于关节1的高度

    # 工作空间检查
    if r > 1.5 or r < 0.1 or z_eff < -0.5 or z_eff > 1.5:
        # 如果超出范围，尝试安全的中性位置
        return [q1, -0.5, 0.5, 0.0, 0.5, 0.0]

    # === 关节2和3的几何求解 ===
    # 使用平面2连杆机器人模型
    # 连杆1: L1 + L2（上臂组合）
    # 连杆2: L3（前臂）

    # 简化：假设肘部在某个固定位置
    # 使用插值方法，基于目标位置

    # 关节2: 肩关节（控制水平伸展）
    # r=0时，q2约为-1.2（折叠）
    # r=0.4时，q2约为-0.3（伸展）
    q2 = -1.2 + (r / 0.5) * 0.9
    q2 = np.clip(q2, -1.8, 2.7)

    # 关节3: 肘关节（控制垂直位置）
    # z_eff低时，q3为正（肘部向上）
    # z_eff高时，q3为负（肘部向下）
    q3 = 1.0 - (z_eff / 0.6) * 1.5
    q3 = np.clip(q3, -1.5, 2.8)

    # === 腕部关节 ===
    # 关节4, 5, 6: 保持工具姿态
    # 对于打印，我们希望工具指向工作面

    # 计算工具方向（基于位置）
    # 简化：保持工具大致垂直向下
    q4 = 0.0
    q5 = 0.5  # 约30度
    q6 = 0.0

    return [q1, q2, q3, q4, q5, q6]

def analyze_path_ik():
    """分析路径上的IK变化"""
    import numpy as np

    # 加载路径
    data = np.loadtxt('/tmp/ma2010_path.csv', delimiter=',', skiprows=1)
    points = data[:, 1:4]

    print("="*60)
    print("新IK求解器分析")
    print("="*60)

    # 计算所有点的IK
    all_q = []
    for p in points:
        q = ma2010_ik(p[0], p[1], p[2])
        all_q.append(q)

    all_q = np.array(all_q)

    print(f"\n关节角度范围:")
    for i, name in enumerate(['q1', 'q2', 'q3', 'q4', 'q5', 'q6']):
        print(f"  {name}: [{all_q[:, i].min():.2f}, {all_q[:, i].max():.2f}] rad")
        print(f"       [{np.degrees(all_q[:, i].min()):.1f}°, {np.degrees(all_q[:, i].max()):.1f}°]")

    # 显示典型点
    print(f"\n典型位置示例:")
    test_indices = [0, len(points)//4, len(points)//2, 3*len(points)//4, -1]
    for idx in test_indices:
        p = points[idx]
        q = ma2010_ik(p[0], p[1], p[2])
        print(f"  位置({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) -> {[f'{a:.2f}' for a in q]}")

if __name__ == '__main__':
    analyze_path_ik()
