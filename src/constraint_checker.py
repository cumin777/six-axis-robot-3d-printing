#!/usr/bin/env python3
"""
约束条件检查器 - 集成版本
用于多轴3D打印路径规划
"""

import numpy as np
import sys
import os

# 颜色定义
GREEN = '\033[0;32m'
RED = '\033[0;31m'
YELLOW = '\033[1;33m'
NC = '\033[0m'

# 添加当前包路径
sys.path.insert(0, os.path.join(os.path.dirname(__file__)))
from constraint_system import MultiAxisConstraints, create_custom_constraints

class ConstraintChecker:
    """约束检查器"""

    def __init__(self, robot_type="UR5"):
        self.constraints = MultiAxisConstraints(robot_type=robot_type)
        self.robot_type = robot_type

    def print_constraints_summary(self):
        """打印约束摘要"""
        print(f"\n{self.robot_type} 机器人约束:")
        print("=" * 60)

        ws = self.constraints.robot.workspace
        print(f"工作空间:")
        print(f"  半径: [{ws.min_radius:.3f}, {ws.max_radius:.3f}] m")
        print(f"  高度: [{ws.min_height:.3f}, {ws.max_height:.3f}] m")

        print(f"\n速度约束:")
        print(f"  最大线速度: {self.constraints.robot.velocity.max_linear_velocity} m/s")
        print(f"  最大角速度: {self.constraints.robot.velocity.max_angular_velocity} rad/s")

        print(f"\n姿态约束:")
        print(f"  最大倾斜角: {self.constraints.robot.orientation.max_tilt_angle*180/np.pi:.1f}°")

        print(f"\n转台约束:")
        tt = self.constraints.turntable
        print(f"  角度范围: [{tt.min_angle*180/np.pi:.1f}°, {tt.max_angle*180/np.pi:.1f}°]")

        return ws.min_radius, ws.max_radius

    def check_layer_data(self, layer_data, verbose=True):
        """
        检查切片数据约束

        参数:
            layer_data: Nx6数组 [x,y,z,nx,ny,nz]
        """
        if verbose:
            print(f"\n约束检查:")
            print("-" * 60)

        points = layer_data[:, :3]
        normals = layer_data[:, 3:6]

        # 计算统计
        radii = np.sqrt(points[:, 0]**2 + points[:, 1]**2)
        heights = points[:, 2]

        ws = self.constraints.robot.workspace

        # 检查工作空间
        r_ok = (ws.min_radius <= radii.min()) and (radii.max() <= ws.max_radius)
        z_ok = (ws.min_height <= heights.min()) and (heights.max() <= ws.max_height)

        # 检查姿态
        orientation_ok = True
        orientation_violations = 0
        for normal in normals:
            ok, angle = self.constraints.robot.orientation.check(normal)
            if not ok:
                orientation_ok = False
                orientation_violations += 1

        # 汇总结果
        all_ok = r_ok and z_ok and orientation_ok

        if verbose:
            print(f"  工作空间半径: {radii.min():.3f} ~ {radii.max():.3f} m")
            print(f"  工作空间高度: {heights.min():.3f} ~ {heights.max():.3f} m")
            print(f"  满足半径约束: {'✓ 是' if r_ok else '✗ 否'}")
            print(f"  满足高度约束: {'✓ 是' if z_ok else '✗ 否'}")
            print(f"  满足姿态约束: {'✓ 是' if orientation_ok else '✗ 否 (' + str(orientation_violations) + '个违规)'}")
            print(f"\n  总体评估: {'✓ 所有约束满足' if all_ok else '✗ 存在违规'}")

        return {
            "all_ok": all_ok,
            "r_ok": r_ok,
            "z_ok": z_ok,
            "orientation_ok": orientation_ok,
            "violations": orientation_violations if not orientation_ok else 0
        }

    def detect_and_fix_data(self, layer_data, verbose=True):
        """自动检测并修复数据问题"""
        if verbose:
            print(f"\n数据修复:")
            print("-" * 60)

        points = layer_data[:, :3]
        normals = layer_data[:, 3:6]

        # 检测单位
        max_radius = np.sqrt(points[:, 0]**2 + points[:, 1]**2).max()

        if max_radius > 10:
            # 单位是mm，需要转换
            if verbose:
                print(f"  检测到单位: 毫米 (mm)")
                print(f"  自动转换: mm → m (÷1000)")
            points = points / 1000.0
        else:
            if verbose:
                print(f"  检测到单位: 米 (m)")

        # 重新计算半径
        radii = np.sqrt(points[:, 0]**2 + points[:, 1]**2)
        ws = self.constraints.robot.workspace

        # 检查尺寸
        if radii.max() < ws.min_radius:
            # 太小，需要放大
            scale_factor = (ws.min_radius + ws.max_radius) / 2 / radii.max()
            if verbose:
                print(f"  检测到问题: 模型太小 (半径{radii.max():.3f}m < {ws.min_radius:.3f}m)")
                print(f"  自动缩放: ×{scale_factor:.2f}")
            points = points * scale_factor
        elif radii.max() > ws.max_radius:
            # 太大，需要缩小
            scale_factor = ws.max_radius * 0.9 / radii.max()
            if verbose:
                print(f"  检测到问题: 模型太大 (半径{radii.max():.3f}m > {ws.max_radius:.3f}m)")
                print(f"  自动缩放: ×{scale_factor:.2f}")
            points = points * scale_factor
        else:
            if verbose:
                print(f"  尺寸合适，无需调整")

        # 重新组合
        fixed_data = np.column_stack([points, normals])

        if verbose:
            new_radii = np.sqrt(fixed_data[:, 0]**2 + fixed_data[:, 1]**2)
            print(f"\n修复后:")
            print(f"  半径: {new_radii.min():.3f} ~ {new_radii.max():.3f} m")

            ws = self.constraints.robot.workspace
            ok = (ws.min_radius <= new_radii.min()) and (new_radii.max() <= ws.max_radius)
            print(f"  满足约束: {'✓ 是' if ok else '✗ 否'}")

        return fixed_data

def main():
    """主函数"""
    import sys

    # 从命令行获取CSV文件
    if len(sys.argv) < 2:
        print("用法: python3 constraint_checker.py <csv_file>")
        print("示例: python3 constraint_checker.py /tmp/nonplanar_demo.csv")
        return

    csv_file = sys.argv[1]

    if not os.path.exists(csv_file):
        print(f"错误: 文件不存在 - {csv_file}")
        return

    print("="*70)
    print("约束条件检查报告")
    print("="*70)
    print(f"数据文件: {csv_file}")

    # 加载数据
    try:
        data = np.loadtxt(csv_file, delimiter=',', skiprows=1)
        print(f"数据加载成功: {len(data)} 个点")
    except Exception as e:
        print(f"错误: 无法加载文件 - {e}")
        return

    # CSV格式: [layer, x, y, z, nx, ny, nz]
    # 约束检查器期望: [x, y, z, nx, ny, nz]
    # 跳过第0列(layer)，取后6列
    data_for_check = data[:, 1:]

    # 创建检查器
    checker = ConstraintChecker(robot_type="UR5")

    # 打印约束摘要
    checker.print_constraints_summary()

    # 修复数据（如果需要）
    fixed_data = checker.detect_and_fix_data(data_for_check, verbose=True)

    # 检查修复后的数据
    result = checker.check_layer_data(fixed_data, verbose=True)

    # 保存结果
    if result["all_ok"]:
        print(f"\n{GREEN}✓ 数据满足所有约束，可用于路径规划{NC}")

        # 保存修复后的数据
        output_file = csv_file.replace('.csv', '_fixed.csv')
        np.savetxt(output_file, fixed_data, delimiter=',',
                  header='x,y,z,nx,ny,nz', comments='')
        print(f"修复后的数据已保存: {output_file}")
    else:
        print(f"\n{RED}✗ 数据仍存在违规，需要调整模型或机器人配置{NC}")

    print("\n" + "="*70)

if __name__ == "__main__":
    main()
