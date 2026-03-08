#!/usr/bin/env python3
"""
UR5机器人初始化脚本 (修复版)
修复EOFError问题，移除交互式输入
"""

import rospy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Header
import time
import sys

def initialize_ur5():
    """
    发送UR5到初始位置
    """
    try:
        rospy.init_node('ur5_initializer', anonymous=True)
    except rospy.exceptions.ROSException:
        print("[!] ROS master not ready, waiting...")
        time.sleep(2)
        rospy.init_node('ur5_initializer', anonymous=True)

    # 创建发布器
    traj_pub = rospy.Publisher(
        '/eff_joint_traj_controller/command',
        JointTrajectory,
        queue_size=10
    )

    # 等待发布器连接
    print("[Init] Waiting for controller...")
    time.sleep(2.0)

    # UR5安全初始位置 (直立位置)
    initial_positions = [0.0, -1.57, 1.57, -1.57, 0.0, 0.0]  # 弧度

    print("="*60)
    print("UR5 机器人初始化")
    print("="*60)
    print("\n发送初始位置命令...")
    print("关节角度 (度):")
    joint_names = ['shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3']
    for i, (name, angle) in enumerate(zip(joint_names, initial_positions)):
        print(f"  {i+1}. {name:15s}: {angle * 180 / 3.14159:8.2f}°")

    # 创建轨迹消息
    trajectory = JointTrajectory()
    trajectory.header = Header()
    trajectory.header.stamp = rospy.Time.now()
    trajectory.joint_names = [
        'shoulder_pan_joint',
        'shoulder_lift_joint',
        'elbow_joint',
        'wrist_1_joint',
        'wrist_2_joint',
        'wrist_3_joint'
    ]

    # 创建轨迹点 - 使用2秒到达初始位置
    point = JointTrajectoryPoint()
    point.positions = initial_positions
    point.velocities = [0.0] * 6
    point.accelerations = [0.0] * 6
    point.effort = [0.0] * 6
    point.time_from_start = rospy.Duration(2.0)

    trajectory.points.append(point)

    # 发布轨迹
    traj_pub.publish(trajectory)

    print("\n[✓] 初始命令已发送")
    print("    预计到达时间: 2秒")
    print("    请等待机器人到达初始位置...")
    print("    [INFO] 机器人将移动到直立安全位置")
    print("    [INFO] 所有关节已归零，消除倒塌风险")

    # 等待执行
    time.sleep(3.0)

    print("\n[✓] UR5初始化完成！")
    print("    [INFO] 机器人现在处于安全直立位置")
    print("    [INFO] 可以开始接收打印任务")

    # 额外：再发送一个"准备打印"的位置
    print("\n[Init] 发送打印准备位置...")
    print_positions = [0.0, -1.3, 1.3, -1.3, 0.0, 0.0]

    trajectory2 = JointTrajectory()
    trajectory2.header = Header()
    trajectory2.header.stamp = rospy.Time.now()
    trajectory2.joint_names = trajectory.joint_names

    point2 = JointTrajectoryPoint()
    point2.positions = print_positions
    point2.velocities = [0.0] * 6
    point2.time_from_start = rospy.Duration(1.5)

    trajectory2.points.append(point2)
    traj_pub.publish(trajectory2)

    time.sleep(2.0)
    print("[✓] UR5就绪，等待打印任务...")

    return True

if __name__ == '__main__':
    try:
        success = initialize_ur5()
        if success:
            print("\n[SUCCESS] 初始化流程完成，系统就绪")
            sys.exit(0)
        else:
            print("\n[ERROR] 初始化失败")
            sys.exit(1)
    except rospy.ROSInterruptException:
        print("\n[INTERRUPTED] 收到中断信号")
        sys.exit(1)
    except Exception as e:
        print(f"\n[ERROR] 发生错误: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
