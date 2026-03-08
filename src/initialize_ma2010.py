#!/usr/bin/env python3
"""
Initialize MA2010 Robot to Safe Position
基于waan项目的初始位置配置

初始位置 (从waan推断):
  joint_1_s:    0.0 rad (0°)
  joint_2_l:   -0.5 rad (-29°) - 肩部下沉
  joint_3_u:    0.5 rad (29°)  - 肘部抬起
  joint_4_r:    0.0 rad (0°)
  joint_5_b:    0.5 rad (29°)
  joint_6_t:    0.0 rad (0°)

这个位置让机器人手臂处于"准备打印"的姿态:
- 手臂向前延伸
- 肘部和腕部处于舒适角度
- 末端朝向下方 (适合打印)
"""

import rospy
import time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Header


class MA2010Initializer:
    def __init__(self):
        rospy.init_node('initialize_ma2010', anonymous=True)

        # MA2010关节名称
        self.joint_names = [
            'joint_1_s',   # 基座旋转
            'joint_2_l',   # 肩部
            'joint_3_u',   # 肘部
            'joint_4_r',   # 腕部1
            'joint_5_b',   # 腕部2
            'joint_6_t'    # 腕部3
        ]

        # 初始位置 (rad) - 接近waan的配置
        self.initial_position = [0.0, -0.5, 0.5, 0.0, 0.5, 0.0]

        # 发布者
        self.traj_pub = rospy.Publisher(
            '/joint_trajectory_controller/command',
            JointTrajectory,
            queue_size=10
        )

        rospy.loginfo("[MA2010] Initializer ready")
        rospy.loginfo(f"[MA2010] Initial position (rad): {self.initial_position}")
        rospy.loginfo(f"[MA2010] Initial position (deg): "
                    f"{[round(x*180/3.14159, 1) for x in self.initial_position]}")

    def move_to_initial(self):
        """发送初始位置命令"""
        trajectory = JointTrajectory()
        trajectory.header = Header()
        trajectory.header.stamp = rospy.Time.now()
        trajectory.joint_names = self.joint_names

        # 创建轨迹点
        point = JointTrajectoryPoint()
        point.positions = self.initial_position
        point.velocities = [0.0] * 6
        point.accelerations = [0.0] * 6
        point.effort = [0.0] * 6
        point.time_from_start = rospy.Duration(2.0)  # 2秒到达

        trajectory.points.append(point)

        # 发布
        rospy.loginfo("[MA2010] Sending initial position command...")
        self.traj_pub.publish(trajectory)

        # 等待
        rospy.loginfo("[MA2010] Waiting for robot to reach position...")
        time.sleep(2.5)

        rospy.loginfo("[MA2010] ✓ Initialization complete")


if __name__ == '__main__':
    try:
        initializer = MA2010Initializer()

        # 等待发布者连接
        rospy.sleep(1.0)

        # 移动到初始位置
        initializer.move_to_initial()

    except rospy.ROSInterruptException:
        pass
