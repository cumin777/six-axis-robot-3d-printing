#!/usr/bin/env python3
"""
Gazebo关节控制器
直接使用Gazebo服务来控制关节位置，不需要ros_control
"""

import rospy
import sys
from gazebo_msgs.srv import SetJointState, SetJointStateRequest
from sensor_msgs.msg import JointState

class GazeboJointController:
    def __init__(self):
        rospy.init_node('gazebo_joint_controller')

        # 等待Gazebo服务
        rospy.loginfo("等待Gazebo服务...")
        rospy.wait_for_service('/gazebo/set_joint_state')

        # 创建服务代理
        self.set_joint = rospy.ServiceProxy('/gazebo/set_joint_state', SetJointState)

        # 关节名称
        self.joint_names = ['joint_1_s', 'joint_2_l', 'joint_3_u',
                           'joint_4_r', 'joint_5_b', 'joint_6_t']

        rospy.loginfo("✓ Gazebo关节控制器已初始化")

    def set_joint_positions(self, joint_angles):
        """
        设置关节位置

        Args:
            joint_angles: 6个关节角度的列表 [q1, q2, q3, q4, q5, q6]
        """
        req = SetJointStateRequest()
        req.joint_state.name = self.joint_names
        req.joint_state.position = joint_angles

        try:
            self.set_joint(req)
            return True
        except rospy.ServiceException as e:
            rospy.logwarn(f"服务调用失败: {e}")
            return False

def main():
    import numpy as np

    controller = GazeboJointController()

    # 测试：移动到几个不同的位置
    test_positions = [
        [0.0, -0.5, 0.5, 0.0, 0.5, 0.0],
        [0.5, -0.5, 0.5, 0.0, 0.5, 0.0],
        [1.0, -0.5, 0.5, 0.0, 0.5, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ]

    for i, pos in enumerate(test_positions):
        print(f"\n测试 {i+1}: 移动到 {pos}")
        controller.set_joint_positions(pos)
        rospy.sleep(2)

    print("\n测试完成！")

if __name__ == '__main__':
    main()
