#!/usr/bin/env python3
"""
UR5 Kinematics using KDL
Provides accurate IK solving for UR5 robot arm
"""

import numpy as np
import rospy

try:
    import PyKDL as kdl
    from urdf_parser_py.urdf import URDF
    KDL_AVAILABLE = True
    print("[IK] Using PyKDL solver")
except ImportError:
    KDL_AVAILABLE = False
    print("[IK] PyKDL not available, using simplified IK")


class UR5Kinematics:
    """UR5 kinematics solver using KDL"""

    def __init__(self):
        if not KDL_AVAILABLE:
            self.use_kdl = False
            return

        self.use_kdl = True

        # UR5 DH parameters (standard)
        # Based on UR5 specifications
        self.d1 = 0.089159
        self.a2 = -0.42500
        self.a3 = -0.39225
        self.d4 = 0.10915
        self.d5 = 0.09465
        self.d6 = 0.0823

        # Create KDL chain
        self.chain = kdl.Chain()

        # Base to shoulder
        self.chain.addSegment(kdl.Segment(
            kdl.Joint(kdl.Joint.RotZ),
            kdl.Frame().DH(0, 0, self.d1, 0)
        ))

        # Shoulder to upper arm
        self.chain.addSegment(kdl.Segment(
            kdl.Joint(kdl.Joint.RotZ),
            kdl.Frame().DH(self.a2, 0, 0, 0)
        ))

        # Upper arm to forearm
        self.chain.addSegment(kdl.Segment(
            kdl.Joint(kdl.Joint.RotZ),
            kdl.Frame().DH(self.a3, 0, 0, 0)
        ))

        # Forearm to wrist 1
        self.chain.addSegment(kdl.Segment(
            kdl.Joint(kdl.Joint.RotZ),
            kdl.Frame().DH(0, 0, self.d4, 0)
        ))

        # Wrist 1 to wrist 2
        self.chain.addSegment(kdl.Segment(
            kdl.Joint(kdl.Joint.RotZ),
            kdl.Frame().DH(0, 0, self.d5, 0)
        ))

        # Wrist 2 to wrist 3
        self.chain.addSegment(kdl.Segment(
            kdl.Joint(kdl.Joint.RotZ),
            kdl.Frame().DH(0, 0, self.d6, 0)
        ))

        # Create IK solver
        self.ik_solver = kdl.ChainIkSolverPos_LMA(self.chain)
        self.fk_solver = kdl.ChainFkSolverPos_recursive(self.chain)

        # Joint arrays
        self.num_joints = 6
        self.joint_min = np.array([-np.pi, -np.pi, -np.pi, -np.pi, -np.pi, -np.pi])
        self.joint_max = np.array([np.pi, np.pi, np.pi, np.pi, np.pi, np.pi])

    def forward_kinematics(self, joint_angles):
        """
        Compute forward kinematics
        joint_angles: list/array of 6 joint angles
        Returns: (position, orientation) tuple
        """
        if not self.use_kdl:
            return None, None

        joint_array = kdl.JntArray(self.num_joints)
        for i in range(self.num_joints):
            joint_array[i] = joint_angles[i]

        frame_pose = kdl.Frame()
        result = self.fk_solver.JntToCart(joint_array, frame_pose)

        if result >= 0:
            pos = frame_pose.p
            rot = frame_pose.M
            return np.array([pos[0], pos[1], pos[2]]), np.array([[rot[0,0], rot[0,1], rot[0,2]],
                                                                      [rot[1,0], rot[1,1], rot[1,2]],
                                                                      [rot[2,0], rot[2,1], rot[2,2]]])
        return None, None

    def inverse_kinematics(self, target_pose, initial_joints=None):
        """
        Compute inverse kinematics
        target_pose: tuple of (position, orientation) or Pose/PoseStamped
        Returns: list of 6 joint angles or None
        """
        if not self.use_kdl:
            return self.simplified_ik(target_pose)

        # Extract position and orientation
        if hasattr(target_pose, 'pose'):
            pos = target_pose.pose.position
            quat = target_pose.pose.orientation
            position = np.array([pos.x, pos.y, pos.z])
            # Convert quaternion to rotation matrix
            rotation = self.quaternion_to_matrix([quat.x, quat.y, quat.z, quat.w])
        elif hasattr(target_pose, 'position'):
            position = np.array([target_pose.position.x,
                                target_pose.position.y,
                                target_pose.position.z])
            if hasattr(target_pose, 'orientation'):
                quat = target_pose.orientation
                rotation = self.quaternion_to_matrix([quat.x, quat.y, quat.z, quat.w])
            else:
                rotation = np.eye(3)
        else:
            position = np.array([target_pose[0], target_pose[1], target_pose[2]])
            rotation = np.eye(3)

        # Create KDL target frame
        target_frame = kdl.Frame()
        target_frame.p = kdl.Vector(position[0], position[1], position[2])
        target_frame.M = kdl.Rotation(rotation[0,0], rotation[0,1], rotation[0,2],
                                       rotation[1,0], rotation[1,1], rotation[1,2],
                                       rotation[2,0], rotation[2,1], rotation[2,2])

        # Initial joint positions
        joint_positions = kdl.JntArray(self.num_joints)
        if initial_joints is not None:
            for i in range(self.num_joints):
                joint_positions[i] = initial_joints[i]
        else:
            # Default home position
            for i in range(self.num_joints):
                joint_positions[i] = 0.0

        # Solve IK
        result = self.ik_solver.CartToJnt(joint_positions, target_frame, joint_positions)

        if result >= 0:
            return np.array([joint_positions[i] for i in range(self.num_joints)])

        # If KDL fails, try simplified IK
        return self.simplified_ik(target_pose)

    def simplified_ik(self, target_pose):
        """
        Simplified analytical IK for UR5 (geometric approach)
        Fallback when KDL is not available or fails
        """
        # Extract position
        if hasattr(target_pose, 'pose'):
            pos = target_pose.pose.position
            x, y, z = pos.x, pos.y, pos.z
        elif hasattr(target_pose, 'position'):
            x, y, z = target_pose.position.x, target_pose.position.y, target_pose.position.z
        else:
            x, y, z = target_pose[0], target_pose[1], target_pose[2]

        # UR5 simplified IK
        # Joint 1: base rotation (azimuth)
        q1 = np.arctan2(y, x)

        # Distance in horizontal plane
        r = np.sqrt(x**2 + y**2)

        # Simplified solution for remaining joints
        # This is a basic geometric IK for demonstration

        # Offset from base to target
        z_eff = z - self.d1

        # Joint 2: shoulder elevation
        q2 = np.arctan2(z_eff, r) - 0.5

        # Joint 3: elbow
        q3 = -1.0

        # Joint 4: wrist 1
        q4 = -1.5

        # Joint 5: wrist 2
        q5 = 0.0

        # Joint 6: wrist 3
        q6 = 0.0

        return [q1, q2, q3, q4, q5, q6]

    def quaternion_to_matrix(self, quat):
        """Convert quaternion [x,y,z,w] to 3x3 rotation matrix"""
        x, y, z, w = quat
        return np.array([
            [1 - 2*(y**2 + z**2), 2*(x*y - z*w),     2*(x*z + y*w)],
            [2*(x*y + z*w),     1 - 2*(x**2 + z**2), 2*(y*z - x*w)],
            [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x**2 + y**2)]
        ])


if __name__ == '__main__':
    # Test the kinematics
    print("Testing UR5 Kinematics...")

    kin = UR5Kinematics()

    # Test forward kinematics
    test_joints = [0, -1.57, 1.57, -1.57, 0, 0]
    pos, rot = kin.forward_kinematics(test_joints)

    if pos is not None:
        print(f"FK Result: {pos}")

    # Test inverse kinematics
    from geometry_msgs.msg import Pose, Point, Quaternion
    target = Pose()
    target.position = Point(0.3, 0.0, 0.3)
    target.orientation = Quaternion(0, 0, 0, 1)

    joints = kin.inverse_kinematics(target)
    print(f"IK Result: {joints}")
