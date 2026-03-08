#!/usr/bin/env python3
"""
Improved Waypoint Follower Node with Accurate IK
Controls UR5 along sliced paths using PyKDL-based IK solver
"""

import rospy
import numpy as np
import sys
from pathlib import Path

# Add package path
pkg_path = Path(__file__).parent
sys.path.insert(0, str(pkg_path))

# ROS messages
from std_msgs.msg import Header, String
from geometry_msgs.msg import Point, Pose, PoseStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from visualization_msgs.msg import MarkerArray

# Import our kinematics solver
try:
    from ur5_kinematics import UR5Kinematics
    rospy.loginfo("[Follower] Using accurate UR5 kinematics (PyKDL)")
    KINEMATICS_AVAILABLE = True
except ImportError as e:
    rospy.logwarn(f"[Follower] Kinematics not available: {e}")
    KINEMATICS_AVAILABLE = False


class ImprovedWaypointFollower:
    """
    Enhanced waypoint follower with accurate IK and smooth trajectories
    """

    def __init__(self):
        rospy.init_node('improved_waypoint_follower', anonymous=True)

        # Parameters
        self.base_frame = rospy.get_param('~base_frame', 'base_link')
        self.end_effector_frame = rospy.get_param('~end_effector_frame', 'tcp_link')
        self.waypoint_tolerance = rospy.get_param('~waypoint_tolerance', 0.001)  # meters
        self.execution_speed = rospy.get_param('~execution_speed', 0.1)  # seconds per point
        self.smoothing_enabled = rospy.get_param('~smoothing_enabled', True)

        # State
        self.current_joint_state = [0.0] * 6
        self.waypoints = []
        self.current_waypoint_index = 0
        self.is_executing = False

        # Initialize kinematics
        if KINEMATICS_AVAILABLE:
            self.kin = UR5Kinematics()
        else:
            rospy.logerr("[Follower] No kinematics available!")
            return

        # UR5 joint names
        self.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint'
        ]

        # Publishers
        self.traj_pub = rospy.Publisher(
            '/eff_joint_traj_controller/command',
            JointTrajectory,
            queue_size=10
        )
        self.status_pub = rospy.Publisher(
            '/follower/status',
            String,
            queue_size=10
        )

        # Subscribers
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

        rospy.loginfo("[Follower] Improved waypoint follower initialized")
        rospy.loginfo(f"[Follower] Base frame: {self.base_frame}")
        rospy.loginfo(f"[Follower] End effector: {self.end_effector_frame}")
        rospy.loginfo(f"[Follower] Smoothing: {self.smoothing_enabled}")

    def joint_state_callback(self, msg):
        """Update current joint state"""
        # Find UR5 joints
        try:
            for i, name in enumerate(self.joint_names):
                if name in msg.name:
                    self.current_joint_state[i] = msg.position[i]
        except:
            pass

    def marker_callback(self, msg):
        """Extract waypoints from marker array"""
        if self.is_executing:
            rospy.logwarn(f"[Follower] Already executing, ignoring {len(msg.markers)} markers")
            return

        # Clear any existing waypoints and extract new ones
        old_count = len(self.waypoints)
        self.waypoints = self.extract_waypoints_from_markers(msg)

        if self.waypoints:
            rospy.loginfo(f"[Follower] Received {len(self.waypoints)} waypoints from {len(msg.markers)} markers (had {old_count} old)")
            self.current_waypoint_index = 0

            # Auto-start execution after a short delay
            rospy.Timer(rospy.Duration(1.0), self.start_execution, oneshot=True)
        else:
            rospy.logwarn(f"[Follower] No waypoints extracted from {len(msg.markers)} markers")

    def extract_waypoints_from_markers(self, marker_array):
        """Extract waypoints from MarkerArray"""
        waypoints = []

        for marker in marker_array.markers:
            # 处理不同类型的Marker
            if marker.type == marker.SPHERE and marker.ns == "waypoints":
                # SPHERE类型：直接使用marker.pose
                pose = Pose()
                pose.position.x = marker.pose.position.x * 1000.0  # 转换为mm
                pose.position.y = marker.pose.position.y * 1000.0
                pose.position.z = marker.pose.position.z * 1000.0
                pose.orientation = marker.pose.orientation
                waypoints.append(pose)

            elif marker.type == marker.LINE_STRIP and marker.ns in ["slicing_path", "spiral_path"]:
                # LINE_STRIP类型：从points数组提取
                for point in marker.points:
                    pose = Pose()
                    pose.position.x = point.x * 1000.0
                    pose.position.y = point.y * 1000.0
                    pose.position.z = point.z * 1000.0
                    # 默认朝向
                    pose.orientation.w = 1.0
                    waypoints.append(pose)

        return waypoints

    def start_execution(self, event=None):
        """Start trajectory execution"""
        if not self.waypoints:
            rospy.logwarn("[Follower] No waypoints to execute")
            return

        self.is_executing = True
        self.current_waypoint_index = 0

        rospy.loginfo("[Follower] Starting trajectory execution")
        rospy.loginfo(f"[Follower] Total waypoints: {len(self.waypoints)}")

        self.execute_trajectory()

    def execute_trajectory(self):
        """Execute complete trajectory"""
        if not self.waypoints:
            rospy.loginfo("[Follower] No waypoints")
            return

        # Create trajectory
        trajectory = JointTrajectory()
        trajectory.header = Header()
        trajectory.header.stamp = rospy.Time.now()
        trajectory.joint_names = self.joint_names

        # Process all waypoints
        current_joints = self.current_joint_state.copy()
        execution_time = rospy.Time.now()

        for idx, waypoint in enumerate(self.waypoints):
            # Convert to PoseStamped
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = "base_link"
            pose_stamped.pose = waypoint

            # Compute IK
            joint_angles = self.kin.inverse_kinematics(pose_stamped, current_joints)

            if joint_angles is None:
                rospy.logwarn(f"[Follower] IK failed for waypoint {idx}")
                continue

            # Update current joints for next IK
            current_joints = joint_angles

            # Create trajectory point
            point = JointTrajectoryPoint()
            point.positions = joint_angles
            point.velocities = [0.0] * 6
            point.accelerations = [0.0] * 6
            point.time_from_start = rospy.Duration((idx + 1) * self.execution_speed)

            trajectory.points.append(point)

            # 智能日志频率：根据总点数动态调整
            log_interval = max(10, len(self.waypoints) // 30)  # 显示约30次进度更新
            if idx == 0 or idx == len(self.waypoints) - 1 or (idx + 1) % log_interval == 0:
                progress_pct = (idx + 1) * 100.0 / len(self.waypoints)
                rospy.loginfo(f"[Follower] Processed {idx+1}/{len(self.waypoints)} waypoints ({progress_pct:.1f}%)")

        # Publish trajectory
        if len(trajectory.points) > 0:
            self.traj_pub.publish(trajectory)
            rospy.loginfo(f"[Follower] Published trajectory with {len(trajectory.points)} points")

            # Publish completion status
            status = String()
            status.data = f"Trajectory published: {len(trajectory.points)} points"
            self.status_pub.publish(status)

        self.is_executing = False

    def run(self):
        """Main loop"""
        rospy.loginfo("[Follower] Ready to receive waypoints")

        # Keep node alive
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()


if __name__ == '__main__':
    try:
        node = ImprovedWaypointFollower()
        node.run()
    except rospy.ROSInterruptException:
        pass
