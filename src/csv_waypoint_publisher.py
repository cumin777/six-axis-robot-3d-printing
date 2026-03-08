#!/usr/bin/env python3
"""
CSV Waypoint Publisher
读取非平面切片CSV文件，发布为ROS MarkerArray供waypoint_follower使用

功能:
1. 读取CSV文件 (layer,x,y,z,nx,ny,nz)
2. 按层组织路径点
3. 发布为 /slicing/waypoints (MarkerArray)
4. 兼容waypoint_follower_improved的订阅格式
"""

import rospy
import numpy as np
import sys
from pathlib import Path

# ROS messages
from std_msgs.msg import Header, String
from geometry_msgs.msg import Point, Vector3, Quaternion
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Pose


class CSVWaypointPublisher:
    """从CSV文件读取路径点并发布为ROS消息"""

    def __init__(self):
        rospy.init_node('csv_waypoint_publisher', anonymous=True)

        # 参数
        self.csv_file = rospy.get_param('~csv_file', '/tmp/nonplanar_demo.csv')
        self.publish_rate = rospy.get_param('~publish_rate', 1.0)  # Hz
        self.points_per_layer = rospy.get_param('~points_per_layer', 50)  # 每层采样点数
        self.start_layer = rospy.get_param('~start_layer', 0)
        self.end_layer = rospy.get_param('~end_layer', -1)  # -1表示所有层

        # 状态
        self.waypoints = []
        self.current_layer = 0
        self.publishing_enabled = True

        # 发布者
        self.waypoints_pub = rospy.Publisher(
            '/slicing/waypoints',
            MarkerArray,
            queue_size=10
        )

        self.status_pub = rospy.Publisher(
            '/csv_publisher/status',
            String,
            queue_size=10
        )

        # 读取CSV数据
        self.load_csv_data()

        # 发布定时器
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.publish_rate),
            self.publish_timer_callback
        )

        rospy.loginfo("=" * 60)
        rospy.loginfo("CSV Waypoint Publisher Initialized")
        rospy.loginfo("=" * 60)
        rospy.loginfo(f"CSV file: {self.csv_file}")
        rospy.loginfo(f"Total layers: {len(self.waypoints)}")
        rospy.loginfo(f"Publish rate: {self.publish_rate} Hz")
        rospy.loginfo(f"Points per layer: {self.points_per_layer}")

    def load_csv_data(self):
        """加载并解析CSV文件"""
        try:
            rospy.loginfo(f"Loading CSV file: {self.csv_file}")

            # 读取CSV
            data = np.loadtxt(self.csv_file, delimiter=',', skiprows=1)

            if len(data) == 0:
                rospy.logerr("CSV file is empty!")
                return

            # 解析列: layer,x,y,z,nx,ny,nz
            layer_ids = data[:, 0].astype(int)
            x = data[:, 1]
            y = data[:, 2]
            z = data[:, 3]
            nx = data[:, 4]
            ny = data[:, 5]
            nz = data[:, 6]

            # 按层组织数据
            unique_layers = sorted(np.unique(layer_ids))

            # 应用层范围过滤
            if self.end_layer == -1:
                self.end_layer = len(unique_layers) - 1
            else:
                self.end_layer = min(self.end_layer, len(unique_layers) - 1)

            unique_layers = unique_layers[self.start_layer:self.end_layer + 1]

            rospy.loginfo(f"Layer range: {self.start_layer} to {self.end_layer}")
            rospy.loginfo(f"Total layers to publish: {len(unique_layers)}")

            # 为每层创建路径点
            for layer_id in unique_layers:
                mask = layer_ids == layer_id
                layer_x = x[mask]
                layer_y = y[mask]
                layer_z = z[mask]
                layer_nx = nx[mask]
                layer_ny = ny[mask]
                layer_nz = nz[mask]

                # 采样点（如果点太多）
                num_points = len(layer_x)
                if num_points > self.points_per_layer:
                    indices = np.linspace(0, num_points - 1, self.points_per_layer, dtype=int)
                    layer_x = layer_x[indices]
                    layer_y = layer_y[indices]
                    layer_z = layer_z[indices]
                    layer_nx = layer_nx[indices]
                    layer_ny = layer_ny[indices]
                    layer_nz = layer_nz[indices]

                # 计算法向量的四元数
                poses = []
                for i in range(len(layer_x)):
                    # 创建位置
                    position = Point()
                    position.x = float(layer_x[i])
                    position.y = float(layer_y[i])
                    position.z = float(layer_z[i])

                    # 创建姿态（从法向量计算）
                    # 法向量作为Z轴
                    normal = np.array([layer_nx[i], layer_ny[i], layer_nz[i]])
                    normal = normal / np.linalg.norm(normal)

                    # 创建一个简单的四元数（朝向法向量）
                    quaternion = self.normal_to_quaternion(normal)

                    pose = Pose()
                    pose.position = position
                    pose.orientation = quaternion

                    poses.append(pose)

                self.waypoints.append(poses)

            rospy.loginfo(f"✓ Loaded {len(self.waypoints)} layers")
            rospy.loginfo(f"✓ Total waypoints: {sum(len(layer) for layer in self.waypoints)}")

            # 统计信息
            if len(self.waypoints) > 0:
                first_layer = self.waypoints[0]
                last_layer = self.waypoints[-1]
                rospy.loginfo(f"First layer: Z={first_layer[0].position.z:.3f}m, {len(first_layer)} points")
                rospy.loginfo(f"Last layer: Z={last_layer[0].position.z:.3f}m, {len(last_layer)} points")

        except Exception as e:
            rospy.logerr(f"Failed to load CSV: {e}")
            import traceback
            traceback.print_exc()

    def normal_to_quaternion(self, normal):
        """将法向量转换为四元数"""
        # 法向量作为Z轴
        z_axis = normal

        # 选择一个任意向量作为参考
        if abs(z_axis[0]) < 0.9:
            reference = np.array([1, 0, 0])
        else:
            reference = np.array([0, 1, 0])

        # 计算X轴（与Z轴和参考向量都垂直）
        x_axis = np.cross(reference, z_axis)
        x_axis = x_axis / np.linalg.norm(x_axis)

        # 计算Y轴
        y_axis = np.cross(z_axis, x_axis)

        # 构建旋转矩阵
        rotation_matrix = np.column_stack([x_axis, y_axis, z_axis])

        # 转换为四元数
        return self.rotation_matrix_to_quaternion(rotation_matrix)

    def rotation_matrix_to_quaternion(self, R):
        """旋转矩阵转四元数"""
        # 简化方法：使用旋转矩阵的迹
        trace = np.trace(R)

        if trace > 0:
            s = np.sqrt(trace + 1.0) * 2
            w = 0.25 * s
            x = (R[2, 1] - R[1, 2]) / s
            y = (R[0, 2] - R[2, 0]) / s
            z = (R[1, 0] - R[0, 1]) / s
        else:
            if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
                s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
                w = (R[2, 1] - R[1, 2]) / s
                x = 0.25 * s
                y = (R[0, 1] + R[1, 0]) / s
                z = (R[0, 2] + R[2, 0]) / s
            elif R[1, 1] > R[2, 2]:
                s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
                w = (R[0, 2] - R[2, 0]) / s
                x = (R[0, 1] + R[1, 0]) / s
                y = 0.25 * s
                z = (R[1, 2] + R[2, 1]) / s
            else:
                s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
                w = (R[1, 0] - R[0, 1]) / s
                x = (R[0, 2] + R[2, 0]) / s
                y = (R[1, 2] + R[2, 1]) / s
                z = 0.25 * s

        q = Quaternion()
        q.w = w
        q.x = x
        q.y = y
        q.z = z
        return q

    def publish_timer_callback(self, event):
        """定时发布路径点"""
        if not self.publishing_enabled or self.current_layer >= len(self.waypoints):
            return

        # 发布当前层
        layer_poses = self.waypoints[self.current_layer]

        # 创建MarkerArray
        marker_array = MarkerArray()

        # 为每个路径点创建一个Marker
        for i, pose in enumerate(layer_poses):
            marker = Marker()
            marker.header = Header()
            marker.header.stamp = rospy.Time.now()
            marker.header.frame_id = "base_link"
            marker.ns = "waypoints"
            marker.id = self.current_layer * 1000 + i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            # 位置和姿态
            marker.pose = pose

            # 尺寸
            marker.scale.x = 0.01  # 1cm
            marker.scale.y = 0.01
            marker.scale.z = 0.01

            # 颜色（根据层变化）
            color_ratio = self.current_layer / max(len(self.waypoints), 1)
            marker.color.r = 1.0 - color_ratio
            marker.color.g = color_ratio
            marker.color.b = 0.5
            marker.color.a = 1.0

            # 生命周期
            marker.lifetime = rospy.Duration(10.0)

            marker_array.markers.append(marker)

        # 发布
        self.waypoints_pub.publish(marker_array)

        # 状态消息
        status_msg = f"Layer {self.current_layer + 1}/{len(self.waypoints)}: {len(layer_poses)} waypoints"
        self.status_pub.publish(status_msg)

        rospy.loginfo(f"[Publish] {status_msg}")

        # 移动到下一层
        self.current_layer += 1

        # 如果完成所有层，停止发布
        if self.current_layer >= len(self.waypoints):
            rospy.loginfo("=" * 60)
            rospy.loginfo("✓ All layers published!")
            rospy.loginfo("=" * 60)
            final_status = f"Complete: Published {len(self.waypoints)} layers"
            self.status_pub.publish(final_status)
            self.publishing_enabled = False


def main():
    try:
        node = CSVWaypointPublisher()
        rospy.loginfo("Starting to publish waypoints...")
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("CSV Waypoint Publisher stopped by user")
    except Exception as e:
        rospy.logerr(f"Error: {e}")
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    main()
