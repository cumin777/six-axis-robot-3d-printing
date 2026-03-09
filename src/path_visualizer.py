#!/usr/bin/env python3
"""
MA2010打印路径可视化发布器
在RViz中显示打印轨迹、末端执行器位姿和法向量
"""

import rospy
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, PoseStamped, Pose, Quaternion
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud
from std_msgs.msg import Header
import tf.transformations as tft
from std_msgs.msg import ColorRGBA
import time


class PathVisualizer:
    """打印路径可视化器"""

    def __init__(self, path_file='/tmp/ma2010_path.csv'):
        self.path_file = path_file
        self.data = None
        self.points = None
        self.normals = None
        self.layers = None

        # ROS发布者
        self.path_pub = rospy.Publisher('/printing_path', Path, queue_size=10, latch=True)
        self.marker_pub = rospy.Publisher('/path_markers', Marker, queue_size=10, latch=True)
        self.pose_pub = rospy.Publisher('/end_effector_pose', PoseStamped, queue_size=10, latch=True)
        self.normals_pub = rospy.Publisher('/normal_vectors', MarkerArray, queue_size=10, latch=True)
        self.cloud_pub = rospy.Publisher('/path_cloud', PointCloud, queue_size=10, latch=True)

        self.load_path()

    def load_path(self):
        """加载路径数据"""
        try:
            self.data = np.loadtxt(self.path_file, delimiter=',', skiprows=1)
            self.points = self.data[:, 1:4]      # x, y, z
            self.normals = self.data[:, 4:7]     # nx, ny, nz
            self.layers = self.data[:, 0].astype(int)  # layer
            rospy.loginfo(f"加载路径: {len(self.data)} 个点")
        except Exception as e:
            rospy.logerr(f"加载路径文件失败: {e}")

    def publish_path(self):
        """发布完整的打印路径 (nav_msgs/Path)"""
        if self.data is None:
            return

        path_msg = Path()
        path_msg.header.frame_id = "world"
        path_msg.header.stamp = rospy.Time.now()

        for i in range(len(self.points)):
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = "world"
            pose_stamped.header.seq = i
            pose_stamped.header.stamp = rospy.Time.now()

            # 设置位置
            pose_stamped.pose.position.x = self.points[i, 0]
            pose_stamped.pose.position.y = self.points[i, 1]
            pose_stamped.pose.position.z = self.points[i, 2]

            # 设置姿态（基于法向量）
            normal = self.normals[i]
            quat = self.normal_to_quaternion(normal)
            pose_stamped.pose.orientation = quat

            path_msg.poses.append(pose_stamped)

        self.path_pub.publish(path_msg)
        rospy.loginfo(f"发布路径: {len(path_msg.poses)} 个点")

    def normal_to_quaternion(self, normal):
        """将法向量转换为四元数（Z轴对齐到法向量）"""
        # 默认Z轴方向 (0, 0, 1)
        z_axis = np.array([0, 0, 1])
        target_axis = normal / np.linalg.norm(normal)

        # 计算旋转轴和角度
        cross = np.cross(z_axis, target_axis)
        dot = np.dot(z_axis, target_axis)

        if np.linalg.norm(cross) < 1e-6:
            # 平行或反向
            if dot > 0:
                return Quaternion(0, 0, 0, 1)  # 单位四元数
            else:
                return Quaternion(1, 0, 0, 0)  # 180度绕X轴

        axis = cross / np.linalg.norm(cross)
        angle = np.arccos(np.clip(dot, -1.0, 1.0))

        # 轴角转四元数
        quat = tft.quaternion_about_axis(angle, axis)
        return Quaternion(*quat)

    def publish_markers(self):
        """发布路径标记 (不同层用不同颜色)"""
        if self.data is None:
            return

        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = rospy.Time.now()
        marker.ns = "printing_path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.005  # 线宽

        # 按层发布标记
        unique_layers = np.unique(self.layers)
        colors = [
            ColorRGBA(1.0, 0.0, 0.0, 1.0),    # 红
            ColorRGBA(0.0, 1.0, 0.0, 1.0),    # 绿
            ColorRGBA(0.0, 0.0, 1.0, 1.0),    # 蓝
            ColorRGBA(1.0, 1.0, 0.0, 1.0),    # 黄
            ColorRGBA(1.0, 0.0, 1.0, 1.0),    # 紫
            ColorRGBA(0.0, 1.0, 1.0, 1.0),    # 青
            ColorRGBA(1.0, 0.5, 0.0, 1.0),    # 橙
        ]

        for i, layer in enumerate(unique_layers):
            mask = self.layers == layer
            layer_points = self.points[mask]

            # 使用viridis配色方案的RGB值
            hue = i / len(unique_layers)
            color = self.hsv_to_rgb(hue, 1.0, 1.0)

            for point in layer_points:
                p = Point()
                p.x = point[0]
                p.y = point[1]
                p.z = point[2]
                marker.points.append(p)
                marker.colors.append(ColorRGBA(color[0], color[1], color[2], 1.0))

        self.marker_pub.publish(marker)
        rospy.loginfo(f"发布标记: {len(marker.points)} 个点")

    def hsv_to_rgb(self, h, s, v):
        """HSV到RGB转换"""
        import colorsys
        r, g, b = colorsys.hsv_to_rgb(h, s, v)
        return (r, g, b)

    def publish_normals(self, sample_rate=20):
        """发布法向量标记"""
        if self.data is None:
            return

        marker_array = MarkerArray()

        for i in range(0, len(self.points), sample_rate):
            point = self.points[i]
            normal = self.normals[i]
            layer = self.layers[i]

            marker = Marker()
            marker.header.frame_id = "world"
            marker.header.stamp = rospy.Time.now()
            marker.ns = f"normals_layer_{layer}"
            marker.id = i
            marker.type = Marker.ARROW
            marker.action = Marker.ADD

            # 起点
            start = Point()
            start.x = point[0]
            start.y = point[1]
            start.z = point[2]

            # 终点（沿法向量方向）
            end = Point()
            scale = 0.05  # 箭头长度
            end.x = point[0] + normal[0] * scale
            end.y = point[1] + normal[1] * scale
            end.z = point[2] + normal[2] * scale

            marker.points = [start, end]

            # 箭头样式
            marker.scale.x = 0.002  # 轴直径
            marker.scale.y = 0.005  # 箭头头部直径
            marker.scale.z = 0.008  # 箭头头部长度

            # 颜色（基于层数）
            hue = layer / 15.0
            r, g, b = self.hsv_to_rgb(hue, 1.0, 0.8)
            marker.color = ColorRGBA(r, g, b, 1.0)

            marker_array.markers.append(marker)

        self.normals_pub.publish(marker_array)
        rospy.loginfo(f"发布法向量: {len(marker_array.markers)} 个箭头")

    def publish_cloud(self):
        """发布点云"""
        if self.data is None:
            return

        cloud = PointCloud()
        cloud.header.frame_id = "world"
        cloud.header.stamp = rospy.Time.now()

        for point in self.points:
            p = Point()
            p.x = point[0]
            p.y = point[1]
            p.z = point[2]
            cloud.points.append(p)

        self.cloud_pub.publish(cloud)
        rospy.loginfo(f"发布点云: {len(cloud.points)} 个点")

    def publish_end_effector_trajectory(self, rate=0.1):
        """动态发布末端执行器轨迹（用于动画显示）"""
        if self.data is None:
            return

        rospy.loginfo("开始动态轨迹演示...")
        rospy.loginfo("按 Ctrl+C 停止")

        rate_obj = rospy.Rate(1.0 / rate)

        try:
            for i in range(len(self.points)):
                if rospy.is_shutdown():
                    break

                pose = PoseStamped()
                pose.header.frame_id = "world"
                pose.header.stamp = rospy.Time.now()

                pose.pose.position.x = self.points[i, 0]
                pose.pose.position.y = self.points[i, 1]
                pose.pose.position.z = self.points[i, 2]

                normal = self.normals[i]
                quat = self.normal_to_quaternion(normal)
                pose.pose.orientation = quat

                self.pose_pub.publish(pose)

                layer = self.layers[i]
                if i % 20 == 0:
                    rospy.loginfo(f"轨迹点 {i}/{len(self.points)} (层 {layer}): "
                                f"({self.points[i, 0]:.3f}, {self.points[i, 1]:.3f}, {self.points[i, 2]:.3f})")

                rate_obj.sleep()

        except rospy.ROSInterruptException:
            rospy.loginfo("轨迹演示停止")

    def publish_all_static(self):
        """发布所有静态可视化"""
        rospy.loginfo("="*60)
        rospy.loginfo("发布路径可视化到RViz")
        rospy.loginfo("="*60)

        self.publish_path()
        time.sleep(0.2)

        self.publish_markers()
        time.sleep(0.2)

        self.publish_cloud()
        time.sleep(0.2)

        self.publish_normals(sample_rate=30)
        time.sleep(0.2)

        rospy.loginfo("="*60)
        rospy.loginfo("✓ 静态可视化发布完成")
        rospy.loginfo("  话题列表:")
        rospy.loginfo("    /printing_path      - 完整路径 (nav_msgs/Path)")
        rospy.loginfo("    /path_markers       - 路径标记 (visualization_msgs/Marker)")
        rospy.loginfo("    /path_cloud         - 点云 (sensor_msgs/PointCloud)")
        rospy.loginfo("    /normal_vectors     - 法向量箭头 (MarkerArray)")
        rospy.loginfo("    /end_effector_pose  - 末端执行器位姿 (PoseStamped)")
        rospy.loginfo("="*60)


def main():
    rospy.init_node('ma2010_path_visualizer', anonymous=True)

    # 从参数服务器获取路径文件
    path_file = rospy.get_param('~path_file', '/tmp/ma2010_path.csv')
    animate = rospy.get_param('~animate', False)
    rate = rospy.get_param('~rate', 0.05)

    visualizer = PathVisualizer(path_file)

    # 发布静态可视化
    visualizer.publish_all_static()

    # 如果启用动画，则播放轨迹
    if animate:
        rospy.sleep(2)  # 等待RViz连接
        visualizer.publish_end_effector_trajectory(rate=rate)
    else:
        rospy.loginfo("保持发布静态可视化...")
        rospy.loginfo("提示: 使用 roslaunch时设置 animate:=true 来播放轨迹动画")
        rospy.spin()


if __name__ == '__main__':
    main()
