cmake_minimum_required(VERSION 3.0.2)
project(multi_axis_printing)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  trajectory_msgs
  tf2_ros
)

catkin_package(
  CATKIN_DEPENDS
    rospy
    std_msgs
    geometry_msgs
    sensor_msgs
    visualization_msgs
    trajectory_msgs
    tf2_ros
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

# Install Python scripts
catkin_install_python(PROGRAMS
  src/constraint_checker.py
  src/initialize_ur5.py
  src/initialize_ma2010.py
  src/ma2010_kinematics.py
  src/csv_waypoint_publisher.py
  src/waypoint_follower_improved.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
