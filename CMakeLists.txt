cmake_minimum_required(VERSION 3.0.2)
project(eas_5022231170)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  actionlib
  move_base_msgs
  visualization_msgs
  tf
  message_generation
)

add_message_files(
  FILES
  ObstacleStatus.msg
)

add_service_files(
  FILES
  StartPatrol.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  actionlib
  move_base_msgs
  visualization_msgs
  tf
  message_runtime
)

catkin_install_python(PROGRAMS
  scripts/mission_manager.py
  scripts/safety_monitor.py
  scripts/patrol_metrics.py
  scripts/pose_analysis.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
