cmake_minimum_required(VERSION 2.8.3)
project(le_dual_arm_screw_mpc_control)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  gazebo_msgs
  sensor_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy geometry_msgs gazebo_msgs sensor_msgs std_msgs
)

catkin_install_python(PROGRAMS
  scripts/doublearm_control.py
  scripts/doublearm_control_original_mpc.py
  scripts/doublearm_control_pan_pid.py
  scripts/doublearm_screw_bulb_style_control.py
  scripts/gazebo_target_markers.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch reference
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES scripts/MPC.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES COMMON_COMMANDS.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
