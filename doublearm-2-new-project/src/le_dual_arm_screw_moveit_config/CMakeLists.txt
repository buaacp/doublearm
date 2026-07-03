cmake_minimum_required(VERSION 2.8.3)
project(le_dual_arm_screw_moveit_config)

find_package(catkin REQUIRED)

catkin_package()

install(DIRECTORY config launch rviz scripts
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
