cmake_minimum_required(VERSION 2.8.3)
project(le_dual_arm_screw_control)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  control_msgs
  roscpp
  rospy
  geometry_msgs
  sensor_msgs
  std_msgs
  trajectory_msgs
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  tf2_eigen
  tf2_geometry_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    actionlib control_msgs roscpp rospy geometry_msgs sensor_msgs std_msgs trajectory_msgs
    moveit_core moveit_ros_planning moveit_ros_planning_interface
    tf2_eigen tf2_geometry_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(task_pose_geometric_ik src/task_pose_geometric_ik.cpp)
add_dependencies(task_pose_geometric_ik ${catkin_EXPORTED_TARGETS})
target_link_libraries(task_pose_geometric_ik ${catkin_LIBRARIES})

add_executable(planar_direct_controller
  src/planar_direct_controller.cpp
  src/planar_analytic_kinematics.cpp
)
add_dependencies(planar_direct_controller ${catkin_EXPORTED_TARGETS})
target_link_libraries(planar_direct_controller ${catkin_LIBRARIES})

install(TARGETS task_pose_geometric_ik planar_direct_controller
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/doublearm_control.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch scripts config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
