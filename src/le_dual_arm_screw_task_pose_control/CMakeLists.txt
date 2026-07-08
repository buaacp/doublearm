cmake_minimum_required(VERSION 2.8.3)
project(le_dual_arm_screw_task_pose_control)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  sensor_msgs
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
    roscpp geometry_msgs sensor_msgs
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

install(TARGETS task_pose_geometric_ik
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/moveit_joint_goal.py
  scripts/moveit_planar_joint_goal.py
  scripts/moveit_pose_goal.py
  scripts/moveit_urdf_planar_joint_goal.py
  scripts/moveit_screw_joint_sequence.py
  scripts/screw_direct_only.py
  scripts/task_pose_geometric_ik_probe.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch include
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
