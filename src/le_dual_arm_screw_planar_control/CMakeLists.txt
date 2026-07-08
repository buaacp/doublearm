cmake_minimum_required(VERSION 2.8.3)
project(le_dual_arm_screw_planar_control)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  control_msgs
  roscpp
  geometry_msgs
  sensor_msgs
  trajectory_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS actionlib control_msgs roscpp geometry_msgs sensor_msgs trajectory_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(planar_direct_controller
  src/planar_direct_controller.cpp
  src/planar_analytic_kinematics.cpp
)
add_dependencies(planar_direct_controller ${catkin_EXPORTED_TARGETS})
target_link_libraries(planar_direct_controller ${catkin_LIBRARIES})

install(TARGETS planar_direct_controller
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch include
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
