cmake_minimum_required(VERSION 2.8.3)
project(le_dual_arm_screw_control)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  actionlib
  control_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  std_srvs
  trajectory_msgs
  visualization_msgs
  roslib
  message_generation
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  tf2_ros
  tf2_geometry_msgs
)

find_package(Eigen3 REQUIRED)
find_package(PkgConfig QUIET)

find_path(IPOPT_INCLUDE_DIR coin/IpIpoptApplication.hpp
  PATHS /usr/include /usr/local/include /usr/include/coin-or /usr/local/include/coin-or
  NO_DEFAULT_PATH)
find_library(COIN_IPOPT_LIBRARY NAMES ipopt
  PATHS /usr/lib /usr/lib/x86_64-linux-gnu /usr/local/lib
  NO_DEFAULT_PATH)

if(IPOPT_INCLUDE_DIR AND COIN_IPOPT_LIBRARY)
  set(IPOPT_FOUND TRUE)
  set(IPOPT_INCLUDE_DIRS ${IPOPT_INCLUDE_DIR})
  set(COIN_IPOPT_LIBRARIES ${COIN_IPOPT_LIBRARY})
elseif(PkgConfig_FOUND)
  pkg_check_modules(IPOPT QUIET ipopt)
  set(COIN_IPOPT_LIBRARIES ${IPOPT_LIBRARIES})
endif()

if(NOT IPOPT_FOUND)
  message(FATAL_ERROR "Install dependency: sudo apt install coinor-libipopt-dev")
endif()

add_library(COIN_IPOPT_IMPORTED UNKNOWN IMPORTED)
set_target_properties(COIN_IPOPT_IMPORTED PROPERTIES
  IMPORTED_LOCATION "${COIN_IPOPT_LIBRARY}"
  IMPORTED_NO_SONAME TRUE
)

add_message_files(
  FILES
  DockingStatus.msg
  DockingTargetCandidate.msg
  DockingTargetArray.msg
)

add_service_files(
  FILES
  SolvePreAlign.srv
  PlanToPreAlign.srv
  ServoCommand.srv
  GetDockingStatus.srv
  GenerateGeometricDockingTargets.srv
  PlanGeometricCandidates.srv
  PlanManualTargets.srv
  CaptureCurrentManualTargets.srv
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  sensor_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS
    roscpp geometry_msgs sensor_msgs std_msgs std_srvs trajectory_msgs
    visualization_msgs roslib message_runtime moveit_core moveit_ros_planning
    moveit_ros_planning_interface tf2_ros tf2_geometry_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${IPOPT_INCLUDE_DIRS}
)

add_library(bimanual_moveit_planner src/bimanual_moveit_planner.cpp)
add_dependencies(bimanual_moveit_planner ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(bimanual_moveit_planner ${catkin_LIBRARIES})

add_executable(docking_goal_solver src/docking_goal_solver.cpp)
add_dependencies(docking_goal_solver ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(docking_goal_solver ${catkin_LIBRARIES})

add_executable(plan_to_pre_align src/plan_to_pre_align.cpp)
add_dependencies(plan_to_pre_align ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(plan_to_pre_align ${catkin_LIBRARIES})

add_executable(bimanual_preinsert_servo src/bimanual_preinsert_servo.cpp)
add_dependencies(bimanual_preinsert_servo ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(bimanual_preinsert_servo ${catkin_LIBRARIES})

add_executable(geometric_docking_target_generator src/geometric_docking_target_generator.cpp)
add_dependencies(geometric_docking_target_generator ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(geometric_docking_target_generator ${catkin_LIBRARIES})

add_executable(plan_geometric_candidates src/plan_geometric_candidates.cpp)
add_dependencies(plan_geometric_candidates ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(plan_geometric_candidates bimanual_moveit_planner ${catkin_LIBRARIES})

add_executable(manual_pose_target_bridge src/manual_pose_target_bridge.cpp)
add_dependencies(manual_pose_target_bridge ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(manual_pose_target_bridge ${catkin_LIBRARIES})

add_executable(simple_dual_move src/simple_dual_move.cpp)
add_dependencies(simple_dual_move ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(simple_dual_move bimanual_moveit_planner ${catkin_LIBRARIES})

add_executable(analytic_dual_docking src/analytic_dual_docking.cpp)
add_dependencies(analytic_dual_docking ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(analytic_dual_docking COIN_IPOPT_IMPORTED ${catkin_LIBRARIES})
get_filename_component(IPOPT_LIBRARY_DIR ${COIN_IPOPT_LIBRARY} DIRECTORY)
set_target_properties(analytic_dual_docking PROPERTIES
  BUILD_RPATH "${IPOPT_LIBRARY_DIR}"
  INSTALL_RPATH "${IPOPT_LIBRARY_DIR}"
)

install(TARGETS docking_goal_solver plan_to_pre_align bimanual_preinsert_servo
  geometric_docking_target_generator plan_geometric_candidates manual_pose_target_bridge
  bimanual_moveit_planner simple_dual_move analytic_dual_docking
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY launch scripts config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
