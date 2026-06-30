cmake_minimum_required(VERSION 2.8.3)
project(le_dual_arm_screw_sim)

find_package(catkin REQUIRED)

catkin_package()

find_package(roslaunch REQUIRED)

roslaunch_add_file_check(launch/dual_arm_screw_held.launch)
roslaunch_add_file_check(launch/dual_arm_screw_ground.launch)

foreach(dir config launch meshes models scripts urdf worlds)
  install(DIRECTORY ${dir}/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/${dir})
endforeach()
