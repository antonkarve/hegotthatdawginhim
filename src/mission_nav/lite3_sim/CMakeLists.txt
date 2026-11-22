cmake_minimum_required(VERSION 3.8)
project(lite3_sim)

find_package(ament_cmake REQUIRED)
# Gazebo is a development-machine tool: without it (e.g. on the robot) the
# package builds empty instead of failing the workspace build.
find_package(ignition-gazebo6 QUIET)
if(NOT ignition-gazebo6_FOUND)
  message(WARNING "ignition-gazebo6 not found: lite3_sim plugin not built")
  ament_package()
  return()
endif()
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(ignition-transport11 REQUIRED)

add_library(lite3_kinematic_pose SHARED src/kinematic_pose.cc)
set_property(TARGET lite3_kinematic_pose PROPERTY CXX_STANDARD 17)
target_link_libraries(lite3_kinematic_pose
  ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register
  ignition-transport11::ignition-transport11)

install(TARGETS lite3_kinematic_pose DESTINATION lib/${PROJECT_NAME})

ament_package()
