cmake_minimum_required(VERSION 3.8)
project(lite3_mission_nav_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ClearLidar.action"
  "action/CrossStairs.action"
  "action/CrossTerrain.action"
  "action/PushCurtain.action"
  "srv/NextGoal.srv"
  "srv/SetGait.srv"
  DEPENDENCIES geometry_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)
  ament_lint_cmake()
  ament_xmllint()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
