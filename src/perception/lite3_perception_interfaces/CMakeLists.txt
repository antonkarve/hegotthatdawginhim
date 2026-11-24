cmake_minimum_required(VERSION 3.8)
project(lite3_perception_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocatedDetection.msg"
  "msg/LocatedDetectionArray.msg"
  "msg/QrDecode.msg"
  "msg/SceneBoxRequest.msg"
  "msg/SceneRequest.msg"
  "msg/SceneResult.msg"
  "msg/TaskSubmission.msg"
  "msg/TaskStatus.msg"
  DEPENDENCIES geometry_msgs sensor_msgs std_msgs vision_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)
  ament_lint_cmake()
  ament_xmllint()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
