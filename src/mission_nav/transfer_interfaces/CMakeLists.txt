cmake_minimum_required(VERSION 3.8)
project(transfer_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Message files are verbatim copies of DEEP Robotics' Lite3_ROS
# transfer_interfaces (see README.md); keep them identical to the robot's.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotionSimpleCMD.msg"
  "msg/MotionComplexCMD.msg"
)

ament_package()
