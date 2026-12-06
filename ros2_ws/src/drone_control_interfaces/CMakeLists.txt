cmake_minimum_required(VERSION 3.8)
project(drone_control_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DroneState.msg"
  "msg/Mission.msg"
  "srv/Arm.srv"
  "srv/Takeoff.srv"
  "srv/GoTo.srv"
  "srv/Move.srv"
  "srv/Land.srv"
  "srv/Hold.srv"
  DEPENDENCIES std_msgs
)

ament_package()
