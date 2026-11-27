cmake_minimum_required(VERSION 3.8)
project(omni_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Status.msg"
  "msg/BoxTrack.msg"
  "msg/BoxTrackArray.msg"
  "msg/VisionObstacle.msg"
  "msg/VisionObstacleArray.msg"
  "srv/StartRoute.srv"
  "action/GoToBox.action"
  "action/AlignToBox.action"
  "action/PickBox.action"
  DEPENDENCIES std_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
