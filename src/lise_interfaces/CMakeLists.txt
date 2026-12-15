cmake_minimum_required(VERSION 3.8)
project(lise_interfaces)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VehicleState.msg"
  "msg/SetpointCommand.msg"
  "msg/TargetDetection.msg"
  "msg/TargetMap.msg"
  "msg/MissionStatus.msg"
  "srv/ArmTakeoff.srv"
  "srv/StartMission.srv"
  "srv/AbortMission.srv"
  "srv/DropPayload.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
