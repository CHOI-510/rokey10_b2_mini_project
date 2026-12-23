cmake_minimum_required(VERSION 3.8)
project(mini_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TargetObservation.msg" "msg/TargetEstimate.msg" "msg/MissionState.msg"
  "msg/ControlState.msg" "msg/HealthState.msg" "msg/SearchState.msg" "msg/RuntimeMetric.msg"
  "srv/SetTrackingMode.srv" "action/TrackTarget.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces action_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
