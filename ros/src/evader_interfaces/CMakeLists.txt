cmake_minimum_required(VERSION 3.8)
project(evader_interfaces)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RoverDriveCommand.msg"
  "msg/BeaconObservation.msg"
  "msg/TrackStatus.msg"
  "msg/ModelParam.msg"
  "msg/FlightPhase.msg"
  "msg/RoverReprojection.msg"
  "msg/EkfDebug.msg"
  "action/HoverAt.action"
  "action/FollowRover.action"
  "action/DriveTrajectory.action"
  DEPENDENCIES action_msgs builtin_interfaces geometry_msgs std_msgs
)

ament_python_install_package(evader_msg_io PACKAGE_DIR evader_msg_io)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
