cmake_minimum_required(VERSION 3.22)
project(physica_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotCommand.msg"
  "msg/RobotTelemetry.msg"
  "msg/SafetyStatus.msg"
  "msg/DetectedObject.msg"
  "msg/DetectedObjectArray.msg"
  "msg/ObstacleSummary.msg"
  "msg/PerformanceMetrics.msg"
  "srv/EmergencyStop.srv"
  "srv/ResetRobot.srv"
  "srv/SetControlMode.srv"
  "action/NavigateToGoal.action"
  "action/ExecuteMission.action"
  "action/FollowPath.action"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs sensor_msgs nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
