cmake_minimum_required(VERSION 3.16)
project(benchpilot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/MachineCommand.action"
  "srv/Trigger.srv"
  "srv/Validate.srv"
  "srv/ZoneLock.srv"
  "srv/Configure.srv"
  "msg/ZoneState.msg"
  "msg/RunEvent.msg"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
