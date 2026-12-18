cmake_minimum_required(VERSION 3.8)
project(rcpt_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Utterance.msg"
  "msg/Transcript.msg"
  "msg/Intent.msg"
  "msg/Say.msg"
  "msg/Event.msg"
  "srv/PlanRoute.srv"
  "srv/Ask.srv"
  "srv/Relocalize.srv"
  "action/Escort.action"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
