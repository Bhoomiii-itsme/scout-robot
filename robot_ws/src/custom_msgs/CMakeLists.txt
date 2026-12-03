cmake_minimum_required(VERSION 3.8)
project(custom_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Scout robot messages. SemanticObject/SemanticScene: perception -> agent nodes.
# AgentDecision/NavResult/Alert: agent layer. (3 Dec 2026: no other custom_msgs
# existed on the robot or in the VLM image, so this package owns all five.)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AgentDecision.msg"
  "msg/NavResult.msg"
  "msg/Alert.msg"
  "msg/SemanticObject.msg"
  "msg/SemanticScene.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
