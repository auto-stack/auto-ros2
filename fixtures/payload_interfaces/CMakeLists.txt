cmake_minimum_required(VERSION 3.8)
project(payload_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Packet.msg" "msg/Small.msg" "msg/Nested.msg"
  "srv/Exchange.srv" "action/Observe.action")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
