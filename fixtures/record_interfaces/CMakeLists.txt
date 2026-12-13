cmake_minimum_required(VERSION 3.8)
project(record_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Batch.msg"
  "msg/Blob.msg"
  "msg/Envelope.msg"
  "msg/Row.msg"
  "srv/Describe.srv"
  "msg/Widths.msg"
  DEPENDENCIES geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
