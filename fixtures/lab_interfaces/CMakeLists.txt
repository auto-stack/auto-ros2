cmake_minimum_required(VERSION 3.8)
project(lab_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Sample.msg"
  "srv/Scale.srv"
  "action/Measure.action"
  DEPENDENCIES geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
if(BUILD_TESTING)
  find_package(rclcpp REQUIRED)
  find_package(example_interfaces REQUIRED)
  find_package(sensor_msgs REQUIRED)
  add_executable(wire_oracle oracle.cpp)
  ament_target_dependencies(wire_oracle rclcpp example_interfaces sensor_msgs)
endif()
ament_package()
