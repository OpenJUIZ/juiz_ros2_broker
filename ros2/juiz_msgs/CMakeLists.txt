# juiz_msgs: the generic message type of juiz and the readers of it (docs/spec/ros2-broker.md 8 in OpenJUIZ/juiz).
# Build it with colcon in a ROS 2 workspace (copy or link this directory into <ws>/src).
cmake_minimum_required(VERSION 3.8)
project(juiz_msgs)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Value.msg"
  "srv/GetSchema.srv"
)

# C++: the header-only reader juiz_msgs/value.hpp (#include "juiz_msgs/value.hpp")
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories("include/${PROJECT_NAME}")

# Python: the reader juiz_value (import juiz_value). juiz_msgs is the name of the generated Python package
ament_python_install_package(juiz_value)

if(BUILD_TESTING)
  add_executable(test_juiz_value test/test_value.cpp)
  target_include_directories(test_juiz_value PRIVATE include)
  target_compile_features(test_juiz_value PRIVATE cxx_std_17)
  add_test(NAME test_juiz_value COMMAND test_juiz_value)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
