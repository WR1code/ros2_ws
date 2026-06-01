cmake_minimum_required(VERSION 3.8)
project(robotcar_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(floor_texture_publisher src/floor_texture_publisher.cpp)
ament_target_dependencies(
  floor_texture_publisher
  rclcpp
  visualization_msgs
)

install(TARGETS
  floor_texture_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  models
  rviz
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
