cmake_minimum_required(VERSION 3.8)
project(robotcar_teleop)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/car_keyboard.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME car_keyboard
)

install(DIRECTORY
  output
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
