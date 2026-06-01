cmake_minimum_required(VERSION 3.8)
project(robotcar_yolo)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/yolo_client.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  models
  output
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  requirements.txt
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
