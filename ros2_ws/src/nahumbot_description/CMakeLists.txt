cmake_minimum_required(VERSION 3.16)
project(nahumbot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
