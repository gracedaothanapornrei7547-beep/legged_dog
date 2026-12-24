cmake_minimum_required(VERSION 3.16)
project(legged_description LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf mjcf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
