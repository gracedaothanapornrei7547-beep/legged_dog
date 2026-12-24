cmake_minimum_required(VERSION 3.16)
project(legged_hw LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(legged_common REQUIRED)
find_package(legged_interface REQUIRED)

add_library(legged_hw STATIC
  src/driver/can_bridge.cpp
  src/driver/usb_can.cpp
  src/driver/imu_reader.cpp
  src/driver/sbus_reader.cpp
  src/driver/sbus_serial_linux.cpp   # 隔离 TU: <asm/termbits.h> 不得与 C++ 头混编
  src/driver/shm_cmd_vel_reader.cpp  # POSIX SHM /legged_nav_cmd Seqlock 读端
  src/parallel_hw.cpp
  src/legged_hw_loop.cpp
)
add_library(legged_hw::legged_hw ALIAS legged_hw)

target_include_directories(legged_hw PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(legged_hw PUBLIC
  legged_common::legged_common
  legged_interface::legged_interface
  Eigen3::Eigen
  Threads::Threads
)
if(UNIX AND NOT APPLE)
  target_link_libraries(legged_hw PUBLIC rt)
endif()
target_compile_definitions(legged_hw PUBLIC EIGEN_DONT_PARALLELIZE)
set_target_properties(legged_hw PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS legged_hw
  EXPORT export_legged_hw
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

ament_export_targets(export_legged_hw HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 Threads legged_common legged_interface)
ament_export_include_directories(include)
ament_package()
