cmake_minimum_required(VERSION 3.16)
project(legged_interface LANGUAGES CXX)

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
find_package(legged_common REQUIRED)

add_library(legged_interface STATIC
  src/model/leg_calibration.cpp
  src/model/leg_kinematics.cpp
  src/model/closed_chain_map.cpp
  src/model/kinematic_chain.cpp
  src/model/reduced_dynamics.cpp
  src/gait/gait_schedule.cpp
  src/mpc/srbd_mpc.cpp
  src/legged_interface.cpp
)
add_library(legged_interface::legged_interface ALIAS legged_interface)

target_include_directories(legged_interface PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(legged_interface PUBLIC legged_common::legged_common Eigen3::Eigen)
target_compile_definitions(legged_interface PUBLIC EIGEN_DONT_PARALLELIZE)
set_target_properties(legged_interface PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS legged_interface
  EXPORT export_legged_interface
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

ament_export_targets(export_legged_interface HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 legged_common)
ament_export_include_directories(include)
ament_package()
