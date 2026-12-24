cmake_minimum_required(VERSION 3.16)
project(legged_estimation LANGUAGES CXX)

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
find_package(legged_interface REQUIRED)

add_library(legged_estimation STATIC
  src/contact_detector.cpp
  src/linear_kalman_filter.cpp
)
add_library(legged_estimation::legged_estimation ALIAS legged_estimation)

target_include_directories(legged_estimation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(legged_estimation PUBLIC
  legged_common::legged_common
  legged_interface::legged_interface
  Eigen3::Eigen
)
target_compile_definitions(legged_estimation PUBLIC EIGEN_DONT_PARALLELIZE)
set_target_properties(legged_estimation PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS legged_estimation
  EXPORT export_legged_estimation
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

ament_export_targets(export_legged_estimation HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 legged_common legged_interface)
ament_export_include_directories(include)
ament_package()
