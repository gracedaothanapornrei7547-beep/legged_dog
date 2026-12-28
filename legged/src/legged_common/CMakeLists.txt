cmake_minimum_required(VERSION 3.16)
project(legged_common LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)

option(LEGGED_ENABLE_NATIVE_ARCH "Enable -march=native for onboard SIMD acceleration" OFF)

add_library(legged_common INTERFACE)
add_library(legged_common::legged_common ALIAS legged_common)
target_include_directories(legged_common INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(legged_common INTERFACE Eigen3::Eigen Threads::Threads)
if(LEGGED_ENABLE_NATIVE_ARCH AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(legged_common INTERFACE -march=native)
endif()
target_compile_definitions(legged_common INTERFACE
  EIGEN_DONT_PARALLELIZE
  $<$<BOOL:${UNIX}>:_GNU_SOURCE>
  $<$<BOOL:${WIN32}>:_USE_MATH_DEFINES>
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS legged_common
  EXPORT export_legged_common
)

ament_export_targets(export_legged_common HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 Threads)
ament_export_include_directories(include)
ament_package()
