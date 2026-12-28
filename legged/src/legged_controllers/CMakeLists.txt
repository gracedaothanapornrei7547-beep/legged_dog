cmake_minimum_required(VERSION 3.16)
project(legged_controllers LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(legged_common REQUIRED)
find_package(legged_interface REQUIRED)
find_package(legged_estimation REQUIRED)
find_package(legged_wbc REQUIRED)
find_package(legged_hw REQUIRED)

# 跨平台纯 C++17 控制器静态库
add_library(legged_controllers STATIC
  src/command/sbus_command.cpp
  src/terrain_presets.cpp
  src/legged_controller.cpp
)
add_library(legged_controllers::legged_controllers ALIAS legged_controllers)

target_include_directories(legged_controllers PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(legged_controllers PUBLIC
  legged_common::legged_common
  legged_interface::legged_interface
  legged_estimation::legged_estimation
  legged_wbc::legged_wbc
  legged_hw::legged_hw
  Eigen3::Eigen
  Threads::Threads
)
target_compile_definitions(legged_controllers PUBLIC EIGEN_DONT_PARALLELIZE)
set_target_properties(legged_controllers PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 实机主控节点 (PREEMPT_RT 500 Hz)
add_executable(legged_controller_node src/legged_controller_main.cpp)
target_link_libraries(legged_controller_node PRIVATE legged_controllers)

# 无硬件全链路自检与耗时基准工具
add_executable(wbc_verify src/wbc_verify_main.cpp)
target_link_libraries(wbc_verify PRIVATE legged_controllers)

# ADMM QP 与 500 Hz 异步/同步实时环路基准测试工具
add_executable(qp_benchmark src/qp_benchmark_main.cpp)
target_link_libraries(qp_benchmark PRIVATE legged_controllers)

# 纯 IMU 方向与外参校验工具 (不开 CAN / 不使能电机)
add_executable(imu_test src/imu_test_main.cpp)
target_link_libraries(imu_test PRIVATE legged_controllers)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS legged_controllers
  EXPORT export_legged_controllers
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(TARGETS legged_controller_node wbc_verify qp_benchmark imu_test
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# 可选独立 ROS 2 /cmd_vel -> /legged_nav_cmd Seqlock 桥节点 (零 DDS 侵入实时控制核)
find_package(rclcpp QUIET)
find_package(geometry_msgs QUIET)
if(rclcpp_FOUND AND geometry_msgs_FOUND)
  add_executable(legged_cmd_bridge src/cmd_vel_bridge_main.cpp)
  target_include_directories(legged_cmd_bridge PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  # ament_target_dependencies 在 Humble 下使用非 keyword 的 target_link_libraries 签名
  target_link_libraries(legged_cmd_bridge legged_common::legged_common)
  if(UNIX AND NOT APPLE)
    target_link_libraries(legged_cmd_bridge rt)
  endif()
  ament_target_dependencies(legged_cmd_bridge rclcpp geometry_msgs)
  install(TARGETS legged_cmd_bridge RUNTIME DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "legged_controllers: 未检测到 rclcpp/geometry_msgs，跳过 legged_cmd_bridge")
endif()

ament_export_targets(export_legged_controllers HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 Threads legged_common legged_interface legged_estimation legged_wbc legged_hw)
ament_export_include_directories(include)
ament_package()
