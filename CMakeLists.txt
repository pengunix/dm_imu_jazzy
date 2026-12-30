cmake_minimum_required(VERSION 3.16)
project(dm_imu VERSION 1.0.0 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Threads REQUIRED)

# Core driver library (ROS-independent: CRC, protocol, RT utils, USB discovery, serial)
add_library(dm_imu_core SHARED
  src/dm_protocol.cpp
  src/rt_utils.cpp
  src/usb_serial_discovery.cpp
  src/dm_serial.cpp
)
target_include_directories(dm_imu_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(dm_imu_core PUBLIC Threads::Threads)

# ROS 2 node library
add_library(dm_imu_node_lib SHARED
  src/dm_imu_node.cpp
)
target_include_directories(dm_imu_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(dm_imu_node_lib PUBLIC dm_imu_core)
ament_target_dependencies(dm_imu_node_lib PUBLIC
  rclcpp
  sensor_msgs
  geometry_msgs
)

# Node executable
add_executable(dm_imu_node
  src/main.cpp
)
target_link_libraries(dm_imu_node PRIVATE dm_imu_node_lib)

install(TARGETS dm_imu_core dm_imu_node_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS dm_imu_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dm_imu test/test_dm_imu.cpp)
  if(TARGET test_dm_imu)
    target_link_libraries(test_dm_imu dm_imu_core dm_imu_node_lib util)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(dm_imu_core dm_imu_node_lib)
ament_export_dependencies(rclcpp sensor_msgs geometry_msgs)

ament_package()
