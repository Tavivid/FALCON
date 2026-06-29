cmake_minimum_required(VERSION 3.16)
project(pointcloud_sharing_system CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(pointcloud_sharing_system
  main.cpp
  coordinator_node.cpp
  jsonl_logger.cpp
  pointcloud_broker_node.cpp
  pointcloud_sharing_system.cpp
  utils.cpp
  vehicle_publisher_node.cpp
  vehicle_subscriber_node.cpp
)

if (MSVC)
  target_compile_options(pointcloud_sharing_system PRIVATE /W4)
else()
  target_compile_options(pointcloud_sharing_system PRIVATE -Wall -Wextra -Wpedantic)
endif()
