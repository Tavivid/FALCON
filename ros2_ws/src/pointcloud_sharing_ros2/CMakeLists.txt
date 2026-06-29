cmake_minimum_required(VERSION 3.16)
project(pointcloud_sharing_ros2 CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(pointcloud_sharing_ros2_common INTERFACE)
target_include_directories(pointcloud_sharing_ros2_common INTERFACE include)

add_executable(vehicle_publisher_ros2 src/vehicle_publisher_ros2.cpp)
target_link_libraries(vehicle_publisher_ros2 pointcloud_sharing_ros2_common)
ament_target_dependencies(vehicle_publisher_ros2 rclcpp std_msgs sensor_msgs)

add_executable(coordinator_broker_ros2 src/coordinator_broker_ros2.cpp)
target_link_libraries(coordinator_broker_ros2 pointcloud_sharing_ros2_common)
ament_target_dependencies(coordinator_broker_ros2 rclcpp std_msgs sensor_msgs)

add_executable(vehicle_subscriber_ros2 src/vehicle_subscriber_ros2.cpp)
target_link_libraries(vehicle_subscriber_ros2 pointcloud_sharing_ros2_common)
ament_target_dependencies(vehicle_subscriber_ros2 rclcpp std_msgs sensor_msgs)

install(TARGETS
  vehicle_publisher_ros2
  coordinator_broker_ros2
  vehicle_subscriber_ros2
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
