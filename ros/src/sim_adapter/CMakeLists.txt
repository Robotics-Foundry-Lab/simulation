cmake_minimum_required(VERSION 3.16)
project(sim_adapter)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(image_transport REQUIRED)

add_executable(sim_adapter src/sim_adapter.cpp)
target_include_directories(sim_adapter PRIVATE include)
ament_target_dependencies(sim_adapter rclcpp sensor_msgs geometry_msgs tf2_ros image_transport)

add_executable(scan_mask_standin src/scan_mask_standin.cpp)
ament_target_dependencies(scan_mask_standin rclcpp sensor_msgs)

install(TARGETS sim_adapter scan_mask_standin DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_models test/test_models.cpp)
  target_include_directories(test_models PRIVATE include)
endif()

ament_package()
