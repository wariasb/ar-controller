cmake_minimum_required(VERSION 3.10)
project(controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ar_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(controller_node src/main.cpp)
ament_target_dependencies(controller_node rclcpp std_msgs nav_msgs ar_interfaces)
target_include_directories(controller_node SYSTEM PRIVATE ${EIGEN3_INCLUDE_DIRS})

install(TARGETS controller_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
