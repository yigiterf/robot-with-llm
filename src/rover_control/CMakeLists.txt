cmake_minimum_required(VERSION 3.8)
project(rover_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(motion_controller src/motion_controller.cpp)

ament_target_dependencies(motion_controller
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  tf2
)

target_link_libraries(motion_controller
  nlohmann_json::nlohmann_json
)

install(TARGETS
  motion_controller
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
