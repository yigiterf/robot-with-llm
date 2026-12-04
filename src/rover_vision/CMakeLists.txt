cmake_minimum_required(VERSION 3.8)
project(rover_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(color_detector src/color_detector.cpp)

ament_target_dependencies(color_detector
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
)

target_link_libraries(color_detector
  ${OpenCV_LIBS}
  nlohmann_json::nlohmann_json
)

install(TARGETS
  color_detector
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
