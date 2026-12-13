cmake_minimum_required(VERSION 3.8)
project(prometheus_pid)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(prometheus_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(position_pid STATIC src/position_pid.cpp)
target_compile_features(position_pid PUBLIC cxx_std_17)
target_include_directories(position_pid PUBLIC include)
target_link_libraries(position_pid PUBLIC Eigen3::Eigen)

add_executable(position_controller src/position_controller.cpp)
target_link_libraries(position_controller position_pid)
ament_target_dependencies(position_controller geometry_msgs prometheus_msgs rclcpp sensor_msgs std_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_position_pid test/test_position_pid.cpp)
  target_link_libraries(test_position_pid position_pid)
endif()

install(TARGETS position_controller DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE UPSTREAM.md DESTINATION share/${PROJECT_NAME})
ament_package()
