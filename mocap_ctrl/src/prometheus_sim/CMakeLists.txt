cmake_minimum_required(VERSION 3.8)
project(prometheus_sim)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/sitl_bridge
  scripts/demo
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
