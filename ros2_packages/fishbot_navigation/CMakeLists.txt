cmake_minimum_required(VERSION 3.8)
project(fishbot_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config behavior_trees rviz
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/nav_velocity_guard
  DESTINATION lib/${PROJECT_NAME})

ament_package()
