cmake_minimum_required(VERSION 3.8)
project(navbot_docker_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_package()
