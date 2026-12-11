cmake_minimum_required(VERSION 3.8)
project(navbot_docker_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

# Reference map from the original lite3_ws (office). Copy into
# data/localization/ (or map a fresh one) to use with static navigation.
install(DIRECTORY map
  DESTINATION share/${PROJECT_NAME})

ament_package()
