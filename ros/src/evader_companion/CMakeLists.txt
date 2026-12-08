cmake_minimum_required(VERSION 3.8)
project(evader_companion)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config perspectives foxglove DESTINATION share/${PROJECT_NAME})

ament_package()
