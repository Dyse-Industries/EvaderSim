cmake_minimum_required(VERSION 3.8)
project(evader_companion)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config foxglove DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/env_check.py DESTINATION lib/${PROJECT_NAME} RENAME env_check)
install(PROGRAMS scripts/evasion_sw.py DESTINATION lib/${PROJECT_NAME} RENAME evasion_sw)
ament_package()
