cmake_minimum_required(VERSION 3.16)
project(ackermann_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY models worlds urdf DESTINATION share/${PROJECT_NAME})
ament_package()

