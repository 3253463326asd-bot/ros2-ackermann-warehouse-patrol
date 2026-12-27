cmake_minimum_required(VERSION 3.16)
project(ackermann_perception)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/perception_node scripts/fused_odom DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES ../../maps/warehouse.json ../../maps/warehouse.yaml ../../maps/warehouse.pgm
    ../../maps/inspection_lab_geometry.json ../../maps/inspection_lab.pgm
    ../../maps/inspection_lab.yaml DESTINATION share/${PROJECT_NAME}/maps)
ament_package()
