cmake_minimum_required(VERSION 3.16)
project(ackermann_chassis VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(ackermann_chassis src/kinematics.cpp src/chassis_controller.cpp)
add_library(ackermann_chassis::ackermann_chassis ALIAS ackermann_chassis)
target_include_directories(ackermann_chassis PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_features(ackermann_chassis PUBLIC cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ackermann_chassis PRIVATE -Wall -Wextra -Wpedantic)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(test_kinematics tests/test_kinematics.cpp)
    target_link_libraries(test_kinematics PRIVATE ackermann_chassis::ackermann_chassis)
    add_test(NAME ackermann_kinematics COMMAND test_kinematics)

    add_executable(test_controller tests/test_controller.cpp)
    target_link_libraries(test_controller PRIVATE ackermann_chassis::ackermann_chassis)
    add_test(NAME ackermann_controller COMMAND test_controller)
endif()


find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
    install(DIRECTORY include/ DESTINATION include)
    install(TARGETS ackermann_chassis EXPORT export_ackermann_chassis
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
    ament_export_targets(export_ackermann_chassis HAS_LIBRARY_TARGET NAMESPACE ackermann_chassis::)
    ament_package()
endif()
