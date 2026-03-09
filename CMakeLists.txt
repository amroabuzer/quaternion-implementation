cmake_minimum_required(VERSION 3.15)
project(
    Quaternion 
    VERSION 1.0 
    DESCRIPTION "my quaternion implementation"
    LANGUAGES CXX)

set(EIGEN_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/dependencies/eigen-5.0.1)
add_executable(main src/main.cpp src/quaternion.cpp)
target_include_directories(main PRIVATE ${EIGEN_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/src)