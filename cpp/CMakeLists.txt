cmake_minimum_required(VERSION 3.16)
project(mirobot_kinematics CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED NO_MODULE)

add_executable(hello_eigen hello_eigen.cpp)
target_link_libraries(hello_eigen Eigen3::Eigen)
