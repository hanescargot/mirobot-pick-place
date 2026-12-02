cmake_minimum_required(VERSION 3.16)
project(mirobot_kinematics CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Eigen 3.4를 ~/.local 에 설치해 둠 (Homebrew가 Command Line Tools 문제로 실패해서)
list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")
find_package(Eigen3 REQUIRED NO_MODULE)

add_executable(hello_eigen hello_eigen.cpp)
target_link_libraries(hello_eigen Eigen3::Eigen)

add_executable(fk_6axis fk_6axis.cpp)
target_link_libraries(fk_6axis Eigen3::Eigen)
