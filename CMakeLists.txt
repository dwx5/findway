cmake_minimum_required(VERSION 3.10)
project(findway)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

# 正向运动学可执行文件
add_executable(main main.cpp)
target_link_libraries(main Eigen3::Eigen)

# 逆向运动学可执行文件
add_executable(reverse reverse.cpp)
target_link_libraries(reverse Eigen3::Eigen)