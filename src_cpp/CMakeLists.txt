# 设置 cmake 版本
cmake_minimum_required(VERSION 3.16)
# 定义项目名称
project(handeye_calib)

# 设置 C++ 标准（g++ 9 亦可编译，兼容 std::filesystem）
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 寻找 PCL 库并包含头文件目录（同时提供 Eigen 头文件路径）
find_package(PCL 1.12 REQUIRED COMPONENTS common)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# 添加可执行文件
add_executable(handeye_calib main.cpp handeye_calib.cpp)

target_link_libraries(handeye_calib ${PCL_LIBRARIES})

# std::thread / std::async 需要链接 pthread
find_package(Threads REQUIRED)
target_link_libraries(handeye_calib Threads::Threads)

# g++ < 9.1 的 std::filesystem 需要单独链接 stdc++fs
if (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9.1)
    target_link_libraries(handeye_calib stdc++fs)
endif()
