cmake_minimum_required(VERSION 3.8)

project(multi_uav_dds LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ENABLE_ZRDDS "Enable native ZRDDS adapter" OFF)

add_executable(multi_uav_dds
    apps/main.cpp
)