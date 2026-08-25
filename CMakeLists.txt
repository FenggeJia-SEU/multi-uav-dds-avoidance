# 设置项目支持的最低 CMake 版本。
# Visual Studio 2017 自带的 CMake 版本较旧，因此使用 3.8。
cmake_minimum_required(VERSION 3.8)

# 定义项目名称，并声明项目使用 C++。
project(multi_uav_dds LANGUAGES CXX)

# 统一使用 C++14，以兼容 VS2017 和 ZRDDS VS2015/VS2017 开发包。
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 控制是否编译真实的 ZRDDS 通信适配器。
# 当前阶段先使用 Mock 通信，因此默认关闭。
option(
    ENABLE_ZRDDS
    "Enable native ZRDDS adapter"
    OFF
)

# 创建当前阶段的主程序。
add_executable(
    multi_uav_dds
    apps/main.cpp
    src/communication/MockCommunication.cpp
    src/detection/CpaConflictDetector.cpp
)

# 将公共头文件目录提供给当前程序。
# 这样源代码可以使用 multi_uav/core/Types.hpp 的形式引用头文件。
target_include_directories(
    multi_uav_dds
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Pure avoidance algorithm library. It has no DDS/ZRDDS dependency.
add_library(
    multi_uav_avoidance
    STATIC
    src/avoidance/StopOnConflictPlanner.cpp
    src/avoidance/ApfPlanner.cpp
    src/avoidance/VelocityObstaclePlanner.cpp
    src/avoidance/OrcaPlanner.cpp
    src/avoidance/DelayAwareOrcaPlanner.cpp
)

target_include_directories(
    multi_uav_avoidance
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

enable_testing()

add_executable(test_avoidance tests/test_avoidance.cpp)
target_link_libraries(test_avoidance PRIVATE multi_uav_avoidance)
add_test(NAME test_avoidance COMMAND test_avoidance)

add_executable(test_orca tests/test_orca.cpp)
target_link_libraries(test_orca PRIVATE multi_uav_avoidance)
add_test(NAME test_orca COMMAND test_orca)

add_executable(test_delay_aware_orca tests/test_delay_aware_orca.cpp)
target_link_libraries(test_delay_aware_orca PRIVATE multi_uav_avoidance)
add_test(NAME test_delay_aware_orca COMMAND test_delay_aware_orca)

add_executable(test_orca_invariants tests/test_orca_invariants.cpp)
target_link_libraries(test_orca_invariants PRIVATE multi_uav_avoidance)
target_include_directories(
    test_orca_invariants
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/avoidance
)
add_test(NAME test_orca_invariants COMMAND test_orca_invariants)

add_executable(test_orca_closed_loop tests/test_orca_closed_loop.cpp)
target_link_libraries(test_orca_closed_loop PRIVATE multi_uav_avoidance)

# The closed-loop executable accepts its log directory as argv[1]. Keep all
# generated CSV trajectories in the build tree so CTest never dirties source.
set(CLOSED_LOOP_LOG_DIR "${CMAKE_CURRENT_BINARY_DIR}/closed_loop_logs")
file(MAKE_DIRECTORY "${CLOSED_LOOP_LOG_DIR}")
add_test(
    NAME test_orca_closed_loop
    COMMAND test_orca_closed_loop "${CLOSED_LOOP_LOG_DIR}"
)
