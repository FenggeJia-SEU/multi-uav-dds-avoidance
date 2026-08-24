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
 "src/monitoring/csv_logger.cpp" "tests/test_mock_logger.cpp")

# 将公共头文件目录提供给当前程序。
# 这样源代码可以使用 multi_uav/core/Types.hpp 的形式引用头文件。
target_include_directories(
    multi_uav_dds
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# 注册测试程序：test_mock_logger
add_executable(test_mock_logger
    tests/test_mock_logger.cpp
    src/monitoring/csv_logger.cpp
)

# 包含头文件路径
target_include_directories(test_mock_logger PRIVATE 
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)