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
    ON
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

# ------------------------------------------------------------
# ZRDDS 2.5.0 配置
# ------------------------------------------------------------
if(ENABLE_ZRDDS)

    # 当前安装的是 Windows x64、VS2015 运行库。
    if(NOT WIN32)
        message(FATAL_ERROR "ZRDDS is currently configured only for Windows.")
    endif()

    if(NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
        message(FATAL_ERROR "ZRDDS requires the x64 build configuration.")
    endif()

    # 从 Windows 系统环境变量读取 ZRDDS 安装位置。
    if("$ENV{ZRDDS_HOME}" STREQUAL "")
        message(FATAL_ERROR
            "ZRDDS_HOME is not set. "
            "Expected: D:/ZRDDS/ZRDDS-2.5.0"
        )
    endif()

    # 将 Windows 路径转换为 CMake 可以稳定识别的形式。
    file(
        TO_CMAKE_PATH
        "$ENV{ZRDDS_HOME}"
        ZRDDS_HOME_DIR
    )

    set(
        ZRDDS_CORE_INCLUDE_DIR
        "${ZRDDS_HOME_DIR}/include/ZRDDSCoreInterface"
    )

    set(
        ZRDDS_CPP_INCLUDE_DIR
        "${ZRDDS_HOME_DIR}/include/CPlusPlusInterface"
    )

    set(
        ZRDDS_LIBRARY_DIR
        "${ZRDDS_HOME_DIR}/lib"
    )

    # 检查关键目录是否存在。
    if(NOT EXISTS "${ZRDDS_CORE_INCLUDE_DIR}")
        message(FATAL_ERROR
            "ZRDDS core include directory not found: "
            "${ZRDDS_CORE_INCLUDE_DIR}"
        )
    endif()

    if(NOT EXISTS "${ZRDDS_CPP_INCLUDE_DIR}")
        message(FATAL_ERROR
            "ZRDDS C++ include directory not found: "
            "${ZRDDS_CPP_INCLUDE_DIR}"
        )
    endif()

    if(NOT EXISTS "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib")
        message(FATAL_ERROR
            "ZRDDS Debug library was not found."
        )
    endif()

    if(NOT EXISTS "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib")
        message(FATAL_ERROR
            "ZRDDS Release library was not found."
        )
    endif()

    # 导入 ZRDDS 头文件。
    target_include_directories(
        multi_uav_dds
        PRIVATE
        "${ZRDDS_CORE_INCLUDE_DIR}"
        "${ZRDDS_CPP_INCLUDE_DIR}"
    )

    # 使用 ZRDDS C++ 动态接口。
    target_compile_definitions(
        multi_uav_dds
        PRIVATE
        _ZRDDSCPPINTERFACE
        _ZRDDSDLLIMPORT
    )

    # Debug 和 Release 分别链接对应的动态导入库。
    target_link_libraries(
        multi_uav_dds
        PRIVATE
        debug
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
        optimized
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
    )

    # 构建结束后，将 Debug 和 Release DLL 复制到 exe 所在目录。
    add_custom_command(
        TARGET multi_uav_dds
        POST_BUILD
        COMMAND
            ${CMAKE_COMMAND} -E copy_if_different
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.dll"
            "$<TARGET_FILE_DIR:multi_uav_dds>"
        COMMENT
            "Copying ZRDDS runtime DLLs"
    )

    message(STATUS "ZRDDS support enabled")
    message(STATUS "ZRDDS_HOME: ${ZRDDS_HOME_DIR}")

endif()

# ------------------------------------------------------------
# CPA conflict detector automated tests
# ------------------------------------------------------------
include(CTest)

# BUILD_TESTING由CTest提供，可以在需要时关闭测试构建。
if(BUILD_TESTING)
    # 并发缓存测试需要标准线程库。
    find_package(Threads REQUIRED)

    # 创建独立的CPA冲突检测测试程序。
    # 测试程序不依赖Mock通信或ZRDDS，只验证检测算法本身。
    add_executable(
        cpa_conflict_detector_tests
        tests/CpaConflictDetectorTests.cpp
        src/detection/CpaConflictDetector.cpp
    )

    # 提供项目公共头文件目录。
    target_include_directories(
        cpa_conflict_detector_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    # 将测试程序注册到CTest。
    add_test(
        NAME cpa_conflict_detector_tests
        COMMAND cpa_conflict_detector_tests
    )

	 # 创建无人机状态缓存自动测试程序。
    add_executable(
        uav_state_cache_tests
        tests/UavStateCacheTests.cpp
        src/detection/UavStateCache.cpp
    )

    target_include_directories(
        uav_state_cache_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    # 将状态缓存测试注册到CTest。
    add_test(
        NAME uav_state_cache_tests
        COMMAND uav_state_cache_tests
    )

	    # 创建批量冲突检测服务自动测试程序。
    # 该测试验证状态缓存与CPA检测器之间的组合逻辑。
    add_executable(
        conflict_detection_service_tests
        tests/ConflictDetectionServiceTests.cpp
        src/detection/ConflictDetectionService.cpp
		src/detection/ConstantVelocityStateProjector.cpp
        src/detection/UavStateCache.cpp
        src/detection/CpaConflictDetector.cpp
    )

    target_include_directories(
        conflict_detection_service_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    # 将批量冲突检测服务测试注册到CTest。
    add_test(
        NAME conflict_detection_service_tests
        COMMAND conflict_detection_service_tests
    )

	    # 创建恒速状态时间对齐自动测试程序。
    add_executable(
        state_time_alignment_tests
        tests/StateTimeAlignmentTests.cpp
        src/detection/ConstantVelocityStateProjector.cpp
    )

    target_include_directories(
        state_time_alignment_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    # 将时间对齐测试注册到CTest。
    add_test(
        NAME state_time_alignment_tests
        COMMAND state_time_alignment_tests
    )

	    # 创建无人机状态缓存并发压力测试程序。
    add_executable(
        uav_state_cache_concurrency_tests
        tests/UavStateCacheConcurrencyTests.cpp
        src/detection/UavStateCache.cpp
    )

    target_include_directories(
        uav_state_cache_concurrency_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(
        uav_state_cache_concurrency_tests
        PRIVATE
        Threads::Threads
    )

    # 将缓存并发压力测试注册到CTest。
    add_test(
        NAME uav_state_cache_concurrency_tests
        COMMAND uav_state_cache_concurrency_tests
    )

	    # 创建冲突检测配置与非法输入鲁棒性测试。
    add_executable(
        detection_robustness_tests
        tests/DetectionRobustnessTests.cpp
        src/detection/CpaConflictDetector.cpp
        src/detection/UavStateCache.cpp
    )

    target_include_directories(
        detection_robustness_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(
        detection_robustness_tests
        PRIVATE
        Threads::Threads
    )

    add_test(
        NAME detection_robustness_tests
        COMMAND detection_robustness_tests
    )

	    # 创建原子无人机状态快照测试。
    add_executable(
        uav_state_snapshot_tests
        tests/UavStateSnapshotTests.cpp
        src/detection/UavStateCache.cpp
    )

    target_include_directories(
        uav_state_snapshot_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(
        uav_state_snapshot_tests
        PRIVATE
        Threads::Threads
    )

    add_test(
        NAME uav_state_snapshot_tests
        COMMAND uav_state_snapshot_tests
    )

	# 创建通信延迟补偿效果评估程序。
    add_executable(
        delay_compensation_evaluation_tests
        tests/DelayCompensationEvaluationTests.cpp
        src/detection/ConflictDetectionService.cpp
        src/detection/ConstantVelocityStateProjector.cpp
        src/detection/CpaConflictDetector.cpp
        src/detection/UavStateCache.cpp
    )

    target_include_directories(
        delay_compensation_evaluation_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(
        delay_compensation_evaluation_tests
        PRIVATE
        Threads::Threads
    )

    add_test(
        NAME delay_compensation_evaluation_tests
        COMMAND delay_compensation_evaluation_tests
    )

endif()