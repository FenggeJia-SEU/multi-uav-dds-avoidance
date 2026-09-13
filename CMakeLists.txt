# Minimum CMake version compatible with the project's Visual Studio 2017 setup.
cmake_minimum_required(VERSION 3.8)
set(CMAKE_SYSTEM_VERSION 10.0.19041.0 CACHE STRING "Windows SDK Version" FORCE)
project(multi_uav_dds LANGUAGES CXX)

# 如果是 MSVC 编译器，在编译所有文件前强制预包含指令集头文件
if (MSVC)
    # 针对 MSVC 强制在所有编译单元前包含 <intrin.h> 和 <immintrin.h>
    # 注意：移除全局 /bigobj，避免误用于不需要的目标
    add_compile_options(/FI"intrin.h" /FI"immintrin.h")
    
    # 确保使能 SSE2 及以上指令集
    if (CMAKE_SIZEOF_VOID_P EQUAL 8)
        # x64 默认开启 SSE2，可追加 AVX 避免低版本 MSVC 展开指令缺陷
        add_compile_options(/arch:AVX)
    endif()
endif()

# Keep compatibility with Visual Studio 2017 and the ZRDDS VS2015/VS2017 libraries.
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(
    ENABLE_ZRDDS
    "Enable native ZRDDS adapter"
    ON
)

option(
    ENABLE_ROS2_VENDOR_MISSION_SINK
    "Build the optional PR10 ROS 2 vendor mission transport sink"
    OFF
)

# 创建当前阶段的主程序。
add_executable(multi_uav_dds
    apps/main.cpp
    src/communication/MockCommunication.cpp
    src/detection/CpaConflictDetector.cpp
    src/monitoring/csv_logger.cpp
    src/monitoring/system_monitor_node.cpp
)

target_include_directories(
    multi_uav_dds
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
    multi_uav_dds
    PRIVATE
    multi_uav_application
)

# Reusable, transport-neutral measured-leader formation guidance.
add_library(multi_uav_formation STATIC
    src/formation/FormationController.cpp
    src/formation/FormationFollower.cpp)
target_include_directories(multi_uav_formation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
add_executable(formation_controller_demo examples/formation_controller_demo.cpp
    src/communication/MockCommunication.cpp)
target_link_libraries(formation_controller_demo PRIVATE multi_uav_formation)

# Transport-neutral surveyed sand-table map and road-patrol planner.
add_library(multi_uav_environment STATIC
    src/environment/EnvironmentMapCatalog.cpp
    src/environment/SandTableRoadNetwork.cpp)
target_include_directories(multi_uav_environment PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Transport-neutral vision orchestration. Inference runtimes are injected
# through IObjectDetector and therefore do not impose OpenCV/ONNX dependencies.
add_library(multi_uav_vision STATIC
    src/vision/VisionNode.cpp)
target_include_directories(multi_uav_vision PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Transport-neutral camera projection and dynamic ground-obstacle constraint.
# The module consumes core business types only; it has no DDS, model-runtime,
# map, simulator or flight-controller dependency.
add_library(multi_uav_perception STATIC
    src/perception/PerceptionObstacleFusion.cpp
    src/perception/PerceptionObstacleAvoidance.cpp)
target_include_directories(multi_uav_perception PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Bounded motion-history world model. It consumes core UAV states only and has
# no DDS, visualization, simulator or flight-controller dependency.
add_library(multi_uav_prediction STATIC
    src/prediction/TrajectoryWorldModel.cpp)
target_include_directories(multi_uav_prediction PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Pure avoidance algorithm library. It has no DDS/ZRDDS dependency.
add_library(
    multi_uav_avoidance
    STATIC
    src/avoidance/AvoidanceService.cpp
    src/avoidance/StopOnConflictPlanner.cpp
    src/avoidance/ApfPlanner.cpp
    src/avoidance/VelocityObstaclePlanner.cpp
    src/avoidance/OrcaPlanner.cpp
    src/avoidance/DelayAwareOrcaPlanner.cpp
    src/avoidance/PredictionAssistedAvoidancePlanner.cpp
)

target_include_directories(
    multi_uav_avoidance
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
    multi_uav_avoidance
    PUBLIC
    multi_uav_prediction
)

# Transport-neutral application orchestration layer.
add_library(
    multi_uav_application
    STATIC
    src/application/AvoidanceApplication.cpp
    src/application/CollisionAlertApplication.cpp
    src/application/CommunicationCollisionAlertSink.cpp
    src/application/CommunicationCommandSink.cpp
    src/application/CommunicationMissionCommandSink.cpp
    src/application/CommunicationMissionCommandSource.cpp
    src/application/DetectionCollisionAlertPipeline.cpp
    src/application/DetectionReportSource.cpp
    src/application/MissionCommandApplication.cpp
    src/application/PreferredVelocitySource.cpp
    src/application/RealUavAvoidanceNode.cpp
    src/application/RealUavTaskGuidance.cpp
    src/application/StateReceiveStatisticsForwarder.cpp
    src/application/SystemStatusMonitoringPipeline.cpp
    src/application/UavStateIngestionService.cpp
)

add_library(
    multi_uav_detection
    STATIC
    src/detection/ConflictDetectionService.cpp
    src/detection/ConstantVelocityStateProjector.cpp
    src/detection/CpaConflictDetector.cpp
    src/detection/UavStateCache.cpp
)

# Reviewed initial-flight safety distances and mappings. Algorithm defaults
# remain unchanged so simulation and comparison baselines stay reproducible.
add_library(
    multi_uav_safety
    STATIC
    src/safety/RealUavSafetyProfile.cpp
)

target_include_directories(
    multi_uav_safety
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
    multi_uav_safety
    PUBLIC
    multi_uav_avoidance
    multi_uav_detection
)

target_include_directories(
    multi_uav_detection
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_include_directories(
    multi_uav_application
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Formation/avoidance composition is isolated so the PR1 controller and native
# FormationCommand transport targets retain their original link surface.
add_library(multi_uav_formation_fusion STATIC
    src/formation/FormationAvoidanceCoordinator.cpp)
target_include_directories(multi_uav_formation_fusion PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(multi_uav_formation_fusion PUBLIC
    multi_uav_formation multi_uav_avoidance multi_uav_detection)

target_link_libraries(
    multi_uav_application
    PUBLIC
    multi_uav_avoidance
    multi_uav_detection
    multi_uav_formation
    multi_uav_perception
    multi_uav_safety
)

# 与具体通信中间件无关的系统健康监控应用层。
add_library(
    multi_uav_monitoring
    STATIC
    src/monitoring/SystemStatusDataCollector.cpp
    src/monitoring/SystemStatusMonitoringApplication.cpp
    src/monitoring/CommunicationSystemStatusSink.cpp
    src/monitoring/csv_logger.cpp
    src/monitoring/system_monitor_node.cpp
)

# Transport-neutral, read-only JSON projection used by the visualization
# gateway. The library has no HTTP, Python or DDS SDK dependency.
add_library(
    multi_uav_visualization
    STATIC
    src/visualization/VisualizationSnapshot.cpp
)

target_include_directories(
    multi_uav_visualization
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(multi_uav_visualization PUBLIC multi_uav_prediction)

target_include_directories(
    multi_uav_monitoring
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# 状态摄取服务需要把同一批 UAV_STATE 同时写入检测缓存和监控采集器。
target_link_libraries(
    multi_uav_application
    PUBLIC
    multi_uav_monitoring
)
# 与具体通信中间件无关的仿真模块。
# 本目标不启动 ZRDDS Runtime，因此不需要 configure_zrdds_license()。
add_library(
    multi_uav_simulation
    STATIC
    src/simulation/KinematicSimulator.cpp
    src/simulation/FaultInjectingCommunication.cpp
    src/simulation/SimulationFleet.cpp
    src/simulation/SimulationUavAdapter.cpp
    src/simulation/SimulationUavNode.cpp
    src/simulation/ScenarioFactory.cpp
    src/simulation/AlgorithmSimulation.cpp
    src/simulation/FormationGuidance.cpp
    src/simulation/StateFaultChannel.cpp
)

target_include_directories(
    multi_uav_simulation
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
    multi_uav_simulation
    PUBLIC
    multi_uav_application
    multi_uav_formation_fusion
)

# Portable, deterministic check of the same controller used by the DDS demo.
add_executable(algorithm_simulation_benchmark
    examples/algorithm_simulation_benchmark.cpp src/communication/MockCommunication.cpp)
target_link_libraries(algorithm_simulation_benchmark PRIVATE multi_uav_simulation)

# Transport-neutral validation and safety policy for real-UAV UDP protocols.
# Platform-specific socket and ROS 2 I/O remain outside this library.
add_library(
    multi_uav_real_platform
    STATIC
    src/platform/RealUavUdpStateIngress.cpp
    src/platform/RealUavUdpObjectDetectionIngress.cpp
    src/platform/RealUavUdpCommandEgress.cpp
    src/platform/RealUavUdpCommandIngress.cpp
    src/platform/RealUavCommandForwarder.cpp
    src/platform/VendorMissionAdapter.cpp
)

target_include_directories(
    multi_uav_real_platform
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if(ENABLE_ROS2_VENDOR_MISSION_SINK)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(nav_msgs REQUIRED)

    add_library(
        multi_uav_vendor_mission_ros2
        STATIC
        src/platform/Ros2VendorMissionCommandSink.cpp
        src/platform/Ros2OdometryStateProvider.cpp
    )

    target_include_directories(
        multi_uav_vendor_mission_ros2
        PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(
        multi_uav_vendor_mission_ros2
        multi_uav_real_platform
    )

    ament_target_dependencies(
        multi_uav_vendor_mission_ros2
        rclcpp
        std_msgs
        nav_msgs
    )
endif()

# Raspberry Pi/POSIX UDP command ingress. This layer only receives and
# validates datagrams; it has no ROS 2, serial or flight-control output.
if(UNIX AND NOT WIN32)
    add_library(
        multi_uav_real_platform_posix
        STATIC
        src/platform/RealUavUdpCommandSocketReceiver.cpp
    )

    target_include_directories(
        multi_uav_real_platform_posix
        PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(
        multi_uav_real_platform_posix
        PUBLIC
        multi_uav_real_platform
    )

    add_executable(
        real_uav_udp_command_receiver_dry_run
        apps/real_uav_udp_command_receiver_dry_run.cpp
    )

    target_link_libraries(
        real_uav_udp_command_receiver_dry_run
        PRIVATE
        multi_uav_real_platform_posix
    )

    if(ENABLE_ROS2_VENDOR_MISSION_SINK)
        add_executable(
            real_uav_ros2_command_adapter
            apps/real_uav_ros2_command_adapter.cpp
        )

        target_link_libraries(
            real_uav_ros2_command_adapter
            multi_uav_real_platform_posix
            multi_uav_vendor_mission_ros2
        )

        ament_target_dependencies(
            real_uav_ros2_command_adapter
            rclcpp
            std_msgs
            nav_msgs
        )
    endif()
endif()

# Windows-only fixed UDP unicast output. The transport-neutral validation and
# retry layers remain in multi_uav_real_platform.
if(WIN32)
    add_library(
        multi_uav_real_platform_windows
        STATIC
        src/platform/RealUavUdpCommandSocketSender.cpp
    )

    target_include_directories(
        multi_uav_real_platform_windows
        PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(
        multi_uav_real_platform_windows
        PUBLIC
        multi_uav_real_platform
        ws2_32
    )
endif()

# Mock-only multi-node simulation demo. It remains buildable without ZRDDS.
add_executable(
    simulation_dds_demo
    examples/simulation_dds_demo.cpp
    src/communication/MockCommunication.cpp
)

target_link_libraries(
    simulation_dds_demo
    PRIVATE
    multi_uav_simulation
)

# ------------------------------------------------------------
# ZRDDS 2.5.0 configuration
# ------------------------------------------------------------
if(ENABLE_ZRDDS)

    target_sources(
        multi_uav_dds
        PRIVATE
        src/communication/ZrddsCommunication.cpp
        dds/generated/UavState.cpp
        dds/generated/UavStateTypeSupport.cpp
        dds/generated/AvoidanceCommand.cpp
        dds/generated/AvoidanceCommandTypeSupport.cpp
        dds/generated/CollisionAlert.cpp
        dds/generated/CollisionAlertTypeSupport.cpp
        dds/generated/MissionCommand.cpp
        dds/generated/MissionCommandTypeSupport.cpp
        dds/generated/SystemStatus.cpp
        dds/generated/SystemStatusTypeSupport.cpp
        dds/generated/FormationCommand.cpp
        dds/generated/FormationCommandTypeSupport.cpp
        dds/generated/EnvironmentMap.cpp
        dds/generated/EnvironmentMapTypeSupport.cpp
        dds/generated/ObjectDetection.cpp
        dds/generated/ObjectDetectionTypeSupport.cpp
    )

    # The currently installed package is Windows x64 with VS2015 libraries.
    if(NOT WIN32)
        message(FATAL_ERROR "ZRDDS is currently configured only for Windows.")
    endif()

    if(NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
        message(FATAL_ERROR "ZRDDS requires the x64 build configuration.")
    endif()

    # Read the ZRDDS installation location from the Windows environment.
    if("$ENV{ZRDDS_HOME}" STREQUAL "")
        message(FATAL_ERROR
            "ZRDDS_HOME is not set. "
            "Set it to your ZRDDS 2.5.0 installation root."
        )
    endif()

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

    target_include_directories(
        multi_uav_dds
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
        "${ZRDDS_CORE_INCLUDE_DIR}"
        "${ZRDDS_CPP_INCLUDE_DIR}"
    )

    target_compile_definitions(
        multi_uav_dds
        PRIVATE
        _ZRDDSCPPINTERFACE
        _ZRDDSDLLIMPORT
    )

    # LNK1163 / COFF 段过大仅在 MSVC 编译生成了海量 DDS 桩代码的目标时触发
    # 精确将 /bigobj 作用于 multi_uav_dds target，防止影响全局 MSVC 编译
    if (MSVC)
        target_compile_options(multi_uav_dds PRIVATE /bigobj)
    endif()

    target_link_libraries(
        multi_uav_dds
        PRIVATE
        debug
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
        optimized
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
    )

    add_custom_command(
        TARGET multi_uav_dds
        POST_BUILD
        COMMAND
            ${CMAKE_COMMAND} -E copy_if_different
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDScd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSC_VS2015.dll"
            "$<TARGET_FILE_DIR:multi_uav_dds>"
        COMMENT
            "Copying ZRDDS runtime DLLs"
    )


    # 统一 Licence 文件路径与存在性检查
	set(
         ZRDDS_LICENSE_FILE
         "${ZRDDS_HOME_DIR}/zrddslicence.lic"
    )
	if(NOT EXISTS "${ZRDDS_LICENSE_FILE}")
        message(WARNING
             "ZRDDS licence file not found: ${ZRDDS_LICENSE_FILE}. "
             "ZRDDS runtime targets may fail to start."
        )
    endif()

	# 封装统一的 Licence 部署 helper
    function(configure_zrdds_license TARGET_NAME)
        if(TARGET ${TARGET_NAME}
           AND EXISTS "${ZRDDS_LICENSE_FILE}")
            add_custom_command(
                TARGET ${TARGET_NAME}
                POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "${ZRDDS_LICENSE_FILE}"
                    "$<TARGET_FILE_DIR:${TARGET_NAME}>/zrddslicence.lic"
                COMMENT
                    "Deploying ZRDDS licence for target ${TARGET_NAME}"
            )
        endif()
    endfunction()

    configure_zrdds_license(multi_uav_dds)

    # Read-only DDS-to-NDJSON feed consumed by visualization/gateway.py.
    # It projects business payloads plus diagnostics for all eight DDS topics.
    add_executable(
        visualization_dds_feed
        apps/visualization_dds_feed.cpp
        src/communication/ZrddsCommunication.cpp
        dds/generated/UavState.cpp
        dds/generated/UavStateTypeSupport.cpp
        dds/generated/AvoidanceCommand.cpp
        dds/generated/AvoidanceCommandTypeSupport.cpp
        dds/generated/CollisionAlert.cpp
        dds/generated/CollisionAlertTypeSupport.cpp
        dds/generated/MissionCommand.cpp
        dds/generated/MissionCommandTypeSupport.cpp
        dds/generated/SystemStatus.cpp
        dds/generated/SystemStatusTypeSupport.cpp
        dds/generated/FormationCommand.cpp
        dds/generated/FormationCommandTypeSupport.cpp
        dds/generated/EnvironmentMap.cpp
        dds/generated/EnvironmentMapTypeSupport.cpp
        dds/generated/ObjectDetection.cpp
        dds/generated/ObjectDetectionTypeSupport.cpp
    )

    target_include_directories(
        visualization_dds_feed
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
        "${ZRDDS_CORE_INCLUDE_DIR}"
        "${ZRDDS_CPP_INCLUDE_DIR}"
    )

    target_compile_definitions(
        visualization_dds_feed
        PRIVATE
        _ZRDDSCPPINTERFACE
        _ZRDDSDLLIMPORT
    )

    if(MSVC)
        target_compile_options(visualization_dds_feed PRIVATE /bigobj)
    endif()

    target_link_libraries(
        visualization_dds_feed
        PRIVATE
        multi_uav_visualization
        multi_uav_perception
        multi_uav_prediction
        debug
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
        optimized
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
    )

    add_custom_command(
        TARGET visualization_dds_feed
        POST_BUILD
        COMMAND
            ${CMAKE_COMMAND} -E copy_if_different
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDScd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSC_VS2015.dll"
            "$<TARGET_FILE_DIR:visualization_dds_feed>"
        COMMENT
            "Copying ZRDDS runtime DLLs for visualization feed"
    )

    configure_zrdds_license(visualization_dds_feed)

    # Reuse the feed's adapter/generated sources, SDK settings and runtime deploy.
    # Individual tools still own their domain and output-boundary validation.
    function(add_visualization_dds_tool TARGET_NAME APP_SOURCE)
        get_target_property(FEED_SOURCES visualization_dds_feed SOURCES)
        list(REMOVE_ITEM FEED_SOURCES apps/visualization_dds_feed.cpp)
        add_executable(${TARGET_NAME} ${APP_SOURCE} ${FEED_SOURCES})
        get_target_property(FEED_INCLUDES visualization_dds_feed INCLUDE_DIRECTORIES)
        get_target_property(FEED_DEFINITIONS visualization_dds_feed COMPILE_DEFINITIONS)
        target_include_directories(${TARGET_NAME} PRIVATE ${FEED_INCLUDES})
        target_compile_definitions(${TARGET_NAME} PRIVATE ${FEED_DEFINITIONS})
        if(MSVC)
            target_compile_options(${TARGET_NAME} PRIVATE /bigobj)
        endif()
        target_link_libraries(${TARGET_NAME} PRIVATE multi_uav_visualization
            debug "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
            optimized "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib")
        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.dll"
                "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.dll"
                "${ZRDDS_LIBRARY_DIR}/ZRDDScd_VS2015.dll"
                "${ZRDDS_LIBRARY_DIR}/ZRDDSC_VS2015.dll"
                "$<TARGET_FILE_DIR:${TARGET_NAME}>")
        configure_zrdds_license(${TARGET_NAME})
    endfunction()
    add_visualization_dds_tool(visualization_dds_demo apps/visualization_dds_demo.cpp)
    add_visualization_dds_tool(algorithm_simulation_node apps/algorithm_simulation_node.cpp)
    target_link_libraries(algorithm_simulation_node PRIVATE multi_uav_simulation)
    # DDS-only mission/formation lease source for the three-aircraft runtime.
    # Flight output remains isolated in the separately gated UDP/ROS 2 path.
    add_visualization_dds_tool(real_uav_task_supervisor
        apps/real_uav_task_supervisor.cpp)
    add_visualization_dds_tool(environment_map_publisher
        apps/environment_map_publisher.cpp)
    target_link_libraries(environment_map_publisher PRIVATE multi_uav_environment)
    add_visualization_dds_tool(sand_table_patrol_simulation
        apps/sand_table_patrol_simulation.cpp)
    target_link_libraries(sand_table_patrol_simulation PRIVATE
        multi_uav_environment multi_uav_perception)
    add_visualization_dds_tool(vision_node apps/vision_node.cpp)
    target_link_libraries(vision_node PRIVATE multi_uav_vision)
    if(WIN32)
        add_visualization_dds_tool(real_uav_yolo_zrdds_bridge
            apps/real_uav_yolo_zrdds_bridge.cpp)
        target_link_libraries(real_uav_yolo_zrdds_bridge PRIVATE
            multi_uav_real_platform ws2_32)
    endif()

    # Read-only real UAV UDP state ingress. One process represents one UAV and
    # republishes only validated state through the existing ZRDDS adapter.
    add_executable(
        real_uav_udp_zrdds_bridge
        apps/real_uav_udp_zrdds_bridge.cpp
        src/communication/ZrddsCommunication.cpp
        dds/generated/UavState.cpp
        dds/generated/UavStateTypeSupport.cpp
        dds/generated/AvoidanceCommand.cpp
        dds/generated/AvoidanceCommandTypeSupport.cpp
        dds/generated/CollisionAlert.cpp
        dds/generated/CollisionAlertTypeSupport.cpp
        dds/generated/MissionCommand.cpp
        dds/generated/MissionCommandTypeSupport.cpp
        dds/generated/SystemStatus.cpp
        dds/generated/SystemStatusTypeSupport.cpp
        dds/generated/FormationCommand.cpp
        dds/generated/FormationCommandTypeSupport.cpp
        dds/generated/EnvironmentMap.cpp
        dds/generated/EnvironmentMapTypeSupport.cpp
        dds/generated/ObjectDetection.cpp
        dds/generated/ObjectDetectionTypeSupport.cpp
    )

    target_include_directories(
        real_uav_udp_zrdds_bridge
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
        "${ZRDDS_CORE_INCLUDE_DIR}"
        "${ZRDDS_CPP_INCLUDE_DIR}"
    )

    target_compile_definitions(
        real_uav_udp_zrdds_bridge
        PRIVATE
        _ZRDDSCPPINTERFACE
        _ZRDDSDLLIMPORT
    )

    if(MSVC)
        target_compile_options(real_uav_udp_zrdds_bridge PRIVATE /bigobj)
    endif()

    target_link_libraries(
        real_uav_udp_zrdds_bridge
        PRIVATE
        multi_uav_real_platform
        ws2_32
        debug
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
        optimized
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
    )

    add_custom_command(
        TARGET real_uav_udp_zrdds_bridge
        POST_BUILD
        COMMAND
            ${CMAKE_COMMAND} -E copy_if_different
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDScd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSC_VS2015.dll"
            "$<TARGET_FILE_DIR:real_uav_udp_zrdds_bridge>"
        COMMENT
            "Copying ZRDDS runtime DLLs for real UAV UDP bridge"
    )

    configure_zrdds_license(real_uav_udp_zrdds_bridge)

    # Command-path observation with production ZRDDS input and a console-only
    # sink. This target deliberately contains no UDP socket implementation.
    add_executable(
        real_uav_zrdds_command_dry_run
        apps/real_uav_zrdds_command_dry_run.cpp
        src/communication/ZrddsCommunication.cpp
        dds/generated/UavState.cpp
        dds/generated/UavStateTypeSupport.cpp
        dds/generated/AvoidanceCommand.cpp
        dds/generated/AvoidanceCommandTypeSupport.cpp
        dds/generated/CollisionAlert.cpp
        dds/generated/CollisionAlertTypeSupport.cpp
        dds/generated/MissionCommand.cpp
        dds/generated/MissionCommandTypeSupport.cpp
        dds/generated/SystemStatus.cpp
        dds/generated/SystemStatusTypeSupport.cpp
        dds/generated/FormationCommand.cpp
        dds/generated/FormationCommandTypeSupport.cpp
        dds/generated/EnvironmentMap.cpp
        dds/generated/EnvironmentMapTypeSupport.cpp
        dds/generated/ObjectDetection.cpp
        dds/generated/ObjectDetectionTypeSupport.cpp
    )

    target_include_directories(
        real_uav_zrdds_command_dry_run
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
        "${ZRDDS_CORE_INCLUDE_DIR}"
        "${ZRDDS_CPP_INCLUDE_DIR}"
    )

    target_compile_definitions(
        real_uav_zrdds_command_dry_run
        PRIVATE
        _ZRDDSCPPINTERFACE
        _ZRDDSDLLIMPORT
    )

    if(MSVC)
        target_compile_options(
            real_uav_zrdds_command_dry_run
            PRIVATE
            /bigobj
        )
    endif()

    target_link_libraries(
        real_uav_zrdds_command_dry_run
        PRIVATE
        multi_uav_real_platform
        debug
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
        optimized
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
    )

    add_custom_command(
        TARGET real_uav_zrdds_command_dry_run
        POST_BUILD
        COMMAND
            ${CMAKE_COMMAND} -E copy_if_different
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDScd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSC_VS2015.dll"
            "$<TARGET_FILE_DIR:real_uav_zrdds_command_dry_run>"
        COMMENT
            "Copying ZRDDS runtime DLLs for command dry run"
    )

    configure_zrdds_license(real_uav_zrdds_command_dry_run)

    # PR8 Windows real-UAV detection and avoidance node. It consumes UAV_STATE
    # and publishes DDS AVOIDANCE_COMMAND only; it contains no UDP or ROS 2 I/O.
    add_executable(
        real_uav_avoidance_node
        apps/real_uav_avoidance_node.cpp
        src/communication/ZrddsCommunication.cpp
        dds/generated/UavState.cpp
        dds/generated/UavStateTypeSupport.cpp
        dds/generated/AvoidanceCommand.cpp
        dds/generated/AvoidanceCommandTypeSupport.cpp
        dds/generated/CollisionAlert.cpp
        dds/generated/CollisionAlertTypeSupport.cpp
        dds/generated/MissionCommand.cpp
        dds/generated/MissionCommandTypeSupport.cpp
        dds/generated/SystemStatus.cpp
        dds/generated/SystemStatusTypeSupport.cpp
        dds/generated/FormationCommand.cpp
        dds/generated/FormationCommandTypeSupport.cpp
        dds/generated/EnvironmentMap.cpp
        dds/generated/EnvironmentMapTypeSupport.cpp
        dds/generated/ObjectDetection.cpp
        dds/generated/ObjectDetectionTypeSupport.cpp
    )

    target_include_directories(
        real_uav_avoidance_node
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
        "${ZRDDS_CORE_INCLUDE_DIR}"
        "${ZRDDS_CPP_INCLUDE_DIR}"
    )

    target_compile_definitions(
        real_uav_avoidance_node
        PRIVATE
        _ZRDDSCPPINTERFACE
        _ZRDDSDLLIMPORT
    )

    if(MSVC)
        target_compile_options(real_uav_avoidance_node PRIVATE /bigobj)
    endif()

    target_link_libraries(
        real_uav_avoidance_node
        PRIVATE
        multi_uav_application
        debug
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
        optimized
        "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
    )

    add_custom_command(
        TARGET real_uav_avoidance_node
        POST_BUILD
        COMMAND
            ${CMAKE_COMMAND} -E copy_if_different
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDScd_VS2015.dll"
            "${ZRDDS_LIBRARY_DIR}/ZRDDSC_VS2015.dll"
            "$<TARGET_FILE_DIR:real_uav_avoidance_node>"
        COMMENT "Copying ZRDDS runtime DLLs for real-UAV avoidance node"
    )

    configure_zrdds_license(real_uav_avoidance_node)

    # PR9 Windows ZRDDS command reader with one fixed, connected UDP unicast
    # destination. Unlike the dry-run observer above, this target opens a
    # socket only after all required endpoint arguments are supplied.
    if(WIN32)
        add_executable(
            real_uav_zrdds_udp_command_sender
            apps/real_uav_zrdds_udp_command_sender.cpp
            src/communication/ZrddsCommunication.cpp
            dds/generated/UavState.cpp
            dds/generated/UavStateTypeSupport.cpp
            dds/generated/AvoidanceCommand.cpp
            dds/generated/AvoidanceCommandTypeSupport.cpp
            dds/generated/CollisionAlert.cpp
            dds/generated/CollisionAlertTypeSupport.cpp
            dds/generated/MissionCommand.cpp
            dds/generated/MissionCommandTypeSupport.cpp
            dds/generated/SystemStatus.cpp
            dds/generated/SystemStatusTypeSupport.cpp
            dds/generated/FormationCommand.cpp
            dds/generated/FormationCommandTypeSupport.cpp
            dds/generated/EnvironmentMap.cpp
            dds/generated/EnvironmentMapTypeSupport.cpp
            dds/generated/ObjectDetection.cpp
            dds/generated/ObjectDetectionTypeSupport.cpp
        )

        target_include_directories(
            real_uav_zrdds_udp_command_sender
            PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
            "${ZRDDS_CORE_INCLUDE_DIR}"
            "${ZRDDS_CPP_INCLUDE_DIR}"
        )

        target_compile_definitions(
            real_uav_zrdds_udp_command_sender
            PRIVATE
            _ZRDDSCPPINTERFACE
            _ZRDDSDLLIMPORT
        )

        if(MSVC)
            target_compile_options(
                real_uav_zrdds_udp_command_sender
                PRIVATE
                /bigobj
            )
        endif()

        target_link_libraries(
            real_uav_zrdds_udp_command_sender
            PRIVATE
            multi_uav_real_platform_windows
            debug
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
            optimized
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
        )

        add_custom_command(
            TARGET real_uav_zrdds_udp_command_sender
            POST_BUILD
            COMMAND
                ${CMAKE_COMMAND} -E copy_if_different
                "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.dll"
                "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.dll"
                "${ZRDDS_LIBRARY_DIR}/ZRDDScd_VS2015.dll"
                "${ZRDDS_LIBRARY_DIR}/ZRDDSC_VS2015.dll"
                "$<TARGET_FILE_DIR:real_uav_zrdds_udp_command_sender>"
            COMMENT "Copying ZRDDS runtime DLLs for real UDP command sender"
        )

        configure_zrdds_license(real_uav_zrdds_udp_command_sender)
    endif()

    message(STATUS "ZRDDS support enabled")
    message(STATUS "ZRDDS_HOME: ${ZRDDS_HOME_DIR}")

endif()

# ------------------------------------------------------------
# Automated tests
# ------------------------------------------------------------
include(CTest)

if(BUILD_TESTING)
    find_package(Threads REQUIRED)
    add_executable(real_uav_task_guidance_tests
        tests/RealUavTaskGuidanceTests.cpp)
    target_link_libraries(real_uav_task_guidance_tests PRIVATE
        multi_uav_application)
    add_test(NAME real_uav_task_guidance_tests
        COMMAND real_uav_task_guidance_tests)
    add_executable(real_uav_task_closed_loop_tests
        tests/RealUavTaskClosedLoopTests.cpp
        src/communication/MockCommunication.cpp)
    target_link_libraries(real_uav_task_closed_loop_tests PRIVATE
        multi_uav_application Threads::Threads)
    add_test(NAME real_uav_task_closed_loop_tests
        COMMAND real_uav_task_closed_loop_tests)
    add_executable(formation_controller_tests tests/FormationControllerTests.cpp)
    target_link_libraries(formation_controller_tests PRIVATE multi_uav_formation)
    add_test(NAME formation_controller_tests COMMAND formation_controller_tests)
    add_executable(formation_avoidance_coordinator_tests
        tests/FormationAvoidanceCoordinatorTests.cpp)
    target_link_libraries(formation_avoidance_coordinator_tests PRIVATE multi_uav_formation_fusion)
    add_test(NAME formation_avoidance_coordinator_tests
        COMMAND formation_avoidance_coordinator_tests)
    add_test(NAME formation_controller_closed_loop_tests COMMAND formation_controller_demo)
    add_executable(formation_communication_mock_tests tests/FormationCommunicationTests.cpp
        src/communication/MockCommunication.cpp)
    target_link_libraries(formation_communication_mock_tests PRIVATE multi_uav_formation Threads::Threads)
    add_test(NAME formation_communication_mock_tests COMMAND formation_communication_mock_tests)
    add_executable(formation_process_transport_tests tests/FormationProcessTransportTests.cpp
        src/communication/MockCommunication.cpp)
    target_link_libraries(formation_process_transport_tests PRIVATE multi_uav_formation Threads::Threads)
    add_test(NAME formation_process_transport_tests COMMAND formation_process_transport_tests)
    set_tests_properties(formation_process_transport_tests PROPERTIES TIMEOUT 45)
    add_executable(environment_map_communication_mock_tests
        tests/EnvironmentMapCommunicationTests.cpp
        src/communication/MockCommunication.cpp)
    target_link_libraries(environment_map_communication_mock_tests PRIVATE
        multi_uav_environment Threads::Threads)
    add_test(NAME environment_map_communication_mock_tests
        COMMAND environment_map_communication_mock_tests)
    add_executable(vision_node_tests
        tests/VisionNodeTests.cpp
        src/communication/MockCommunication.cpp)
    target_link_libraries(vision_node_tests PRIVATE
        multi_uav_vision Threads::Threads)
    add_test(NAME vision_node_tests COMMAND vision_node_tests)
    add_executable(object_detection_communication_mock_tests
        tests/ObjectDetectionCommunicationTests.cpp
        src/communication/MockCommunication.cpp)
    target_include_directories(object_detection_communication_mock_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(object_detection_communication_mock_tests PRIVATE
        Threads::Threads)
    add_test(NAME object_detection_communication_mock_tests
        COMMAND object_detection_communication_mock_tests)
    add_executable(perception_obstacle_fusion_tests
        tests/PerceptionObstacleFusionTests.cpp
        src/communication/MockCommunication.cpp)
    target_link_libraries(perception_obstacle_fusion_tests PRIVATE
        multi_uav_perception Threads::Threads)
    add_test(NAME perception_obstacle_fusion_tests
        COMMAND perception_obstacle_fusion_tests)
    add_executable(trajectory_world_model_tests
        tests/TrajectoryWorldModelTests.cpp)
    target_link_libraries(trajectory_world_model_tests PRIVATE
        multi_uav_prediction)
    add_test(NAME trajectory_world_model_tests
        COMMAND trajectory_world_model_tests)

    add_executable(prediction_assisted_avoidance_tests
        tests/PredictionAssistedAvoidanceTests.cpp)
    target_link_libraries(prediction_assisted_avoidance_tests PRIVATE
        multi_uav_avoidance)
    add_test(NAME prediction_assisted_avoidance_tests
        COMMAND prediction_assisted_avoidance_tests)
    add_executable(sand_table_road_patrol_tests
        tests/SandTableRoadPatrolTests.cpp)
    target_link_libraries(sand_table_road_patrol_tests PRIVATE
        multi_uav_environment multi_uav_perception)
    add_test(NAME sand_table_road_patrol_tests
        COMMAND sand_table_road_patrol_tests)
    if(ENABLE_ZRDDS)
        add_test(NAME sand_table_patrol_simulation_describe
            COMMAND sand_table_patrol_simulation --describe)
        set_tests_properties(sand_table_patrol_simulation_describe PROPERTIES
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:sand_table_patrol_simulation>")
        if(WIN32)
            add_test(NAME real_uav_yolo_zrdds_bridge_help
                COMMAND real_uav_yolo_zrdds_bridge --help)
            add_test(NAME real_uav_yolo_zrdds_bridge_rejects_invalid_domain
                COMMAND real_uav_yolo_zrdds_bridge --domain-id 231)
            add_test(NAME real_uav_udp_zrdds_bridge_rejects_invalid_domain
                COMMAND real_uav_udp_zrdds_bridge --domain-id 231)
            set_tests_properties(
                real_uav_yolo_zrdds_bridge_rejects_invalid_domain
                real_uav_udp_zrdds_bridge_rejects_invalid_domain
                PROPERTIES WILL_FAIL TRUE TIMEOUT 10)
            set_tests_properties(
                real_uav_yolo_zrdds_bridge_help
                real_uav_yolo_zrdds_bridge_rejects_invalid_domain
                PROPERTIES
                WORKING_DIRECTORY "$<TARGET_FILE_DIR:real_uav_yolo_zrdds_bridge>")
            set_tests_properties(
                real_uav_udp_zrdds_bridge_rejects_invalid_domain
                PROPERTIES
                WORKING_DIRECTORY "$<TARGET_FILE_DIR:real_uav_udp_zrdds_bridge>")
        endif()
        add_visualization_dds_tool(formation_communication_zrdds_integration_tests
            tests/FormationCommunicationTests.cpp)
        target_compile_definitions(formation_communication_zrdds_integration_tests PRIVATE FORMATION_USE_ZRDDS)
        target_link_libraries(formation_communication_zrdds_integration_tests PRIVATE multi_uav_formation Threads::Threads)
        add_test(NAME formation_communication_zrdds_integration_tests COMMAND formation_communication_zrdds_integration_tests)
        set_tests_properties(formation_communication_zrdds_integration_tests PROPERTIES
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:formation_communication_zrdds_integration_tests>"
            TIMEOUT 45 RUN_SERIAL TRUE)
        add_visualization_dds_tool(environment_map_communication_zrdds_integration_tests
            tests/EnvironmentMapCommunicationTests.cpp)
        target_compile_definitions(environment_map_communication_zrdds_integration_tests
            PRIVATE ENVIRONMENT_MAP_USE_ZRDDS)
        target_link_libraries(environment_map_communication_zrdds_integration_tests PRIVATE
            multi_uav_environment Threads::Threads)
        add_test(NAME environment_map_communication_zrdds_integration_tests
            COMMAND environment_map_communication_zrdds_integration_tests)
        set_tests_properties(environment_map_communication_zrdds_integration_tests PROPERTIES
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:environment_map_communication_zrdds_integration_tests>"
            TIMEOUT 90 RUN_SERIAL TRUE)
        add_visualization_dds_tool(object_detection_communication_zrdds_integration_tests
            tests/ObjectDetectionCommunicationTests.cpp)
        target_compile_definitions(object_detection_communication_zrdds_integration_tests
            PRIVATE OBJECT_DETECTION_USE_ZRDDS)
        target_link_libraries(object_detection_communication_zrdds_integration_tests PRIVATE
            Threads::Threads)
        add_test(NAME object_detection_communication_zrdds_integration_tests
            COMMAND object_detection_communication_zrdds_integration_tests)
        set_tests_properties(object_detection_communication_zrdds_integration_tests PROPERTIES
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:object_detection_communication_zrdds_integration_tests>"
            TIMEOUT 90 RUN_SERIAL TRUE)
        add_test(NAME vision_node_describe COMMAND vision_node --describe)
        set_tests_properties(vision_node_describe PROPERTIES
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:vision_node>")
    endif()


    add_executable(algorithm_simulation_tests tests/AlgorithmSimulationTests.cpp
        src/communication/MockCommunication.cpp)
    target_link_libraries(algorithm_simulation_tests PRIVATE multi_uav_simulation Threads::Threads)
    add_test(NAME algorithm_simulation_tests COMMAND algorithm_simulation_tests)

    add_executable(state_fault_simulation_tests tests/StateFaultSimulationTests.cpp
        src/communication/MockCommunication.cpp)
    target_link_libraries(state_fault_simulation_tests PRIVATE multi_uav_simulation Threads::Threads)
    add_test(NAME state_fault_simulation_tests COMMAND state_fault_simulation_tests)

    add_executable(formation_simulation_tests tests/FormationSimulationTests.cpp
        src/communication/MockCommunication.cpp)
    target_link_libraries(formation_simulation_tests PRIVATE multi_uav_simulation Threads::Threads)
    add_test(NAME formation_simulation_tests COMMAND formation_simulation_tests)

    add_executable(
        visualization_snapshot_tests
        tests/VisualizationSnapshotTests.cpp
    )

    target_link_libraries(
        visualization_snapshot_tests
        PRIVATE
        multi_uav_visualization
    )

    add_test(
        NAME visualization_snapshot_tests
        COMMAND visualization_snapshot_tests
    )

    add_executable(communication_diagnostics_tests tests/CommunicationDiagnosticsTests.cpp)
    target_link_libraries(communication_diagnostics_tests PRIVATE multi_uav_visualization Threads::Threads)
    add_test(NAME communication_diagnostics_tests COMMAND communication_diagnostics_tests)

    find_package(PythonInterp 3 QUIET)
    if(PYTHONINTERP_FOUND)
        add_test(
            NAME visualization_gateway_tests
            COMMAND
                "${PYTHON_EXECUTABLE}" -m unittest discover
                -s "${CMAKE_CURRENT_SOURCE_DIR}/visualization/tests"
                -p "test_*.py"
        )

        add_test(
            NAME ros2_udp_state_bridge_tests
            COMMAND
                "${CMAKE_COMMAND}" -E env
                "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}"
                "${PYTHON_EXECUTABLE}" -m unittest
                tools.test_ros2_udp_state_bridge
        )

        add_test(
            NAME real_uav_deployment_tests
            COMMAND
                "${CMAKE_COMMAND}" -E env
                "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}"
                "${PYTHON_EXECUTABLE}" -m unittest
                tools.test_real_uav_deployment
        )

        add_test(
            NAME visualization_gateway_demo_smoke
            COMMAND
                "${PYTHON_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/visualization/gateway.py"
                --once
                demo
        )
        set_tests_properties(
            visualization_gateway_demo_smoke
            PROPERTIES
            PASS_REGULAR_EXPRESSION
                "\\\"schema_version\\\":\\\"1.0\\\".*\\\"data_mode\\\":\\\"DEMO\\\""
        )
    else()
        message(WARNING
            "Python 3 was not found; visualization gateway tests are skipped.")
    endif()

    if(ENABLE_ZRDDS)
        add_test(NAME algorithm_simulation_node_help COMMAND algorithm_simulation_node --help)
        add_test(NAME algorithm_simulation_node_rejects_domain_80
            COMMAND algorithm_simulation_node --domain-id 80)
        set_tests_properties(algorithm_simulation_node_rejects_domain_80 PROPERTIES WILL_FAIL TRUE TIMEOUT 10)
        if(PYTHONINTERP_FOUND)
            add_test(NAME algorithm_simulation_native_dds
                COMMAND "${PYTHON_EXECUTABLE}"
                    "${CMAKE_CURRENT_SOURCE_DIR}/visualization/tests/native_algorithm_smoke.py"
                    --node "$<TARGET_FILE:algorithm_simulation_node>"
                    --feed "$<TARGET_FILE:visualization_dds_feed>"
                    --log-dir "${CMAKE_CURRENT_BINARY_DIR}/algorithm-native-evidence")
            # Four isolated native-DDS rounds: no avoidance, ORCA,
            # prediction-assisted ORCA, and controller-loss watchdog.
            set_tests_properties(algorithm_simulation_native_dds PROPERTIES TIMEOUT 280 RUN_SERIAL TRUE)
            add_test(NAME state_fault_native_dds
                COMMAND "${PYTHON_EXECUTABLE}"
                    "${CMAKE_CURRENT_SOURCE_DIR}/visualization/tests/native_fault_smoke.py"
                    --node "$<TARGET_FILE:algorithm_simulation_node>"
                    --feed "$<TARGET_FILE:visualization_dds_feed>"
                    --log-dir "${CMAKE_CURRENT_BINARY_DIR}/fault-native-evidence")
            set_tests_properties(state_fault_native_dds PROPERTIES TIMEOUT 340 RUN_SERIAL TRUE)
            foreach(formation_scenario formation-switch formation-recovery)
                add_test(NAME ${formation_scenario}_native_dds
                    COMMAND "${PYTHON_EXECUTABLE}"
                        "${CMAKE_CURRENT_SOURCE_DIR}/visualization/tests/native_formation_smoke.py"
                        --node "$<TARGET_FILE:algorithm_simulation_node>"
                        --feed "$<TARGET_FILE:visualization_dds_feed>"
                        --scenario ${formation_scenario}
                        --log-dir "${CMAKE_CURRENT_BINARY_DIR}/formation-native-evidence")
                set_tests_properties(${formation_scenario}_native_dds PROPERTIES TIMEOUT 210 RUN_SERIAL TRUE)
            endforeach()
        endif()
        add_test(
            NAME real_uav_avoidance_node_help
            COMMAND real_uav_avoidance_node --help
        )
        set_tests_properties(
            real_uav_avoidance_node_help
            PROPERTIES
            PASS_REGULAR_EXPRESSION "DDS AVOIDANCE_COMMAND output only"
            TIMEOUT 10
        )

        add_test(
            NAME real_uav_task_supervisor_help
            COMMAND real_uav_task_supervisor --help
        )
        set_tests_properties(
            real_uav_task_supervisor_help
            PROPERTIES
            PASS_REGULAR_EXPRESSION "DDS mission/formation leases only"
            TIMEOUT 10
        )

        add_test(
            NAME real_uav_task_supervisor_rejects_invalid_domain
            COMMAND real_uav_task_supervisor --domain-id 231
        )
        set_tests_properties(
            real_uav_task_supervisor_rejects_invalid_domain
            PROPERTIES WILL_FAIL TRUE TIMEOUT 10
        )

        add_test(
            NAME real_uav_avoidance_node_rejects_invalid_domain
            COMMAND real_uav_avoidance_node --domain-id 231
        )
        set_tests_properties(
            real_uav_avoidance_node_rejects_invalid_domain
            PROPERTIES WILL_FAIL TRUE TIMEOUT 10
        )

        add_test(
            NAME real_uav_avoidance_node_rejects_warning_below_floor
            COMMAND real_uav_avoidance_node
                --uav-id 3
                --horizontal-warning-m 1.499
        )
        set_tests_properties(
            real_uav_avoidance_node_rejects_warning_below_floor
            PROPERTIES
            WILL_FAIL TRUE
            TIMEOUT 10
        )

        add_test(
            NAME real_uav_avoidance_node_rejects_planning_below_floor
            COMMAND real_uav_avoidance_node
                --uav-id 3
                --minimum-planning-distance-m 0.999
        )
        set_tests_properties(
            real_uav_avoidance_node_rejects_planning_below_floor
            PROPERTIES
            WILL_FAIL TRUE
            TIMEOUT 10
        )

        add_visualization_dds_tool(visualization_dds_diagnostics_integration_tests
            tests/VisualizationDdsDiagnosticsIntegrationTests.cpp)
        add_test(NAME visualization_dds_diagnostics_integration_tests
            COMMAND visualization_dds_diagnostics_integration_tests)
        set_tests_properties(visualization_dds_diagnostics_integration_tests PROPERTIES
            WORKING_DIRECTORY "$<TARGET_FILE_DIR:visualization_dds_diagnostics_integration_tests>"
            TIMEOUT 45 RUN_SERIAL TRUE)
        add_test(NAME visualization_dds_demo_help COMMAND visualization_dds_demo --help)
        add_test(NAME visualization_dds_demo_rejects_domain_80
            COMMAND visualization_dds_demo --domain-id 80)
        set_tests_properties(visualization_dds_demo_rejects_domain_80 PROPERTIES WILL_FAIL TRUE TIMEOUT 10)
        add_test(NAME visualization_dds_feed_rejects_invalid_domain
            COMMAND visualization_dds_feed --domain-id 231)
        set_tests_properties(visualization_dds_feed_rejects_invalid_domain PROPERTIES WILL_FAIL TRUE TIMEOUT 10)

        add_test(
            NAME visualization_dds_feed_help
            COMMAND visualization_dds_feed --help
        )
        set_tests_properties(
            visualization_dds_feed_help
            PROPERTIES
            PASS_REGULAR_EXPRESSION "Read-only ZRDDS feed"
            TIMEOUT 10
        )

        add_test(
            NAME real_uav_zrdds_command_dry_run_help
            COMMAND real_uav_zrdds_command_dry_run --help
        )
        set_tests_properties(
            real_uav_zrdds_command_dry_run_help
            PROPERTIES
            PASS_REGULAR_EXPRESSION "DRY RUN ONLY"
            TIMEOUT 10
        )

        add_test(
            NAME real_uav_zrdds_command_dry_run_rejects_invalid_domain
            COMMAND real_uav_zrdds_command_dry_run --domain-id 231
        )
        set_tests_properties(
            real_uav_zrdds_command_dry_run_rejects_invalid_domain
            PROPERTIES WILL_FAIL TRUE TIMEOUT 10
        )

        add_test(
            NAME real_uav_zrdds_command_dry_run_smoke
            COMMAND real_uav_zrdds_command_dry_run
                --uav-id 4242001
                --max-horizontal-speed-mps 1.0
                --max-vertical-speed-mps 1.0
                --duration-ms 200
        )
        set_tests_properties(
            real_uav_zrdds_command_dry_run_smoke
            PROPERTIES
            PASS_REGULAR_EXPRESSION "Dry run stopped"
            TIMEOUT 30
        )

        add_test(
            NAME real_uav_zrdds_command_dry_run_rejects_missing_limits
            COMMAND real_uav_zrdds_command_dry_run --uav-id 3
        )
        set_tests_properties(
            real_uav_zrdds_command_dry_run_rejects_missing_limits
            PROPERTIES
            WILL_FAIL TRUE
            TIMEOUT 10
        )

        add_test(
            NAME real_uav_zrdds_command_dry_run_rejects_unsafe_timing
            COMMAND real_uav_zrdds_command_dry_run
                --uav-id 3
                --max-horizontal-speed-mps 1.0
                --max-vertical-speed-mps 1.0
                --max-age-ms 301
        )
        set_tests_properties(
            real_uav_zrdds_command_dry_run_rejects_unsafe_timing
            PROPERTIES
            WILL_FAIL TRUE
            TIMEOUT 10
        )

        if(WIN32)
            add_test(
                NAME real_uav_zrdds_udp_command_sender_help
                COMMAND real_uav_zrdds_udp_command_sender --help
            )
            set_tests_properties(
                real_uav_zrdds_udp_command_sender_help
                PROPERTIES
                PASS_REGULAR_EXPRESSION "REAL UDP OUTPUT ENABLED"
                TIMEOUT 10
            )

            add_test(
                NAME real_uav_zrdds_udp_command_sender_rejects_invalid_domain
                COMMAND real_uav_zrdds_udp_command_sender --domain-id 231
            )
            set_tests_properties(
                real_uav_zrdds_udp_command_sender_rejects_invalid_domain
                PROPERTIES WILL_FAIL TRUE TIMEOUT 10
            )

            add_test(
                NAME real_uav_zrdds_udp_command_sender_rejects_missing_config
                COMMAND real_uav_zrdds_udp_command_sender --uav-id 3
            )
            set_tests_properties(
                real_uav_zrdds_udp_command_sender_rejects_missing_config
                PROPERTIES
                WILL_FAIL TRUE
                TIMEOUT 10
            )

            add_test(
                NAME real_uav_zrdds_udp_command_sender_rejects_broadcast
                COMMAND real_uav_zrdds_udp_command_sender
                    --uav-id 3
                    --source-address 127.0.0.1
                    --destination-address 255.255.255.255
                    --destination-port 16003
                    --max-horizontal-speed-mps 1.0
                    --max-vertical-speed-mps 1.0
            )
            set_tests_properties(
                real_uav_zrdds_udp_command_sender_rejects_broadcast
                PROPERTIES
                WILL_FAIL TRUE
                TIMEOUT 10
            )

            add_test(
                NAME real_uav_zrdds_udp_command_sender_rejects_unsafe_timing
                COMMAND real_uav_zrdds_udp_command_sender
                    --uav-id 3
                    --source-address 127.0.0.1
                    --destination-address 127.0.0.1
                    --destination-port 16003
                    --max-horizontal-speed-mps 1.0
                    --max-vertical-speed-mps 1.0
                    --max-age-ms 301
            )
            set_tests_properties(
                real_uav_zrdds_udp_command_sender_rejects_unsafe_timing
                PROPERTIES
                WILL_FAIL TRUE
                TIMEOUT 10
            )
        endif()
    endif()

    add_executable(
        real_uav_udp_state_ingress_tests
        tests/RealUavUdpStateIngressTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        real_uav_udp_state_ingress_tests
        PRIVATE
        multi_uav_real_platform
        Threads::Threads
    )

    add_test(
        NAME real_uav_udp_state_ingress_tests
        COMMAND real_uav_udp_state_ingress_tests
    )

    add_executable(
        real_uav_udp_object_detection_ingress_tests
        tests/RealUavUdpObjectDetectionIngressTests.cpp
        src/communication/MockCommunication.cpp
    )
    target_link_libraries(
        real_uav_udp_object_detection_ingress_tests
        PRIVATE multi_uav_real_platform Threads::Threads
    )
    add_test(
        NAME real_uav_udp_object_detection_ingress_tests
        COMMAND real_uav_udp_object_detection_ingress_tests
    )

    add_executable(
        real_uav_udp_command_egress_tests
        tests/RealUavUdpCommandEgressTests.cpp
    )

    target_link_libraries(
        real_uav_udp_command_egress_tests
        PRIVATE
        multi_uav_real_platform
    )

    add_test(
        NAME real_uav_udp_command_egress_tests
        COMMAND real_uav_udp_command_egress_tests
    )

    add_executable(
        real_uav_udp_command_ingress_tests
        tests/RealUavUdpCommandIngressTests.cpp
    )

    target_link_libraries(
        real_uav_udp_command_ingress_tests
        PRIVATE
        multi_uav_real_platform
    )

    add_test(
        NAME real_uav_udp_command_ingress_tests
        COMMAND real_uav_udp_command_ingress_tests
    )

    add_executable(
        vendor_mission_adapter_tests
        tests/VendorMissionAdapterTests.cpp
    )

    target_link_libraries(
        vendor_mission_adapter_tests
        PRIVATE
        multi_uav_real_platform
    )

    add_test(
        NAME vendor_mission_adapter_tests
        COMMAND vendor_mission_adapter_tests
    )

    if(ENABLE_ROS2_VENDOR_MISSION_SINK)
        add_executable(
            ros2_vendor_mission_command_sink_tests
            tests/Ros2VendorMissionCommandSinkTests.cpp
        )

        target_link_libraries(
            ros2_vendor_mission_command_sink_tests
            multi_uav_vendor_mission_ros2
        )

        ament_target_dependencies(
            ros2_vendor_mission_command_sink_tests
            rclcpp
            std_msgs
            nav_msgs
        )

        add_test(
            NAME ros2_vendor_mission_command_sink_tests
            COMMAND ros2_vendor_mission_command_sink_tests
        )

        add_executable(
            ros2_vendor_mission_adapter_integration_tests
            tests/Ros2VendorMissionAdapterIntegrationTests.cpp
        )

        target_link_libraries(
            ros2_vendor_mission_adapter_integration_tests
            multi_uav_vendor_mission_ros2
        )

        ament_target_dependencies(
            ros2_vendor_mission_adapter_integration_tests
            rclcpp
            std_msgs
            nav_msgs
        )

        add_test(
            NAME ros2_vendor_mission_adapter_integration_tests
            COMMAND ros2_vendor_mission_adapter_integration_tests
        )

        if(TARGET real_uav_ros2_command_adapter)
            add_test(
                NAME real_uav_ros2_command_adapter_help
                COMMAND real_uav_ros2_command_adapter --help
            )

            add_test(
                NAME real_uav_ros2_command_adapter_disabled_smoke
                COMMAND
                    real_uav_ros2_command_adapter
                    --uav-id 3
                    --listen-address 127.0.0.1
                    --listen-port 16003
                    --source-address 127.0.0.1
                    --max-horizontal-speed-mps 2.0
                    --max-vertical-speed-mps 1.0
                    --max-horizontal-position-m 20.0
                    --min-up-m -0.2
                    --max-up-m 3.0
                    --odometry-topic /pr10_test/odom
                    --mission-topic /pr10_test/mission
                    --duration-ms 1
            )
        endif()

        set_tests_properties(
            ros2_vendor_mission_command_sink_tests
            ros2_vendor_mission_adapter_integration_tests
            PROPERTIES
            RUN_SERIAL TRUE
            TIMEOUT 60
        )

        if(TARGET real_uav_ros2_command_adapter)
            set_tests_properties(
                real_uav_ros2_command_adapter_help
                real_uav_ros2_command_adapter_disabled_smoke
                PROPERTIES
                RUN_SERIAL TRUE
                TIMEOUT 30
            )
        endif()
    endif()

    add_executable(
        real_uav_command_forwarder_tests
        tests/RealUavCommandForwarderTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        real_uav_command_forwarder_tests
        PRIVATE
        multi_uav_real_platform
        Threads::Threads
    )

    add_test(
        NAME real_uav_command_forwarder_tests
        COMMAND real_uav_command_forwarder_tests
    )

    if(WIN32)
        add_executable(
            real_uav_udp_command_socket_sender_tests
            tests/RealUavUdpCommandSocketSenderTests.cpp
            src/communication/MockCommunication.cpp
        )

        target_link_libraries(
            real_uav_udp_command_socket_sender_tests
            PRIVATE
            multi_uav_real_platform_windows
            Threads::Threads
        )

        add_test(
            NAME real_uav_udp_command_socket_sender_tests
            COMMAND real_uav_udp_command_socket_sender_tests
        )
    endif()

    if(UNIX AND NOT WIN32)
        add_executable(
            real_uav_udp_command_socket_receiver_tests
            tests/RealUavUdpCommandSocketReceiverTests.cpp
        )

        target_link_libraries(
            real_uav_udp_command_socket_receiver_tests
            PRIVATE
            multi_uav_real_platform_posix
        )

        add_test(
            NAME real_uav_udp_command_socket_receiver_tests
            COMMAND real_uav_udp_command_socket_receiver_tests
        )

        add_test(
            NAME real_uav_udp_command_receiver_dry_run_help
            COMMAND real_uav_udp_command_receiver_dry_run --help
        )
        set_tests_properties(
            real_uav_udp_command_receiver_dry_run_help
            PROPERTIES
            PASS_REGULAR_EXPRESSION "DRY RUN ONLY"
            TIMEOUT 10
        )

        add_test(
            NAME real_uav_udp_command_receiver_dry_run_rejects_missing_config
            COMMAND real_uav_udp_command_receiver_dry_run --uav-id 3
        )
        set_tests_properties(
            real_uav_udp_command_receiver_dry_run_rejects_missing_config
            PROPERTIES
            WILL_FAIL TRUE
            TIMEOUT 10
        )

        add_test(
            NAME real_uav_udp_command_receiver_dry_run_rejects_unsafe_timing
            COMMAND real_uav_udp_command_receiver_dry_run
                --uav-id 3
                --listen-port 16003
                --source-address 127.0.0.1
                --max-horizontal-speed-mps 1.0
                --max-vertical-speed-mps 1.0
                --max-validity-ms 301
        )
        set_tests_properties(
            real_uav_udp_command_receiver_dry_run_rejects_unsafe_timing
            PROPERTIES
            WILL_FAIL TRUE
            TIMEOUT 10
        )
    endif()

    add_executable(
        real_uav_avoidance_node_tests
        tests/RealUavAvoidanceNodeTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        real_uav_avoidance_node_tests
        PRIVATE
        multi_uav_application
        Threads::Threads
    )

    add_test(
        NAME real_uav_avoidance_node_tests
        COMMAND real_uav_avoidance_node_tests
    )

    # 系统健康指标汇总、等级策略和 1 Hz 发布周期的纯逻辑测试。
    add_executable(
        system_status_monitoring_application_tests
        tests/SystemStatusMonitoringApplicationTests.cpp
    )

    target_link_libraries(
        system_status_monitoring_application_tests
        PRIVATE
        multi_uav_monitoring
    )

    add_test(
        NAME system_status_monitoring_application_tests
        COMMAND system_status_monitoring_application_tests
    )
    # Mock 通信层健康事件统计和快照清理测试。
    add_executable(
        mock_communication_health_tests
        tests/MockCommunicationHealthTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_include_directories(
        mock_communication_health_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    add_test(
        NAME mock_communication_health_tests
        COMMAND mock_communication_health_tests
    )

    # 真实监控数据采集、窗口统计和并发安全测试。
    add_executable(
        system_status_data_collector_tests
        tests/SystemStatusDataCollectorTests.cpp
    )

    target_link_libraries(
        system_status_data_collector_tests
        PRIVATE
        multi_uav_monitoring
        Threads::Threads
    )

    add_test(
        NAME system_status_data_collector_tests
        COMMAND system_status_data_collector_tests
    )

    # 通信状态单次取数、检测缓存写入和监控统计的应用层测试。
    add_executable(
        uav_state_ingestion_service_tests
        tests/UavStateIngestionServiceTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        uav_state_ingestion_service_tests
        PRIVATE
        multi_uav_application
        Threads::Threads
    )

    add_test(
        NAME uav_state_ingestion_service_tests
        COMMAND uav_state_ingestion_service_tests
    )

    # 通信层 UAV_STATE 增量统计、监控转发和 Mock 重启语义测试。
    add_executable(
        state_receive_statistics_tests
        tests/StateReceiveStatisticsTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        state_receive_statistics_tests
        PRIVATE
        multi_uav_application
        Threads::Threads
    )

    add_test(
        NAME state_receive_statistics_tests
        COMMAND state_receive_statistics_tests
    )

    # 完整监控流水线的 Mock 摄取、统计转发和周期发布测试。
    add_executable(
        system_status_monitoring_pipeline_tests
        tests/SystemStatusMonitoringPipelineTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        system_status_monitoring_pipeline_tests
        PRIVATE
        multi_uav_application
        Threads::Threads
    )

    add_test(
        NAME system_status_monitoring_pipeline_tests
        COMMAND system_status_monitoring_pipeline_tests
    )

    # 监控应用通过真实 MockCommunication 状态通道发布的端到端测试。
    add_executable(
        test_system_status_monitoring_mock_integration
        tests/test_system_status_monitoring_mock_integration.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        test_system_status_monitoring_mock_integration
        PRIVATE
        multi_uav_monitoring
    )

    add_test(
        NAME test_system_status_monitoring_mock_integration
        COMMAND test_system_status_monitoring_mock_integration
    )

    # 监控模块 Mock Logger 测试
    add_executable(test_mock_logger
        tests/test_mock_logger.cpp
        src/monitoring/csv_logger.cpp
    )

    target_include_directories(
        test_mock_logger 
        PRIVATE 
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    add_test(
        NAME test_mock_logger 
        COMMAND test_mock_logger
    )

    # 监控模块 System Monitor Node 测试
    add_executable(test_system_monitor_node
        tests/test_system_monitor_node.cpp
        src/communication/MockCommunication.cpp
        src/monitoring/system_monitor_node.cpp
        src/monitoring/csv_logger.cpp
    )

    target_include_directories(
        test_system_monitor_node
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(
        test_system_monitor_node
        PRIVATE
        Threads::Threads
    )

    add_test(
        NAME test_system_monitor_node
        COMMAND test_system_monitor_node
    )

    # CPA conflict detector tests.
    add_executable(
        cpa_conflict_detector_tests
        tests/CpaConflictDetectorTests.cpp
        src/detection/CpaConflictDetector.cpp
    )

    target_include_directories(
        cpa_conflict_detector_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    add_test(
        NAME cpa_conflict_detector_tests
        COMMAND cpa_conflict_detector_tests
    )

    add_executable(
        real_uav_safety_profile_tests
        tests/RealUavSafetyProfileTests.cpp
    )

    target_link_libraries(
        real_uav_safety_profile_tests
        PRIVATE
        multi_uav_safety
    )

    add_test(
        NAME real_uav_safety_profile_tests
        COMMAND real_uav_safety_profile_tests
    )

    # UAV state cache tests.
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

    add_test(
        NAME uav_state_cache_tests
        COMMAND uav_state_cache_tests
    )

    # Conflict detection service tests.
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

    add_test(
        NAME conflict_detection_service_tests
        COMMAND conflict_detection_service_tests
    )

    # 三机摄取、StateAge 风险、过期排除与恢复的完整检测链路测试。
    add_executable(
        detection_freshness_integration_tests
        tests/DetectionFreshnessIntegrationTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        detection_freshness_integration_tests
        PRIVATE
        multi_uav_application
        Threads::Threads
    )

    add_test(
        NAME detection_freshness_integration_tests
        COMMAND detection_freshness_integration_tests
    )

    # Detection report to COLLISION_ALERT lifecycle and risk mapping tests.
    add_executable(
        test_collision_alert_application
        tests/test_collision_alert_application.cpp
    )

    target_link_libraries(
        test_collision_alert_application
        PRIVATE
        multi_uav_application
    )

    add_test(
        NAME test_collision_alert_application
        COMMAND test_collision_alert_application
    )

    # Real MockCommunication detection-to-COLLISION_ALERT integration.
    add_executable(
        test_detection_collision_alert_mock_integration
        tests/test_detection_collision_alert_mock_integration.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        test_detection_collision_alert_mock_integration
        PRIVATE
        multi_uav_application
        Threads::Threads
    )

    add_test(
        NAME test_detection_collision_alert_mock_integration
        COMMAND test_detection_collision_alert_mock_integration
    )

    # Real detection-to-DelayAwareORCA command flow over MockCommunication.
    add_executable(
        test_detection_avoidance_command_mock_integration
        tests/test_detection_avoidance_command_mock_integration.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        test_detection_avoidance_command_mock_integration
        PRIVATE
        multi_uav_application
        Threads::Threads
    )

    add_test(
        NAME test_detection_avoidance_command_mock_integration
        COMMAND test_detection_avoidance_command_mock_integration
    )

    # One-cycle local/remote state ingestion, authoritative SYSTEM_STATUS
    # policy and conservative COLLISION_ALERT lifecycle tests.
    add_executable(
        detection_collision_alert_pipeline_tests
        tests/DetectionCollisionAlertPipelineTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        detection_collision_alert_pipeline_tests
        PRIVATE
        multi_uav_application
        Threads::Threads
    )

    add_test(
        NAME detection_collision_alert_pipeline_tests
        COMMAND detection_collision_alert_pipeline_tests
    )

    # DDS Deadline/Liveliness events are merged into the detection policy
    # without exposing transport SDK types to the application layer.
    add_executable(
        detection_communication_health_policy_tests
        tests/DetectionCommunicationHealthPolicyTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        detection_communication_health_policy_tests
        PRIVATE
        multi_uav_application
        Threads::Threads
    )

    add_test(
        NAME detection_communication_health_policy_tests
        COMMAND detection_communication_health_policy_tests
    )

    # State time-alignment tests.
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

    add_test(
        NAME state_time_alignment_tests
        COMMAND state_time_alignment_tests
    )

    # UAV state cache concurrency stress tests.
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

    add_test(
        NAME uav_state_cache_concurrency_tests
        COMMAND uav_state_cache_concurrency_tests
    )

    # Detection configuration and invalid-input robustness tests.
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

    # Atomic UAV state snapshot tests.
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

    # --------------------------------------------------------
    # Avoidance planner tests
    # --------------------------------------------------------

    add_executable(
        test_avoidance
        tests/test_avoidance.cpp
    )

    target_link_libraries(
        test_avoidance
        PRIVATE
        multi_uav_avoidance
    )

    add_test(
        NAME test_avoidance
        COMMAND test_avoidance
    )

    add_executable(
        test_avoidance_service
        tests/test_avoidance_service.cpp
        src/detection/ConflictDetectionService.cpp
        src/detection/ConstantVelocityStateProjector.cpp
        src/detection/CpaConflictDetector.cpp
        src/detection/UavStateCache.cpp
    )

    target_link_libraries(
        test_avoidance_service
        PRIVATE
        multi_uav_avoidance
        Threads::Threads
    )

    add_test(
        NAME test_avoidance_service
        COMMAND test_avoidance_service
    )

    add_executable(
        test_avoidance_application
        tests/test_avoidance_application.cpp
    )

    target_link_libraries(
        test_avoidance_application
        PRIVATE
        multi_uav_application
    )

    add_test(
        NAME test_avoidance_application
        COMMAND test_avoidance_application
    )

    add_executable(
        test_communication_command_sink
        tests/test_communication_command_sink.cpp
    )

    target_link_libraries(
        test_communication_command_sink
        PRIVATE
        multi_uav_application
    )

    add_test(
        NAME test_communication_command_sink
        COMMAND test_communication_command_sink
    )

    # Mission command application adapter forwarding tests.
    add_executable(
        test_communication_mission_command_adapters
        tests/test_communication_mission_command_adapters.cpp
    )

    target_link_libraries(
        test_communication_mission_command_adapters
        PRIVATE
        multi_uav_application
    )

    add_test(
        NAME test_communication_mission_command_adapters
        COMMAND test_communication_mission_command_adapters
    )

    # Mission lifecycle application state-machine tests.
    add_executable(
        test_mission_command_application
        tests/test_mission_command_application.cpp
    )

    target_link_libraries(
        test_mission_command_application
        PRIVATE
        multi_uav_application
    )

    add_test(
        NAME test_mission_command_application
        COMMAND test_mission_command_application
    )

    # Mock end-to-end mission application integration test.
    add_executable(
        test_mission_command_mock_integration
        tests/test_mission_command_mock_integration.cpp
        src/communication/MockCommunication.cpp
    )

    target_include_directories(
        test_mission_command_mock_integration
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    target_link_libraries(
        test_mission_command_mock_integration
        PRIVATE
        multi_uav_application
    )

    add_test(
        NAME test_mission_command_mock_integration
        COMMAND test_mission_command_mock_integration
    )

    add_executable(
        test_orca
        tests/test_orca.cpp
    )

    target_link_libraries(
        test_orca
        PRIVATE
        multi_uav_avoidance
    )

    add_test(
        NAME test_orca
        COMMAND test_orca
    )

    add_executable(
        test_delay_aware_orca
        tests/test_delay_aware_orca.cpp
    )

    target_link_libraries(
        test_delay_aware_orca
        PRIVATE
        multi_uav_avoidance
    )

    add_test(
        NAME test_delay_aware_orca
        COMMAND test_delay_aware_orca
    )

    add_executable(
        test_orca_invariants
        tests/test_orca_invariants.cpp
    )

    target_link_libraries(
        test_orca_invariants
        PRIVATE
        multi_uav_avoidance
    )

    target_include_directories(
        test_orca_invariants
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/avoidance
    )

    add_test(
        NAME test_orca_invariants
        COMMAND test_orca_invariants
    )

    add_executable(
        test_orca_closed_loop
        tests/test_orca_closed_loop.cpp
    )

    target_link_libraries(
        test_orca_closed_loop
        PRIVATE
        multi_uav_avoidance
    )

    # Keep generated trajectory logs in the build tree so CTest
    # does not modify the source working tree.
    set(
        CLOSED_LOOP_LOG_DIR
        "${CMAKE_CURRENT_BINARY_DIR}/closed_loop_logs"
    )

    file(MAKE_DIRECTORY "${CLOSED_LOOP_LOG_DIR}")

    add_test(
        NAME test_orca_closed_loop
        COMMAND test_orca_closed_loop "${CLOSED_LOOP_LOG_DIR}"
    )

    # Delay-compensation evaluation tests.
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
    # --------------------------------------------------------
    # 确定性运动学模拟器测试
    # --------------------------------------------------------

    add_executable(
    kinematic_simulator_tests
    tests/KinematicSimulatorTests.cpp
	)

	target_link_libraries(
    kinematic_simulator_tests
    PRIVATE
    multi_uav_simulation
	)

	add_test(
    NAME kinematic_simulator_tests
    COMMAND kinematic_simulator_tests
	)

    # Simulation platform adapter contract tests.
    add_executable(
    simulation_uav_adapter_tests
    tests/SimulationUavAdapterTests.cpp
)

	target_link_libraries(
    simulation_uav_adapter_tests
    PRIVATE
    multi_uav_simulation
	)

	add_test(
    NAME simulation_uav_adapter_tests
    COMMAND simulation_uav_adapter_tests
	)

	    # 标准场景工厂及与现有模拟器/Adapter 的兼容性测试。

    add_executable(
    scenario_factory_tests
    tests/ScenarioFactoryTests.cpp
)

	target_link_libraries(
    scenario_factory_tests
    PRIVATE
    multi_uav_simulation
	)

	add_test(
    NAME scenario_factory_tests
    COMMAND scenario_factory_tests
	)

	# B 模块的标准恢复任务闭环：Factory -> Planner -> Adapter -> Simulator。
	# 仅使用纯算法和运动学实现，不启动 ZRDDS Runtime，无需部署 licence。
	add_executable(
		scenario_recovery_closed_loop_tests
		tests/ScenarioRecoveryClosedLoopTests.cpp
	)

	target_link_libraries(
		scenario_recovery_closed_loop_tests
		PRIVATE
		multi_uav_simulation
		multi_uav_avoidance
	)

	add_test(
		NAME scenario_recovery_closed_loop_tests
		COMMAND scenario_recovery_closed_loop_tests "${CLOSED_LOOP_LOG_DIR}"
	)
	    # 通过 ICommunication 验证 Node 的命令消费与状态发布。
 # 仿真节点任务生命周期、状态持续发布和本机检测新鲜度测试。
# 只使用 Mock，不启动 ZRDDS Runtime，无需部署 licence。
	add_executable(
    simulation_uav_node_tests
    tests/SimulationUavNodeTests.cpp
    src/communication/MockCommunication.cpp
	)

	target_link_libraries(
    simulation_uav_node_tests
    PRIVATE
    multi_uav_simulation
    Threads::Threads
	)

	add_test(
    NAME simulation_uav_node_tests
    COMMAND simulation_uav_node_tests
	)


    # Test-only application-to-simulator command integration.
	add_executable(
    test_avoidance_simulation_integration
    tests/test_avoidance_simulation_integration.cpp
	)

	target_link_libraries(
    test_avoidance_simulation_integration
    PRIVATE
    multi_uav_application
    multi_uav_simulation
	)

	add_test(
    NAME test_avoidance_simulation_integration
    COMMAND test_avoidance_simulation_integration
	)

    # Deterministic simulation-only communication fault decorator tests.
    add_executable(
        fault_injecting_communication_tests
        tests/FaultInjectingCommunicationTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        fault_injecting_communication_tests
        PRIVATE
        multi_uav_simulation
        Threads::Threads
    )

    add_test(
        NAME fault_injecting_communication_tests
        COMMAND fault_injecting_communication_tests
    )

    # Two/three-node deterministic Mock Pub/Sub integration tests.
    add_executable(
        simulation_multi_node_integration_tests
        tests/SimulationMultiNodeIntegrationTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_link_libraries(
        simulation_multi_node_integration_tests
        PRIVATE
        multi_uav_simulation
        Threads::Threads
    )

    add_test(
        NAME simulation_multi_node_integration_tests
        COMMAND simulation_multi_node_integration_tests
    )

    add_executable(
        mock_communication_command_tests
        tests/MockCommunicationCommandTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_include_directories(
        mock_communication_command_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    add_test(
        NAME mock_communication_command_tests
        COMMAND mock_communication_command_tests
    )

    # Mock 通信层的碰撞告警发布、去重和接收测试。
    add_executable(
        mock_communication_collision_alert_tests
        tests/MockCommunicationCollisionAlertTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_include_directories(
        mock_communication_collision_alert_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    add_test(
        NAME mock_communication_collision_alert_tests
        COMMAND mock_communication_collision_alert_tests
    )

    # Mock 通信层的任务指令发布、路由、去重和有效期测试。
    add_executable(
        mock_communication_mission_command_tests
        tests/MockCommunicationMissionCommandTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_include_directories(
        mock_communication_mission_command_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    add_test(
        NAME mock_communication_mission_command_tests
        COMMAND mock_communication_mission_command_tests
    )

    # Mock 通信层的系统状态广播、缓存、去重和重启测试。
    add_executable(
        mock_communication_system_status_tests
        tests/MockCommunicationSystemStatusTests.cpp
        src/communication/MockCommunication.cpp
    )

    target_include_directories(
        mock_communication_system_status_tests
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    add_test(
        NAME mock_communication_system_status_tests
        COMMAND mock_communication_system_status_tests
    )

    if(ENABLE_ZRDDS)
        add_executable(
            zrdds_communication_integration_tests
            tests/ZrddsCommunicationIntegrationTests.cpp
            src/communication/ZrddsCommunication.cpp
            dds/generated/UavState.cpp
            dds/generated/UavStateTypeSupport.cpp
            dds/generated/AvoidanceCommand.cpp
            dds/generated/AvoidanceCommandTypeSupport.cpp
            dds/generated/CollisionAlert.cpp
            dds/generated/CollisionAlertTypeSupport.cpp
            dds/generated/MissionCommand.cpp
            dds/generated/MissionCommandTypeSupport.cpp
            dds/generated/SystemStatus.cpp
            dds/generated/SystemStatusTypeSupport.cpp
            dds/generated/FormationCommand.cpp
            dds/generated/FormationCommandTypeSupport.cpp
            dds/generated/EnvironmentMap.cpp
            dds/generated/EnvironmentMapTypeSupport.cpp
            dds/generated/ObjectDetection.cpp
            dds/generated/ObjectDetectionTypeSupport.cpp
        )

        target_include_directories(
            zrdds_communication_integration_tests
            PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
            "${ZRDDS_CORE_INCLUDE_DIR}"
            "${ZRDDS_CPP_INCLUDE_DIR}"
        )

        target_compile_definitions(
            zrdds_communication_integration_tests
            PRIVATE
            _ZRDDSCPPINTERFACE
            _ZRDDSDLLIMPORT
        )

        target_link_libraries(
            zrdds_communication_integration_tests
            PRIVATE
            Threads::Threads
            debug
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
            optimized
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
        )

        add_test(
            NAME zrdds_communication_integration_tests
            COMMAND zrdds_communication_integration_tests
        )

        add_executable(
            zrdds_communication_health_pressure_tests
            tests/ZrddsCommunicationHealthPressureTests.cpp
            src/communication/ZrddsCommunication.cpp
            dds/generated/UavState.cpp
            dds/generated/UavStateTypeSupport.cpp
            dds/generated/AvoidanceCommand.cpp
            dds/generated/AvoidanceCommandTypeSupport.cpp
            dds/generated/CollisionAlert.cpp
            dds/generated/CollisionAlertTypeSupport.cpp
            dds/generated/MissionCommand.cpp
            dds/generated/MissionCommandTypeSupport.cpp
            dds/generated/SystemStatus.cpp
            dds/generated/SystemStatusTypeSupport.cpp
            dds/generated/FormationCommand.cpp
            dds/generated/FormationCommandTypeSupport.cpp
            dds/generated/EnvironmentMap.cpp
            dds/generated/EnvironmentMapTypeSupport.cpp
            dds/generated/ObjectDetection.cpp
            dds/generated/ObjectDetectionTypeSupport.cpp
        )

        target_include_directories(
            zrdds_communication_health_pressure_tests
            PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
            "${ZRDDS_CORE_INCLUDE_DIR}"
            "${ZRDDS_CPP_INCLUDE_DIR}"
        )

        target_compile_definitions(
            zrdds_communication_health_pressure_tests
            PRIVATE
            _ZRDDSCPPINTERFACE
            _ZRDDSDLLIMPORT
        )

        target_link_libraries(
            zrdds_communication_health_pressure_tests
            PRIVATE
            Threads::Threads
            debug
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
            optimized
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
        )

        add_test(
            NAME zrdds_communication_health_pressure_tests
            COMMAND zrdds_communication_health_pressure_tests
        )

        # 真实 ZRDDS 下的 UAV_STATE 摄取、统计转发和 SYSTEM_STATUS 发布链路。
        add_executable(
            test_system_status_monitoring_zrdds_integration
            tests/test_system_status_monitoring_zrdds_integration.cpp
            src/communication/ZrddsCommunication.cpp
            dds/generated/UavState.cpp
            dds/generated/UavStateTypeSupport.cpp
            dds/generated/AvoidanceCommand.cpp
            dds/generated/AvoidanceCommandTypeSupport.cpp
            dds/generated/CollisionAlert.cpp
            dds/generated/CollisionAlertTypeSupport.cpp
            dds/generated/MissionCommand.cpp
            dds/generated/MissionCommandTypeSupport.cpp
            dds/generated/SystemStatus.cpp
            dds/generated/SystemStatusTypeSupport.cpp
            dds/generated/FormationCommand.cpp
            dds/generated/FormationCommandTypeSupport.cpp
            dds/generated/EnvironmentMap.cpp
            dds/generated/EnvironmentMapTypeSupport.cpp
            dds/generated/ObjectDetection.cpp
            dds/generated/ObjectDetectionTypeSupport.cpp
        )

        target_include_directories(
            test_system_status_monitoring_zrdds_integration
            PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
            "${ZRDDS_CORE_INCLUDE_DIR}"
            "${ZRDDS_CPP_INCLUDE_DIR}"
        )

        target_compile_definitions(
            test_system_status_monitoring_zrdds_integration
            PRIVATE
            _ZRDDSCPPINTERFACE
            _ZRDDSDLLIMPORT
        )

        target_link_libraries(
            test_system_status_monitoring_zrdds_integration
            PRIVATE
            multi_uav_application
            Threads::Threads
            debug
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
            optimized
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
        )

        add_test(
            NAME test_system_status_monitoring_zrdds_integration
            COMMAND test_system_status_monitoring_zrdds_integration
        )

        add_executable(
            test_avoidance_zrdds_input_integration
            tests/test_avoidance_zrdds_input_integration.cpp
            src/communication/ZrddsCommunication.cpp
            src/detection/ConflictDetectionService.cpp
            src/detection/ConstantVelocityStateProjector.cpp
            src/detection/CpaConflictDetector.cpp
            src/detection/UavStateCache.cpp
            dds/generated/UavState.cpp
            dds/generated/UavStateTypeSupport.cpp
            dds/generated/AvoidanceCommand.cpp
            dds/generated/AvoidanceCommandTypeSupport.cpp
            dds/generated/CollisionAlert.cpp
            dds/generated/CollisionAlertTypeSupport.cpp
            dds/generated/MissionCommand.cpp
            dds/generated/MissionCommandTypeSupport.cpp
            dds/generated/SystemStatus.cpp
            dds/generated/SystemStatusTypeSupport.cpp
            dds/generated/FormationCommand.cpp
            dds/generated/FormationCommandTypeSupport.cpp
            dds/generated/EnvironmentMap.cpp
            dds/generated/EnvironmentMapTypeSupport.cpp
            dds/generated/ObjectDetection.cpp
            dds/generated/ObjectDetectionTypeSupport.cpp
        )

        target_include_directories(
            test_avoidance_zrdds_input_integration
            PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
            "${ZRDDS_CORE_INCLUDE_DIR}"
            "${ZRDDS_CPP_INCLUDE_DIR}"
        )

        target_compile_definitions(
            test_avoidance_zrdds_input_integration
            PRIVATE
            _ZRDDSCPPINTERFACE
            _ZRDDSDLLIMPORT
        )

        target_link_libraries(
            test_avoidance_zrdds_input_integration
            PRIVATE
            multi_uav_avoidance
            Threads::Threads
            debug
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
            optimized
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
        )

        add_test(
            NAME test_avoidance_zrdds_input_integration
            COMMAND test_avoidance_zrdds_input_integration
        )

        # A+B+C production-path smoke: ZRDDS state/control traffic through the
        # detection, avoidance and fixed-step simulation abstractions.
        add_executable(
            detection_avoidance_command_simulation_zrdds_integration_tests
            tests/DetectionAvoidanceCommandSimulationZrddsIntegrationTests.cpp
            src/communication/ZrddsCommunication.cpp
            dds/generated/UavState.cpp
            dds/generated/UavStateTypeSupport.cpp
            dds/generated/AvoidanceCommand.cpp
            dds/generated/AvoidanceCommandTypeSupport.cpp
            dds/generated/CollisionAlert.cpp
            dds/generated/CollisionAlertTypeSupport.cpp
            dds/generated/MissionCommand.cpp
            dds/generated/MissionCommandTypeSupport.cpp
            dds/generated/SystemStatus.cpp
            dds/generated/SystemStatusTypeSupport.cpp
            dds/generated/FormationCommand.cpp
            dds/generated/FormationCommandTypeSupport.cpp
            dds/generated/EnvironmentMap.cpp
            dds/generated/EnvironmentMapTypeSupport.cpp
            dds/generated/ObjectDetection.cpp
            dds/generated/ObjectDetectionTypeSupport.cpp
        )

        target_include_directories(
            detection_avoidance_command_simulation_zrdds_integration_tests
            PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
            "${ZRDDS_CORE_INCLUDE_DIR}"
            "${ZRDDS_CPP_INCLUDE_DIR}"
        )

        target_compile_definitions(
            detection_avoidance_command_simulation_zrdds_integration_tests
            PRIVATE
            _ZRDDSCPPINTERFACE
            _ZRDDSDLLIMPORT
        )

        target_link_libraries(
            detection_avoidance_command_simulation_zrdds_integration_tests
            PRIVATE
            multi_uav_simulation
            multi_uav_application
            multi_uav_avoidance
            Threads::Threads
            debug
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
            optimized
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
        )

        add_test(
            NAME detection_avoidance_command_simulation_zrdds_integration_tests
            COMMAND detection_avoidance_command_simulation_zrdds_integration_tests
        )

        add_executable(
            real_uav_avoidance_node_zrdds_integration_tests
            tests/RealUavAvoidanceNodeZrddsIntegrationTests.cpp
            src/communication/ZrddsCommunication.cpp
            dds/generated/UavState.cpp
            dds/generated/UavStateTypeSupport.cpp
            dds/generated/AvoidanceCommand.cpp
            dds/generated/AvoidanceCommandTypeSupport.cpp
            dds/generated/CollisionAlert.cpp
            dds/generated/CollisionAlertTypeSupport.cpp
            dds/generated/MissionCommand.cpp
            dds/generated/MissionCommandTypeSupport.cpp
            dds/generated/SystemStatus.cpp
            dds/generated/SystemStatusTypeSupport.cpp
            dds/generated/FormationCommand.cpp
            dds/generated/FormationCommandTypeSupport.cpp
            dds/generated/EnvironmentMap.cpp
            dds/generated/EnvironmentMapTypeSupport.cpp
            dds/generated/ObjectDetection.cpp
            dds/generated/ObjectDetectionTypeSupport.cpp
        )

        target_include_directories(
            real_uav_avoidance_node_zrdds_integration_tests
            PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
            "${ZRDDS_CORE_INCLUDE_DIR}"
            "${ZRDDS_CPP_INCLUDE_DIR}"
        )

        target_compile_definitions(
            real_uav_avoidance_node_zrdds_integration_tests
            PRIVATE
            _ZRDDSCPPINTERFACE
            _ZRDDSDLLIMPORT
        )

        if(MSVC)
            target_compile_options(
                real_uav_avoidance_node_zrdds_integration_tests
                PRIVATE
                /bigobj
            )
        endif()

        target_link_libraries(
            real_uav_avoidance_node_zrdds_integration_tests
            PRIVATE
            multi_uav_application
            Threads::Threads
            debug
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
            optimized
            "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
        )

        add_test(
            NAME real_uav_avoidance_node_zrdds_integration_tests
            COMMAND real_uav_avoidance_node_zrdds_integration_tests
        )
        set_tests_properties(
            real_uav_avoidance_node_zrdds_integration_tests
            PROPERTIES
            WORKING_DIRECTORY
                "$<TARGET_FILE_DIR:real_uav_avoidance_node_zrdds_integration_tests>"
            TIMEOUT 60
        )

        if(WIN32)
            add_executable(
                real_uav_zrdds_udp_command_sender_integration_tests
                tests/RealUavZrddsUdpCommandSenderIntegrationTests.cpp
                src/communication/ZrddsCommunication.cpp
                dds/generated/UavState.cpp
                dds/generated/UavStateTypeSupport.cpp
                dds/generated/AvoidanceCommand.cpp
                dds/generated/AvoidanceCommandTypeSupport.cpp
                dds/generated/CollisionAlert.cpp
                dds/generated/CollisionAlertTypeSupport.cpp
                dds/generated/MissionCommand.cpp
                dds/generated/MissionCommandTypeSupport.cpp
                dds/generated/SystemStatus.cpp
                dds/generated/SystemStatusTypeSupport.cpp
                dds/generated/FormationCommand.cpp
                dds/generated/FormationCommandTypeSupport.cpp
                dds/generated/EnvironmentMap.cpp
                dds/generated/EnvironmentMapTypeSupport.cpp
                dds/generated/ObjectDetection.cpp
                dds/generated/ObjectDetectionTypeSupport.cpp
            )

            target_include_directories(
                real_uav_zrdds_udp_command_sender_integration_tests
                PRIVATE
                ${CMAKE_CURRENT_SOURCE_DIR}/include
                ${CMAKE_CURRENT_SOURCE_DIR}/dds/generated
                "${ZRDDS_CORE_INCLUDE_DIR}"
                "${ZRDDS_CPP_INCLUDE_DIR}"
            )

            target_compile_definitions(
                real_uav_zrdds_udp_command_sender_integration_tests
                PRIVATE
                _ZRDDSCPPINTERFACE
                _ZRDDSDLLIMPORT
            )

            if(MSVC)
                target_compile_options(
                    real_uav_zrdds_udp_command_sender_integration_tests
                    PRIVATE
                    /bigobj
                )
            endif()

            target_link_libraries(
                real_uav_zrdds_udp_command_sender_integration_tests
                PRIVATE
                multi_uav_real_platform_windows
                Threads::Threads
                debug
                "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.lib"
                optimized
                "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.lib"
            )

            add_custom_command(
                TARGET real_uav_zrdds_udp_command_sender_integration_tests
                POST_BUILD
                COMMAND
                    ${CMAKE_COMMAND} -E copy_if_different
                    "${ZRDDS_LIBRARY_DIR}/ZRDDSCppd_VS2015.dll"
                    "${ZRDDS_LIBRARY_DIR}/ZRDDSCpp_VS2015.dll"
                    "${ZRDDS_LIBRARY_DIR}/ZRDDScd_VS2015.dll"
                    "${ZRDDS_LIBRARY_DIR}/ZRDDSC_VS2015.dll"
                    "$<TARGET_FILE_DIR:real_uav_zrdds_udp_command_sender_integration_tests>"
                COMMENT "Copying ZRDDS runtime DLLs for UDP sender integration"
            )

            add_test(
                NAME real_uav_zrdds_udp_command_sender_integration_tests
                COMMAND real_uav_zrdds_udp_command_sender_integration_tests
            )
            set_tests_properties(
                real_uav_zrdds_udp_command_sender_integration_tests
                PROPERTIES
                WORKING_DIRECTORY
                    "$<TARGET_FILE_DIR:real_uav_zrdds_udp_command_sender_integration_tests>"
                TIMEOUT 60
                RUN_SERIAL TRUE
            )
            configure_zrdds_license(
                real_uav_zrdds_udp_command_sender_integration_tests)
        endif()

        # These tests share the adapter's fixed DDS domain and UAV_STATE topic.
        # Serial execution prevents cross-test discovery and sample interference.
        set_tests_properties(
            zrdds_communication_integration_tests
            zrdds_communication_health_pressure_tests
            test_system_status_monitoring_zrdds_integration
            test_avoidance_zrdds_input_integration
            detection_avoidance_command_simulation_zrdds_integration_tests
            real_uav_avoidance_node_zrdds_integration_tests
            PROPERTIES
            RUN_SERIAL TRUE
        )

        # The communication integration test deliberately waits for the
        # five-second Liveliness lease after force-terminating a child writer.
        set_tests_properties(
            zrdds_communication_integration_tests
            zrdds_communication_health_pressure_tests
            PROPERTIES
            TIMEOUT 120
        )

        configure_zrdds_license(zrdds_communication_integration_tests)
        configure_zrdds_license(zrdds_communication_health_pressure_tests)
        configure_zrdds_license(test_system_status_monitoring_zrdds_integration)
        configure_zrdds_license(test_avoidance_zrdds_input_integration)
        configure_zrdds_license(
            detection_avoidance_command_simulation_zrdds_integration_tests)
        configure_zrdds_license(
            real_uav_avoidance_node_zrdds_integration_tests)

    endif()

endif()
