#include <iostream>
#include <memory>
#include <thread>
#include <chrono>
#include <vector>

// 1. 应用层业务链与监控链头文件
#include "multi_uav/application/AvoidanceApplication.hpp"
#include "multi_uav/application/DetectionCollisionAlertPipeline.hpp"
#include "multi_uav/application/StateReceiveStatisticsForwarder.hpp"
#include "multi_uav/application/SystemStatusMonitoringPipeline.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/communication/IStateReceiveStatisticsSource.hpp"
#include "multi_uav/communication/MockCommunication.hpp"

// 2. 通信 Factory 支持 (根据 CMake 的 ENABLE_ZRDDS 宏选择)
#if defined(ENABLE_ZRDDS) || defined(_ZRDDSCPPINTERFACE)
#include "multi_uav/communication/ZrddsCommunication.hpp"
#define HAS_ZRDDS_BUILD 1
#else
#define HAS_ZRDDS_BUILD 0
#endif

// 3. 监控层与缓存
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/CommunicationSystemStatusSink.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/monitoring/SystemStatusMonitoringApplication.hpp"
#include "multi_uav/monitoring/system_monitor_node.hpp"
#include "multi_uav/monitoring/csv_logger.hpp"

using multi_uav::application::StateReceiveStatisticsForwarder;
using multi_uav::application::SystemStatusMonitoringPipeline;
using multi_uav::application::UavStateIngestionService;
using multi_uav::communication::ICommunication;
using multi_uav::communication::IStateReceiveStatisticsSource;
using multi_uav::communication::MockCommunication;
using multi_uav::detection::UavStateCache;
using multi_uav::monitoring::CommunicationSystemStatusSink;
using multi_uav::monitoring::CsvLogger;
using multi_uav::monitoring::SystemStatusDataCollector;
using multi_uav::monitoring::SystemStatusMonitoringApplication;
using multi_uav::monitoring::SystemStatusMonitoringConfig;
using multi_uav::monitoring::SystemMonitorNode;

struct AppConfig {
	std::uint32_t authority_reporter_id = 1;
	std::uint32_t status_publish_period_ms = 1000;
	std::uint32_t status_ttl_ms = 5000;
	bool use_mock_communication = false;
};

int main(int argc, char** argv)
{
	std::cout << "[Main] Starting Multi-UAV System Main Loop..." << std::endl;

	AppConfig app_config;
	app_config.authority_reporter_id = 1;

	// 1. 通信后端初始化 (解决队长第 1 点)
	std::unique_ptr<ICommunication> communication;

#if HAS_ZRDDS_BUILD
	if (!app_config.use_mock_communication)
	{
		std::cout << "[Main] Initializing ZRDDS Communication Backend..." << std::endl;
		communication = std::make_unique<multi_uav::communication::ZrddsCommunication>();
	}
	else
	{
		std::cout << "[Main] Express Mock mode selected..." << std::endl;
		communication = std::make_unique<MockCommunication>();
	}
#else
	std::cout << "[Main] ZRDDS not enabled at build time. Using MockCommunication..." << std::endl;
	communication = std::make_unique<MockCommunication>();
#endif

	if (!communication || !communication->start(app_config.authority_reporter_id))
	{
		std::cerr << "[Main] Error: Failed to start Communication Backend." << std::endl;
		return 1;
	}

	// 2. 数据缓存与状态摄取服务
	UavStateCache state_cache;
	SystemStatusDataCollector data_collector;
	UavStateIngestionService ingestion_service(*communication, state_cache, data_collector);

	// 3. 通信统计转发器
	auto* stats_source = dynamic_cast<IStateReceiveStatisticsSource*>(communication.get());
	if (!stats_source)
	{
		std::cerr << "[Main] Error: Communication backend does not implement IStateReceiveStatisticsSource." << std::endl;
		return 1;
	}
	StateReceiveStatisticsForwarder statistics_forwarder(*stats_source, data_collector);

	// 4. 初始化 CsvLogger 与 SystemMonitorNode
	CsvLogger csv_logger;
	if (!csv_logger.init("system_monitoring_run.csv"))
	{
		std::cerr << "[Main] Warning: Failed to initialize CsvLogger." << std::endl;
	}
	SystemMonitorNode monitor_node(&csv_logger);

	// 5. 实例化监控链路 (解决队长第 2 点)
	CommunicationSystemStatusSink status_sink(*communication);
	SystemStatusMonitoringConfig status_config;
	status_config.reporter_id = app_config.authority_reporter_id;
	status_config.publish_period_ms = app_config.status_publish_period_ms;
	status_config.stale_after_ms = app_config.status_ttl_ms;

	SystemStatusMonitoringApplication monitoring_app(status_config, data_collector, status_sink);
	SystemStatusMonitoringPipeline monitoring_pipeline(ingestion_service, statistics_forwarder, monitoring_app);

	std::cout << "[Main] Entering main spin loop..." << std::endl;

	// 6. 主循环 (解决队长第 3 点业务链恢复与第 5 点节流)
	bool experiment_running = true;
	int loop_counter = 0;

	while (loop_counter < 500)
	{
		if (!experiment_running)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
			continue;
		}

		auto now = std::chrono::steady_clock::now();
		auto now_ms = static_cast<multi_uav::core::TimestampMs>(
			std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count());

		// A. 监控主流水线步进：摄取 UAV_STATE -> 转发统计 -> 1Hz SYSTEM_STATUS 发布
		auto report = monitoring_pipeline.step(now_ms);

		// B. 状态监控落盘
		std::vector<multi_uav::core::UavState> current_batch;
		monitor_node.processStates(current_batch, now_ms);

		// C. 主循环 10ms 节流，避免 CPU 100% 空转
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
		loop_counter++;
	}

	// 7. 正常 Shutdown 清理
	std::cout << "[Main] Shutting down main spin loop..." << std::endl;
	csv_logger.close();
	communication->stop();

	std::cout << "[Main] Main Application completed successfully." << std::endl;
	return 0;
}