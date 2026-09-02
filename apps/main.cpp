#include <iostream>
#include <memory>
#include <thread>
#include <chrono>
#include <vector>

// 1. 应用层业务链与监控链头文件
#include "multi_uav/application/StateReceiveStatisticsForwarder.hpp"
#include "multi_uav/application/SystemStatusMonitoringPipeline.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/communication/IMonitoringEventSource.hpp"
#include "multi_uav/communication/IStateReceiveStatisticsSource.hpp"
#include "multi_uav/communication/MockCommunication.hpp"

// 2. 通信 Factory 支持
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
using multi_uav::communication::IMonitoringEventSource;
using multi_uav::communication::IStateReceiveStatisticsSource;
using multi_uav::communication::MockCommunication;
using multi_uav::detection::UavStateCache;
using multi_uav::detection::UavStateCacheConfig;
using multi_uav::monitoring::CommunicationSystemStatusSink;
using multi_uav::monitoring::CsvLogger;
using multi_uav::monitoring::SystemStatusDataCollector;
using multi_uav::monitoring::SystemStatusMonitoringApplication;
using multi_uav::monitoring::SystemStatusMonitoringConfig;
using multi_uav::monitoring::SystemMonitorNode;

struct AppConfig {
	std::uint32_t authority_reporter_id = 9000;
	std::uint32_t status_publish_period_ms = 1000;
	std::uint32_t uav_state_max_age_ms = 1000;
	std::uint32_t status_ttl_ms = 5000;

	bool use_mock_communication = false;
};

int main(int argc, char** argv)
{
	std::cout << "[Main] Starting Multi-UAV System Main Loop..." << std::endl;

	AppConfig app_config;

	// 1. 通信后端初始化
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

	// 2. 数据缓存与状态摄取服务初始化
	UavStateCacheConfig cache_config;
	cache_config.max_state_age_ms = app_config.uav_state_max_age_ms;
	UavStateCache state_cache(cache_config);

	SystemStatusDataCollector data_collector;
	UavStateIngestionService ingestion_service(*communication, state_cache, data_collector);

	data_collector.setExperimentRunning(true);
	data_collector.setCommunicationHealthy(true);

	// 3. 通信统计转发器
	auto* stats_source = dynamic_cast<IStateReceiveStatisticsSource*>(communication.get());
	if (!stats_source)
	{
		std::cerr << "[Main] Error: Communication backend does not implement IStateReceiveStatisticsSource." << std::endl;
		return 1;
	}
	StateReceiveStatisticsForwarder statistics_forwarder(*stats_source, data_collector);

	auto* monitoring_event_source =
		dynamic_cast<IMonitoringEventSource*>(communication.get());
	if (!monitoring_event_source)
	{
		std::cerr << "[Main] Error: Communication backend does not implement IMonitoringEventSource." << std::endl;
		communication->stop();
		return 1;
	}

	// 4. 初始化 CsvLogger 与 SystemMonitorNode
	CsvLogger csv_logger;
	if (!csv_logger.init("system_monitoring_run.csv"))
	{
		std::cerr << "[Main] Warning: Failed to initialize CsvLogger." << std::endl;
	}
	SystemMonitorNode monitor_node(&csv_logger);

	// 5. 实例化监控发布应用与 Pipeline
	CommunicationSystemStatusSink status_sink(*communication);
	SystemStatusMonitoringConfig status_config;
	status_config.reporter_id = app_config.authority_reporter_id;
	status_config.publish_period_ms = app_config.status_publish_period_ms;
	status_config.stale_after_ms = app_config.uav_state_max_age_ms;

	SystemStatusMonitoringApplication monitoring_app(status_config, data_collector, status_sink);

	std::cout << "[Main] Entering main spin loop..." << std::endl;

	int loop_counter = 0;

	// 6. 主循环：全真实 DDS 链路，不无条件注入假状态与假告警
	while (loop_counter < 500)
	{
		auto loop_start_steady = std::chrono::steady_clock::now();

		auto now_wall = std::chrono::system_clock::now();
		auto now_ms = static_cast<multi_uav::core::TimestampMs>(
			std::chrono::duration_cast<std::chrono::milliseconds>(now_wall.time_since_epoch()).count());

		// A. 接入来自通信的外部碰撞告警
		std::vector<multi_uav::core::CollisionAlert> alerts =
			monitoring_event_source->takeObservedCollisionAlerts();
		for (const auto& alert : alerts) {
			monitor_node.processAlert(alert);
		}

		// B. 接入避障指令数据（未承载元信息时采用默认规范参数，严禁写死伪造）
		std::vector<multi_uav::core::AvoidanceCommand> commands =
			monitoring_event_source->takeObservedAvoidanceCommands();
		for (const auto& cmd : commands) {
			monitor_node.processAvoidanceCommand(cmd);
		}

		// C. 从通信层统一获取真实状态消息
		std::vector<multi_uav::core::UavState> comm_states = communication->takeReceivedStates();

		// 分发给缓存服务与监控节点
		ingestion_service.ingestBatch(comm_states);
		monitor_node.processStates(comm_states, now_ms);

		// D. 统计转发与监控应用步进
		statistics_forwarder.forward();
		monitoring_app.step(now_ms);

		// E. 10ms 周期控制
		auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::steady_clock::now() - loop_start_steady);
		if (elapsed < std::chrono::milliseconds(10))
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(10) - elapsed);
		}

		loop_counter++;
	}

	// 7. 清理与退出
	std::cout << "[Main] Shutting down main spin loop..." << std::endl;

	data_collector.setExperimentRunning(false);
	data_collector.setCommunicationHealthy(false);

	csv_logger.close();
	communication->stop();

	std::cout << "[Main] Main Application completed successfully." << std::endl;
	return 0;
}
