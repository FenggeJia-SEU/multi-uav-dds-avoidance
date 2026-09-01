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
using multi_uav::detection::UavStateCacheConfig;
using multi_uav::monitoring::CommunicationSystemStatusSink;
using multi_uav::monitoring::CsvLogger;
using multi_uav::monitoring::SystemStatusDataCollector;
using multi_uav::monitoring::SystemStatusMonitoringApplication;
using multi_uav::monitoring::SystemStatusMonitoringConfig;
using multi_uav::monitoring::SystemMonitorNode;

struct AppConfig {
	// 使用不与普通 UAV ID (1, 2, 3...) 冲突的专用权威监控节点 ID
	std::uint32_t authority_reporter_id = 9000;
	std::uint32_t status_publish_period_ms = 1000;

	// 1. UAV_STATE 业务新鲜度阈值（与 UavStateCache 统一对齐为 1000ms）
	std::uint32_t uav_state_max_age_ms = 1000;
	// 2. SYSTEM_STATUS 状态消息在接收端的 TTL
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
		std::cout << "[Main] Initializing Real ZRDDS Communication Backend..." << std::endl;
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

	// 2. 数据缓存与状态摄取服务初始化（显式对齐 1000ms 阈值）
	UavStateCacheConfig cache_config;
	cache_config.max_state_age_ms = app_config.uav_state_max_age_ms;
	UavStateCache state_cache(cache_config);

	SystemStatusDataCollector data_collector;
	UavStateIngestionService ingestion_service(*communication, state_cache, data_collector);

	// 同步 DataCollector 的全局通信与运行状态（启动成功）
	bool experiment_running = true;
	data_collector.setExperimentRunning(experiment_running);
	data_collector.setCommunicationHealthy(true);

	// 3. 通信统计转发器（接入真实/Mock丢包丢弃等 Metrics 统计）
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

	// 5. 实例化监控链路配置
	CommunicationSystemStatusSink status_sink(*communication);
	SystemStatusMonitoringConfig status_config;
	status_config.reporter_id = app_config.authority_reporter_id;
	status_config.publish_period_ms = app_config.status_publish_period_ms;

	// 监控侧对 UAV_STATE 过期判定使用与 UavStateCache 统一的 1000ms 冻结值
	status_config.stale_after_ms = app_config.uav_state_max_age_ms;

	SystemStatusMonitoringApplication monitoring_app(status_config, data_collector, status_sink);
	SystemStatusMonitoringPipeline monitoring_pipeline(ingestion_service, statistics_forwarder, monitoring_app);

	std::cout << "[Main] Entering main spin loop..." << std::endl;

	int loop_counter = 0;

	// 6. 主循环
	while (loop_counter < 500)
	{
		// 规约：experiment_running == false 时不执行步进
		if (!experiment_running)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
			continue;
		}

		auto loop_start_steady = std::chrono::steady_clock::now();

		// A. 使用 system_clock (Wall-clock) 生成业务时间戳
		auto now_wall = std::chrono::system_clock::now();
		auto now_ms = static_cast<multi_uav::core::TimestampMs>(
			std::chrono::duration_cast<std::chrono::milliseconds>(now_wall.time_since_epoch()).count());

		// B. Composition Root 统一 Take 一次原始增量数据
		std::vector<multi_uav::core::UavState> current_batch = communication->takeReceivedStates();

		// C. 同一批数据同时喂给 ingestion_service 与 SystemMonitorNode
		ingestion_service.ingestBatch(current_batch);
		monitor_node.processStates(current_batch, now_ms);

		// D. 执行统计转发与监控发布步进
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

	// 7. 优雅退出与资源清理
	std::cout << "[Main] Shutting down main spin loop..." << std::endl;

	// 同步重置收集器状态
	experiment_running = false;
	data_collector.setExperimentRunning(false);
	data_collector.setCommunicationHealthy(false);

	csv_logger.close();
	communication->stop();

	std::cout << "[Main] Main Application completed successfully." << std::endl;
	return 0;
}