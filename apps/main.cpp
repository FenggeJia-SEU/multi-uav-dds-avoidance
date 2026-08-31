#include <iostream>
#include <memory>
#include <thread>
#include <chrono>

#include "multi_uav/application/StateReceiveStatisticsForwarder.hpp"
#include "multi_uav/application/SystemStatusMonitoringPipeline.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/CommunicationSystemStatusSink.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/monitoring/SystemStatusMonitoringApplication.hpp"
#include "multi_uav/monitoring/system_monitor_node.hpp"
#include "multi_uav/monitoring/csv_logger.hpp"

using multi_uav::application::StateReceiveStatisticsForwarder;
using multi_uav::application::SystemStatusMonitoringPipeline;
using multi_uav::application::UavStateIngestionService;
using multi_uav::communication::MockCommunication;
using multi_uav::detection::UavStateCache;
using multi_uav::monitoring::CommunicationSystemStatusSink;
using multi_uav::monitoring::CsvLogger;
using multi_uav::monitoring::SystemStatusDataCollector;
using multi_uav::monitoring::SystemStatusMonitoringApplication;
using multi_uav::monitoring::SystemStatusMonitoringConfig;
using multi_uav::monitoring::SystemMonitorNode;

int main()
{
	std::cout << "[Main] Starting Multi-UAV System Main Loop with Monitoring Pipeline..." << std::endl;

	// 1. 初始化 Mock 通信层（权威 reporter_id = 1）
	constexpr std::uint32_t AUTHORITATIVE_REPORTER_ID = 1;
	MockCommunication communication;
	if (!communication.start(AUTHORITATIVE_REPORTER_ID))
	{
		std::cerr << "[Main] Error: Failed to start MockCommunication." << std::endl;
		return 1;
	}

	// 2. 初始化核心数据缓存与状态摄取服务 (保证检测与监控不争抢 UAV_STATE)
	UavStateCache state_cache;
	SystemStatusDataCollector data_collector;

	// UavStateIngestionService 统一摄取并分发到检测缓存与监控数据收集器
	UavStateIngestionService ingestion_service(communication, state_cache, data_collector);

	// 3. 通信统计转发器
	StateReceiveStatisticsForwarder statistics_forwarder(communication, data_collector);

	// 4. 初始化 CsvLogger 与成员 D 的 SystemMonitorNode (保留 20 字段 CSV 落盘与 StateAge 计算)
	CsvLogger csv_logger;
	if (!csv_logger.init("system_monitoring_run.csv"))
	{
		std::cerr << "[Main] Warning: Failed to initialize CsvLogger." << std::endl;
	}
	SystemMonitorNode monitor_node(&csv_logger);

	// 5. 实例化 SYSTEM_STATUS 发布链路组件
	CommunicationSystemStatusSink status_sink(communication);

	SystemStatusMonitoringConfig config;
	config.reporter_id = AUTHORITATIVE_REPORTER_ID; // 权威监控 reporter_id
	config.publish_period_ms = 1000;                // 1 Hz 发布周期
	config.stale_after_ms = 5000;                   // > 5000 ms 判定为通信不可信/过期

	SystemStatusMonitoringApplication monitoring_app(config, data_collector, status_sink);

	// 6. 组装主流水线 (SystemStatusMonitoringPipeline)
	SystemStatusMonitoringPipeline pipeline(ingestion_service, statistics_forwarder, monitoring_app);

	std::cout << "[Main] Entering main spin loop..." << std::endl;

	// 7. 主运行循环（模拟运行 5 秒）
	bool experiment_running = true;

	for (int i = 0; i < 50; ++i)
	{
		// 规则：experiment_running == false 时不执行本轮检测/发布
		if (!experiment_running)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
			continue;
		}

		auto now = std::chrono::steady_clock::now();
		auto now_ms = static_cast<multi_uav::core::TimestampMs>(
			std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count());

		// 执行流水线：摄取 -> 统计转发 -> 1Hz SYSTEM_STATUS 周期发布
		auto report = pipeline.step(now_ms);

		// 从通信与数据收集链拿到最新批次，供 SystemMonitorNode 进行 StateAge 处理与 CSV 落地
		std::vector<multi_uav::core::UavState> current_batch;
		monitor_node.processStates(current_batch, now_ms);

		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}

	// 8. 正常停止与清理
	csv_logger.close();
	communication.stop();

	std::cout << "[Main] Main Application execution completed successfully." << std::endl;
	return 0;
}