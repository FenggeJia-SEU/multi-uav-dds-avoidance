#include <iostream>
#include <thread>
#include <chrono>

#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/application/StateReceiveStatisticsForwarder.hpp"
#include "multi_uav/monitoring/SystemStatusMonitoringApplication.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"

using namespace multi_uav;

int main(int argc, char** argv)
{
	std::cout << "[Main] Starting Application with PR2 Real Monitoring..." << std::endl;

	// 1. 初始化 ZRDDS 真实通信后端
	auto communication = std::make_unique<communication::ZrddsCommunication>();
	const core::UavId local_uav_id = 1;

	if (!communication->start(local_uav_id))
	{
		std::cerr << "[Main] Failed to start ZrddsCommunication." << std::endl;
		return 1;
	}

	// 2. 状态缓存与采集服务初始化（权威 reporter_id & 数据收集器）
	monitoring::SystemStatusDataCollector data_collector;
	data_collector.setExperimentRunning(true);
	data_collector.setCommunicationHealthy(true);

	// 获取真实底层统计源 (IStateReceiveStatisticsSource)
	auto* stats_source = dynamic_cast<communication::IStateReceiveStatisticsSource*>(communication.get());
	if (!stats_source)
	{
		std::cerr << "[Main] Error: Communication backend does not implement IStateReceiveStatisticsSource." << std::endl;
		communication->stop();
		return 1;
	}

	application::StateReceiveStatisticsForwarder stats_forwarder(*stats_source, data_collector);

	// 3. 配置监控发布应用
	monitoring::SystemStatusMonitoringConfig monitor_config;
	monitor_config.reporter_id = 9000; // 配置指定的唯一权威 reporter_id
	monitor_config.publish_period_ms = 1000;
	monitor_config.stale_after_ms = 300;
	monitor_config.compute_time_budget_ms = 100.0;
	monitor_config.critical_stale_uav_count = 2;

	// 假设 sink 实现已存在并实例化
	// monitoring::SystemStatusMonitoringApplication monitor_app(monitor_config, data_collector, status_sink);

	std::cout << "[Main] Spin loop started." << std::endl;

	// 主运行循环
	while (true)
	{
		const auto now_ms = static_cast<core::TimestampMs>(
			std::chrono::duration_cast<std::chrono::milliseconds>(
				std::chrono::system_clock::now().time_since_epoch()).count());

		// A. 转发通信层丢弃统计到 DataCollector
		stats_forwarder.forward();

		// B. 接收并处理无人机状态
		auto received_states = communication->takeReceivedStates();
		for (const auto& state : received_states)
		{
			data_collector.recordState(state);
		}

		// C. 驱动监控步进
		// monitor_app.step(now_ms);

		std::this_thread::sleep_for(std::chrono::milliseconds(100));

		// 此处为简化，实际按运行状态控制退出
		break;
	}

	// 4. 优雅退出与重置
	std::cout << "[Main] Shutting down main loop..." << std::endl;
	data_collector.setExperimentRunning(false);
	data_collector.setCommunicationHealthy(false);

	communication->stop();
	std::cout << "[Main] Exited successfully." << std::endl;

	return 0;
}