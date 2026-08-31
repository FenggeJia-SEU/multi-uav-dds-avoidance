#include "multi_uav/application/StateReceiveStatisticsForwarder.hpp"
#include "multi_uav/application/SystemStatusMonitoringPipeline.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"

#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/CommunicationSystemStatusSink.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/monitoring/SystemStatusMonitoringApplication.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;
	namespace monitoring = multi_uav::monitoring;

	bool check(bool condition, const std::string& name)
	{
		if (!condition)
		{
			std::cerr << "[FAIL] " << name << std::endl;
			return false;
		}

		return true;
	}

	core::UavState makeState(
		core::UavId uav_id,
		core::TimestampMs timestamp_ms)
	{
		core::UavState state;
		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;
		state.position.east_m = static_cast<double>(uav_id * 10);
		state.position.north_m = 20.0;
		state.position.up_m = 30.0;
		state.velocity.east_mps = 1.0;
		state.velocity.north_mps = 0.0;
		state.velocity.up_mps = 0.0;
		return state;
	}

	void stopNodes(
		communication::MockCommunication& publisher1,
		communication::MockCommunication& publisher2,
		communication::MockCommunication& monitor,
		communication::MockCommunication& observer)
	{
		observer.stop();
		monitor.stop();
		publisher2.stop();
		publisher1.stop();
	}

	monitoring::SystemStatusMonitoringConfig makeConfig(
		core::UavId reporter_id)
	{
		monitoring::SystemStatusMonitoringConfig config;
		config.reporter_id = reporter_id;
		config.publish_period_ms = 1000;
		config.stale_after_ms = 300;
		config.compute_time_budget_ms = 50.0;
		config.critical_stale_uav_count = 2;
		return config;
	}

	// 验证完整 Mock 链路按“摄取、统计、发布”的顺序生成真实健康快照。
	bool testCompleteMockMonitoringPipeline()
	{
		const core::UavId reporter_id = 9000;
		communication::MockCommunication publisher1;
		communication::MockCommunication publisher2;
		communication::MockCommunication monitor;
		communication::MockCommunication observer;

		if (!publisher1.start(1) ||
			!publisher2.start(2) ||
			!monitor.start(reporter_id) ||
			!observer.start(9001))
		{
			stopNodes(publisher1, publisher2, monitor, observer);
			return check(false, "Mock monitoring nodes start");
		}

		detection::UavStateCache state_cache;
		monitoring::SystemStatusDataCollector collector;
		collector.setExperimentRunning(true);
		collector.setCommunicationHealthy(true);

		application::UavStateIngestionService ingestion(
			monitor, state_cache, collector);
		application::StateReceiveStatisticsForwarder statistics(
			monitor, collector);
		monitoring::CommunicationSystemStatusSink sink(monitor);
		monitoring::SystemStatusMonitoringApplication monitoring_application(
			makeConfig(reporter_id), collector, sink);
		application::SystemStatusMonitoringPipeline pipeline(
			ingestion, statistics, monitoring_application);

		collector.recordComputeTime(8.0);
		if (!publisher1.publishState(makeState(1, 900)) ||
			!publisher2.publishState(makeState(2, 950)))
		{
			stopNodes(publisher1, publisher2, monitor, observer);
			return check(false, "initial Mock states publish");
		}

		const application::SystemStatusMonitoringPipelineReport first =
			pipeline.step(1000);
		std::vector<core::SystemStatus> received =
			observer.takeReceivedSystemStatuses();

		if (!check(first.ingestion.received_count == 2 &&
			first.ingestion.inserted_count == 2,
			"first pipeline step ingests both UAV states") ||
			!check(first.receive_statistics.accepted_state_count == 2 &&
			first.receive_statistics.droppedStateCount() == 0,
				"Mock transport statistics are forwarded in the same step") ||
			!check(first.monitoring_result ==
				monitoring::SystemStatusMonitoringStepResult::Published,
				"first pipeline step publishes immediately") ||
			!check(received.size() == 1,
				"observer receives the first SYSTEM_STATUS"))
		{
			stopNodes(publisher1, publisher2, monitor, observer);
			return false;
		}

		const core::SystemStatus& first_status = received.front();
		if (!check(first_status.health_level ==
			core::SystemHealthLevel::HEALTHY,
			"fresh ingested states produce HEALTHY") ||
			!check(first_status.active_uav_count == 2 &&
			first_status.stale_uav_count == 0,
				"both ingested UAVs are active") ||
			!check(first_status.max_state_age_ms == 100,
				"state age comes from received UAV timestamps") ||
			!check(first_status.dropped_state_count == 0,
				"accepted transport samples are not counted as drops") ||
			!check(first_status.max_compute_time_ms == 8.0,
				"compute-time window reaches the published snapshot"))
		{
			stopNodes(publisher1, publisher2, monitor, observer);
			return false;
		}

		// Mock 会把重复和乱序状态交给应用层，由摄取服务各统计一次。
		publisher1.publishState(makeState(1, 900));
		publisher2.publishState(makeState(2, 900));

		const application::SystemStatusMonitoringPipelineReport not_due =
			pipeline.step(1500);

		if (!check(not_due.ingestion.duplicate_count == 1 &&
			not_due.ingestion.out_of_order_count == 1,
			"application layer classifies duplicate and older Mock states") ||
			!check(not_due.receive_statistics.accepted_state_count == 2 &&
			not_due.receive_statistics.droppedStateCount() == 0,
				"Mock transport does not duplicate application drop counts") ||
			!check(not_due.monitoring_result ==
				monitoring::SystemStatusMonitoringStepResult::NotDue,
				"not-due step still ingests and forwards metrics") ||
			!check(observer.takeReceivedSystemStatuses().empty(),
				"not-due step does not publish SYSTEM_STATUS"))
		{
			stopNodes(publisher1, publisher2, monitor, observer);
			return false;
		}

		collector.recordComputeTime(21.0);
		publisher1.publishState(makeState(1, 1950));
		publisher2.publishState(makeState(2, 1900));

		const application::SystemStatusMonitoringPipelineReport second =
			pipeline.step(2000);
		received = observer.takeReceivedSystemStatuses();

		const bool valid_second =
			second.ingestion.updated_count == 2 &&
			second.monitoring_result ==
				monitoring::SystemStatusMonitoringStepResult::Published &&
			received.size() == 1 &&
			received.front().sequence_number == 2 &&
			received.front().health_level ==
				core::SystemHealthLevel::HEALTHY &&
			received.front().dropped_state_count == 2 &&
			received.front().max_state_age_ms == 100 &&
			received.front().max_compute_time_ms == 21.0;

		stopNodes(publisher1, publisher2, monitor, observer);
		return check(valid_second,
			"next due snapshot contains cumulative real pipeline metrics");
	}
}

int main()
{
	if (!testCompleteMockMonitoringPipeline())
	{
		return 1;
	}

	std::cout
		<< "System status monitoring pipeline tests passed."
		<< std::endl;
	return 0;
}
