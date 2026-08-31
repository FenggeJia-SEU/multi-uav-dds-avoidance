#include "multi_uav/application/StateReceiveStatisticsForwarder.hpp"
#include "multi_uav/application/SystemStatusMonitoringPipeline.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"

#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/CommunicationSystemStatusSink.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/monitoring/SystemStatusMonitoringApplication.hpp"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <thread>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;
	namespace monitoring = multi_uav::monitoring;

	core::UavState makeState(
		core::UavId uav_id,
		core::TimestampMs timestamp_ms)
	{
		core::UavState state;
		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;
		state.position.east_m = 10.0;
		state.position.north_m = 20.0;
		state.position.up_m = 30.0;
		state.velocity.east_mps = 1.0;
		state.velocity.north_mps = 0.0;
		state.velocity.up_mps = 0.0;
		return state;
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

	void stopNodes(
		communication::ZrddsCommunication& state_publisher,
		communication::ZrddsCommunication& monitor)
	{
		monitor.stop();
		state_publisher.stop();
	}

	class ZrddsNodeStopGuard
	{
	public:
		ZrddsNodeStopGuard(
			communication::ZrddsCommunication& state_publisher,
			communication::ZrddsCommunication& monitor)
			: state_publisher_(state_publisher),
			  monitor_(monitor)
		{
		}

		~ZrddsNodeStopGuard()
		{
			stopNodes(state_publisher_, monitor_);
		}

		ZrddsNodeStopGuard(const ZrddsNodeStopGuard&) = delete;
		ZrddsNodeStopGuard& operator=(const ZrddsNodeStopGuard&) = delete;

	private:
		communication::ZrddsCommunication& state_publisher_;
		communication::ZrddsCommunication& monitor_;
	};

	bool waitForSystemStatus(
		communication::ZrddsCommunication& observer,
		core::UavId reporter_id,
		std::uint64_t minimum_sequence,
		core::SystemStatus& output)
	{
		for (int attempt = 0; attempt < 20; ++attempt)
		{
			std::this_thread::sleep_for(
				std::chrono::milliseconds(50));

			const std::vector<core::SystemStatus> statuses =
				observer.takeReceivedSystemStatuses();

			for (const core::SystemStatus& status : statuses)
			{
				if (status.reporter_id == reporter_id &&
					status.sequence_number >= minimum_sequence)
				{
					output = status;
					return true;
				}
			}
		}

		return false;
	}

	void accumulateStatistics(
		communication::StateReceiveStatistics& total,
		const communication::StateReceiveStatistics& part)
	{
		total.accepted_state_count += part.accepted_state_count;
		total.duplicate_state_count += part.duplicate_state_count;
		total.out_of_order_state_count += part.out_of_order_state_count;
		total.invalid_state_count += part.invalid_state_count;
	}

	int fail(const char* message)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		return EXIT_FAILURE;
	}
}

int main()
{
	const core::UavId state_publisher_id = 1001;
	const core::UavId reporter_id = 9000;

	communication::ZrddsCommunication state_publisher;
	communication::ZrddsCommunication monitor;

	if (!state_publisher.start(state_publisher_id) ||
		!monitor.start(reporter_id))
	{
		stopNodes(state_publisher, monitor);
		return fail("failed to start ZRDDS monitoring nodes");
	}

	{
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

		// The guard is intentionally declared after every callback consumer.
		// On every exit path it stops DDS before those consumers are destroyed.
		ZrddsNodeStopGuard stop_guard(state_publisher, monitor);

		// 等待参与者发现，避免首次状态发布恰好发生在 Reader 匹配之前。
		std::this_thread::sleep_for(std::chrono::milliseconds(500));

		core::UavState accepted_state;
		core::SystemStatus healthy_status;
		std::uint64_t last_sequence = 0;
		core::TimestampMs last_now_ms = 0;
		bool received_healthy = false;

		for (int attempt = 0; attempt < 15; ++attempt)
		{
			const core::TimestampMs now_ms =
				100000 + static_cast<core::TimestampMs>(attempt) * 1000;
			const core::UavState candidate =
				makeState(state_publisher_id, now_ms - 100);

			if (!state_publisher.publishState(candidate))
			{
				return fail("failed to publish ZRDDS UAV_STATE");
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(150));
			const application::SystemStatusMonitoringPipelineReport report =
				pipeline.step(now_ms);

			if (report.monitoring_result !=
				monitoring::SystemStatusMonitoringStepResult::Published)
			{
				return fail("ZRDDS pipeline did not publish a due snapshot");
			}

			core::SystemStatus received;
			if (!waitForSystemStatus(
				state_publisher,
				reporter_id,
				last_sequence + 1,
				received))
			{
				return fail("observer did not receive ZRDDS SYSTEM_STATUS");
			}

			last_sequence = received.sequence_number;

			if (report.ingestion.received_count == 1 &&
				received.health_level == core::SystemHealthLevel::HEALTHY &&
				received.active_uav_count == 1 &&
				received.stale_uav_count == 0 &&
				received.max_state_age_ms == 100)
			{
				accepted_state = candidate;
				healthy_status = received;
				last_now_ms = now_ms;
				received_healthy = true;
				break;
			}
		}

		if (!received_healthy ||
			healthy_status.reporter_id != reporter_id ||
			healthy_status.dropped_state_count != 0)
		{
			return fail("ZRDDS pipeline did not produce a healthy real-data snapshot");
		}

		core::UavState duplicate = accepted_state;
		core::UavState older = accepted_state;
		older.timestamp_ms -= 1;
		core::UavState invalid = accepted_state;
		invalid.timestamp_ms += 1;
		invalid.position.east_m =
			std::numeric_limits<double>::quiet_NaN();

		// 分开发送并留出回调时间，避免 KEEP_LAST(1) 在 Reader 处理前合并样本。
		for (int attempt = 0; attempt < 3; ++attempt)
		{
			if (!state_publisher.publishState(duplicate))
			{
				return fail("failed to publish duplicate ZRDDS state");
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(120));
		}

		for (int attempt = 0; attempt < 3; ++attempt)
		{
			if (!state_publisher.publishState(older))
			{
				return fail("failed to publish older ZRDDS state");
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(120));
		}

		for (int attempt = 0; attempt < 3; ++attempt)
		{
			if (!state_publisher.publishState(invalid))
			{
				return fail("failed to publish invalid ZRDDS state");
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(120));
		}

		communication::StateReceiveStatistics rejected_total;
		bool received_rejection_snapshot = false;

		for (int attempt = 0; attempt < 10; ++attempt)
		{
			const core::TimestampMs now_ms =
				last_now_ms +
				static_cast<core::TimestampMs>(attempt + 1) * 1000;
			const core::UavState fresh =
				makeState(state_publisher_id, now_ms - 100);

			if (!state_publisher.publishState(fresh))
			{
				return fail("failed to publish fresh ZRDDS state");
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(150));
			const application::SystemStatusMonitoringPipelineReport report =
				pipeline.step(now_ms);
			accumulateStatistics(
				rejected_total, report.receive_statistics);

			core::SystemStatus received;
			if (!waitForSystemStatus(
				state_publisher,
				reporter_id,
				last_sequence + 1,
				received))
			{
				return fail("observer missed the rejection statistics snapshot");
			}

			last_sequence = received.sequence_number;

			if (received.health_level == core::SystemHealthLevel::HEALTHY &&
				received.active_uav_count == 1 &&
				received.max_state_age_ms == 100 &&
				received.dropped_state_count >= 3 &&
				rejected_total.duplicate_state_count >= 1 &&
				rejected_total.out_of_order_state_count >= 1 &&
				rejected_total.invalid_state_count >= 1)
			{
				received_rejection_snapshot = true;
				break;
			}
		}

		if (!received_rejection_snapshot)
		{
			return fail("transport rejections did not reach ZRDDS SYSTEM_STATUS");
		}

	}

	std::cout
		<< "System status monitoring ZRDDS integration test passed."
		<< std::endl;
	return EXIT_SUCCESS;
}
