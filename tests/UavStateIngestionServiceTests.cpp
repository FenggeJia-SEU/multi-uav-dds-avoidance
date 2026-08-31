#include "multi_uav/application/UavStateIngestionService.hpp"

#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

#include <iostream>
#include <limits>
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
		state.position.east_m = static_cast<double>(uav_id);
		state.position.north_m = 2.0;
		state.position.up_m = 10.0;
		state.velocity.east_mps = 1.0;
		state.velocity.north_mps = 0.0;
		state.velocity.up_mps = 0.0;
		return state;
	}

	// 验证批处理分类、检测缓存更新和监控丢弃计数保持一致。
	bool testBatchIngestionAndClassification()
	{
		communication::MockCommunication unused_communication;
		detection::UavStateCache state_cache;
		monitoring::SystemStatusDataCollector collector;
		application::UavStateIngestionService service(
			unused_communication, state_cache, collector);

		std::vector<core::UavState> initial_states;
		initial_states.push_back(makeState(2, 200));
		initial_states.push_back(makeState(1, 100));

		const application::UavStateIngestionReport initial_report =
			service.ingestBatch(initial_states);

		if (!check(initial_report.received_count == 2,
			"initial batch reports two received states") ||
			!check(initial_report.inserted_count == 2,
				"initial batch inserts two states") ||
			!check(initial_report.updated_count == 0 &&
				initial_report.duplicate_count == 0 &&
				initial_report.out_of_order_count == 0 &&
				initial_report.invalid_count == 0 &&
				initial_report.monitoring_mismatch_count == 0,
				"initial batch has no rejected or inconsistent state") ||
			!check(state_cache.size() == 2,
				"detection cache receives both accepted states"))
		{
			return false;
		}

		std::vector<core::UavState> rejected_states;
		rejected_states.push_back(makeState(1, 100));
		rejected_states.push_back(makeState(2, 199));

		core::UavState invalid_kinematics = makeState(3, 300);
		invalid_kinematics.velocity.east_mps =
			std::numeric_limits<double>::infinity();
		rejected_states.push_back(invalid_kinematics);
		rejected_states.push_back(makeState(0, 300));

		const application::UavStateIngestionReport rejected_report =
			service.ingestBatch(rejected_states);

		if (!check(rejected_report.received_count == 4,
			"rejected batch reports four received states") ||
			!check(rejected_report.duplicate_count == 1,
				"duplicate state is classified once") ||
			!check(rejected_report.out_of_order_count == 1,
				"out-of-order state is classified once") ||
			!check(rejected_report.invalid_count == 2,
				"zero ID and infinite kinematics are invalid") ||
			!check(rejected_report.inserted_count == 0 &&
				rejected_report.updated_count == 0 &&
				rejected_report.monitoring_mismatch_count == 0,
				"rejected batch does not update either state table"))
		{
			return false;
		}

		std::vector<core::UavState> updated_states;
		updated_states.push_back(makeState(1, 300));

		const application::UavStateIngestionReport updated_report =
			service.ingestBatch(updated_states);

		if (!check(updated_report.updated_count == 1,
			"newer state updates the detection cache") ||
			!check(updated_report.monitoring_mismatch_count == 0,
				"accepted update keeps both state tables aligned"))
		{
			return false;
		}

		const monitoring::SystemStatusMonitoringInput snapshot =
			collector.readLatest();

		return
			check(snapshot.dropped_state_count == 4,
				"each rejected input increments dropped count exactly once") &&
			check(snapshot.latest_uav_states.size() == 2,
				"monitoring collector contains only accepted UAVs") &&
			check(snapshot.latest_uav_states[0].uav_id == 1 &&
				snapshot.latest_uav_states[0].timestamp_ms == 300 &&
				snapshot.latest_uav_states[1].uav_id == 2 &&
				snapshot.latest_uav_states[1].timestamp_ms == 200,
				"monitoring collector mirrors newest detection states");
	}

	// 验证检测缓存和监控采集器被外部错误写入后能够报告内部不一致。
	bool testMonitoringMismatchIsReported()
	{
		communication::MockCommunication unused_communication;
		detection::UavStateCache state_cache;
		monitoring::SystemStatusDataCollector collector;

		state_cache.update(makeState(1, 100));
		collector.recordState(makeState(1, 300));

		application::UavStateIngestionService service(
			unused_communication, state_cache, collector);

		std::vector<core::UavState> states;
		states.push_back(makeState(1, 200));

		const application::UavStateIngestionReport report =
			service.ingestBatch(states);

		const monitoring::SystemStatusMonitoringInput snapshot =
			collector.readLatest();

		return
			check(report.updated_count == 1,
				"detection cache accepts the newer state") &&
			check(report.monitoring_mismatch_count == 1,
				"monitoring cache rejection is reported") &&
			check(snapshot.dropped_state_count == 1,
				"mismatched monitoring rejection is counted once") &&
			check(snapshot.latest_uav_states.front().timestamp_ms == 300,
				"monitoring collector preserves its newer state");
	}

	int failMockTest(
		const char* message,
		communication::MockCommunication& publisher1,
		communication::MockCommunication& publisher2,
		communication::MockCommunication& receiver)
	{
		receiver.stop();
		publisher2.stop();
		publisher1.stop();

		std::cerr << "[FAIL] " << message << std::endl;
		return 1;
	}

	// 验证 step() 对 MockCommunication 的 take 队列只消费一次。
	int testMockCommunicationSingleTake()
	{
		communication::MockCommunication publisher1;
		communication::MockCommunication publisher2;
		communication::MockCommunication receiver;

		if (!publisher1.start(1) ||
			!publisher2.start(2) ||
			!receiver.start(9000))
		{
			return failMockTest(
				"failed to start Mock communication nodes",
				publisher1,
				publisher2,
				receiver);
		}

		detection::UavStateCache state_cache;
		monitoring::SystemStatusDataCollector collector;
		application::UavStateIngestionService service(
			receiver, state_cache, collector);

		if (!publisher1.publishState(makeState(1, 100)) ||
			!publisher2.publishState(makeState(2, 200)))
		{
			return failMockTest(
				"failed to publish Mock UAV states",
				publisher1,
				publisher2,
				receiver);
		}

		const application::UavStateIngestionReport first =
			service.step();
		const application::UavStateIngestionReport second =
			service.step();

		if (first.received_count != 2 ||
			first.inserted_count != 2 ||
			first.monitoring_mismatch_count != 0 ||
			second.received_count != 0 ||
			state_cache.size() != 2 ||
			collector.readLatest().latest_uav_states.size() != 2)
		{
			return failMockTest(
				"step did not consume one Mock batch exactly once",
				publisher1,
				publisher2,
				receiver);
		}

		// 再次发布相同时间戳，验证重复状态只累计一次丢弃数。
		if (!publisher1.publishState(makeState(1, 100)))
		{
			return failMockTest(
				"failed to publish duplicate Mock state",
				publisher1,
				publisher2,
				receiver);
		}

		const application::UavStateIngestionReport duplicate =
			service.step();
		const monitoring::SystemStatusMonitoringInput snapshot =
			collector.readLatest();

		if (duplicate.received_count != 1 ||
			duplicate.duplicate_count != 1 ||
			snapshot.dropped_state_count != 1)
		{
			return failMockTest(
				"duplicate Mock state was not counted exactly once",
				publisher1,
				publisher2,
				receiver);
		}

		receiver.stop();
		publisher2.stop();
		publisher1.stop();
		return 0;
	}
}

int main()
{
	if (!testBatchIngestionAndClassification() ||
		!testMonitoringMismatchIsReported())
	{
		return 1;
	}

	if (testMockCommunicationSingleTake() != 0)
	{
		return 1;
	}

	std::cout
		<< "UAV state ingestion service tests passed."
		<< std::endl;
	return 0;
}
