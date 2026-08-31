#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <thread>
#include <vector>

namespace
{
	namespace core = multi_uav::core;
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
		state.position.north_m = static_cast<double>(timestamp_ms);
		state.position.up_m = 10.0;
		state.velocity.east_mps = 1.0;
		state.velocity.north_mps = 2.0;
		state.velocity.up_mps = 0.0;
		return state;
	}

	// 验证运行标志、最新状态排序和计算耗时窗口的基本语义。
	bool testSnapshotAndComputeWindow()
	{
		monitoring::SystemStatusDataCollector collector;
		collector.setExperimentRunning(true);
		collector.setCommunicationHealthy(true);

		if (!check(
			collector.recordState(makeState(2, 200)) ==
				monitoring::StateObservationResult::Accepted,
			"UAV 2 state is accepted") ||
			!check(
				collector.recordState(makeState(1, 100)) ==
					monitoring::StateObservationResult::Accepted,
				"UAV 1 state is accepted") ||
			!check(collector.recordComputeTime(2.5),
				"first compute time is accepted") ||
			!check(collector.recordComputeTime(8.0),
				"larger compute time is accepted") ||
			!check(collector.recordComputeTime(3.0),
				"smaller compute time is accepted"))
		{
			return false;
		}

		const monitoring::SystemStatusMonitoringInput first =
			collector.readLatest();

		if (!check(first.experiment_running,
			"experiment flag is preserved") ||
			!check(first.communication_healthy,
				"communication flag is preserved") ||
			!check(first.latest_uav_states.size() == 2,
				"two latest UAV states are returned") ||
			!check(first.latest_uav_states[0].uav_id == 1 &&
				first.latest_uav_states[1].uav_id == 2,
				"snapshot is ordered by UAV ID") ||
			!check(std::fabs(first.max_compute_time_ms - 8.0) < 1e-9,
				"compute window keeps its maximum") ||
			!check(first.dropped_state_count == 0,
				"accepted inputs do not increase drop count"))
		{
			return false;
		}

		const monitoring::SystemStatusMonitoringInput second =
			collector.readLatest();

		return
			check(second.latest_uav_states.size() == 2,
				"latest states persist across reads") &&
			check(second.experiment_running &&
				second.communication_healthy,
				"status flags persist across reads") &&
			check(second.max_compute_time_ms == 0.0,
				"compute window resets after read");
	}

	// 验证重复、乱序、非法状态和外部丢弃事件的累计统计。
	bool testStateFilteringAndDropCount()
	{
		monitoring::SystemStatusDataCollector collector;

		if (!check(
			collector.recordState(makeState(1, 100)) ==
				monitoring::StateObservationResult::Accepted,
			"initial state is accepted") ||
			!check(
				collector.recordState(makeState(1, 100)) ==
					monitoring::StateObservationResult::Duplicate,
				"duplicate timestamp is rejected") ||
			!check(
				collector.recordState(makeState(1, 99)) ==
					monitoring::StateObservationResult::OutOfOrder,
				"older timestamp is rejected"))
		{
			return false;
		}

		core::UavState zero_id = makeState(0, 200);
		core::UavState non_finite = makeState(2, 200);
		non_finite.position.east_m =
			std::numeric_limits<double>::quiet_NaN();

		if (!check(
			collector.recordState(zero_id) ==
				monitoring::StateObservationResult::Invalid,
			"zero UAV ID is rejected") ||
			!check(
				collector.recordState(non_finite) ==
					monitoring::StateObservationResult::Invalid,
				"non-finite kinematics are rejected"))
		{
			return false;
		}

		collector.recordDroppedStates(3);

		if (!check(
			collector.recordState(makeState(1, 200)) ==
				monitoring::StateObservationResult::Accepted,
			"newer state replaces the cached state"))
		{
			return false;
		}

		const monitoring::SystemStatusMonitoringInput input =
			collector.readLatest();

		return
			check(input.dropped_state_count == 7,
				"all rejected and external drops are accumulated") &&
			check(input.latest_uav_states.size() == 1 &&
				input.latest_uav_states.front().timestamp_ms == 200,
				"rejected states do not replace the newest state");
	}

	// 验证非法计算耗时不会污染后续 SYSTEM_STATUS 快照。
	bool testInvalidComputeTime()
	{
		monitoring::SystemStatusDataCollector collector;

		if (!check(!collector.recordComputeTime(-1.0),
			"negative compute time is rejected") ||
			!check(!collector.recordComputeTime(
				std::numeric_limits<double>::quiet_NaN()),
				"NaN compute time is rejected") ||
			!check(!collector.recordComputeTime(
				std::numeric_limits<double>::infinity()),
				"infinite compute time is rejected"))
		{
			return false;
		}

		const monitoring::SystemStatusMonitoringInput input =
			collector.readLatest();

		return
			check(input.max_compute_time_ms == 0.0,
				"invalid compute times leave the window at zero") &&
			check(input.dropped_state_count == 0,
				"invalid compute times are not counted as state drops");
	}

	// 验证累计计数饱和以及新会话 reset 语义。
	bool testSaturationAndReset()
	{
		monitoring::SystemStatusDataCollector collector;
		const std::uint64_t maximum =
			std::numeric_limits<std::uint64_t>::max();

		collector.setExperimentRunning(true);
		collector.setCommunicationHealthy(true);
		collector.recordState(makeState(1, 100));
		collector.recordComputeTime(4.0);
		collector.recordDroppedStates(maximum - 2);
		collector.recordDroppedStates(10);

		if (!check(
			collector.readLatest().dropped_state_count == maximum,
			"drop count saturates instead of overflowing"))
		{
			return false;
		}

		collector.reset();
		const monitoring::SystemStatusMonitoringInput reset_input =
			collector.readLatest();

		return
			check(!reset_input.experiment_running &&
				!reset_input.communication_healthy,
				"reset clears runtime flags") &&
			check(reset_input.latest_uav_states.empty(),
				"reset clears latest states") &&
			check(reset_input.dropped_state_count == 0,
				"reset clears cumulative drops") &&
			check(reset_input.max_compute_time_ms == 0.0,
				"reset clears compute window");
	}

	// 验证多个接收或算法线程可以同时写入同一个采集器。
	bool testConcurrentRecording()
	{
		monitoring::SystemStatusDataCollector collector;
		std::vector<std::thread> workers;

		for (core::UavId uav_id = 1; uav_id <= 4; ++uav_id)
		{
			workers.emplace_back([&collector, uav_id]()
			{
				for (core::TimestampMs timestamp = 1;
					timestamp <= 1000;
					++timestamp)
				{
					collector.recordState(
						makeState(uav_id, timestamp));

					collector.recordComputeTime(
						static_cast<double>(timestamp));
				}
			});
		}

		for (std::thread& worker : workers)
		{
			worker.join();
		}

		const monitoring::SystemStatusMonitoringInput input =
			collector.readLatest();

		if (!check(input.latest_uav_states.size() == 4,
			"concurrent recording retains all UAVs") ||
			!check(input.dropped_state_count == 0,
				"monotonic per-UAV updates are not dropped") ||
			!check(std::fabs(input.max_compute_time_ms - 1000.0) < 1e-9,
				"concurrent compute recording keeps the global maximum"))
		{
			return false;
		}

		for (const core::UavState& state : input.latest_uav_states)
		{
			if (!check(state.timestamp_ms == 1000,
				"each UAV retains its newest concurrent state"))
			{
				return false;
			}
		}

		return true;
	}
}

int main()
{
	if (!testSnapshotAndComputeWindow() ||
		!testStateFilteringAndDropCount() ||
		!testInvalidComputeTime() ||
		!testSaturationAndReset() ||
		!testConcurrentRecording())
	{
		return 1;
	}

	std::cout
		<< "System status data collector tests passed."
		<< std::endl;
	return 0;
}
