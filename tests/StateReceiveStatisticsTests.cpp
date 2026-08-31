#include "multi_uav/application/StateReceiveStatisticsForwarder.hpp"

#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

#include <iostream>
#include <limits>
#include <string>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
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

	core::UavState makeState(core::TimestampMs timestamp_ms)
	{
		core::UavState state;
		state.uav_id = 1;
		state.timestamp_ms = timestamp_ms;
		state.position.east_m = 10.0;
		state.position.north_m = 20.0;
		state.position.up_m = 30.0;
		state.velocity.east_mps = 1.0;
		state.velocity.north_mps = 2.0;
		state.velocity.up_mps = 0.0;
		return state;
	}

	class FakeStatisticsSource final :
		public communication::IStateReceiveStatisticsSource
	{
	public:
		communication::StateReceiveStatistics pending;

		communication::StateReceiveStatistics
			takeStateReceiveStatistics() override
		{
			const communication::StateReceiveStatistics result = pending;
			pending = communication::StateReceiveStatistics();
			return result;
		}
	};

	// 验证三类拒绝数量相加时不会发生无符号整数回绕。
	bool testDroppedCountSaturation()
	{
		communication::StateReceiveStatistics statistics;
		statistics.accepted_state_count = 20;
		statistics.duplicate_state_count =
			std::numeric_limits<std::uint64_t>::max() - 1;
		statistics.out_of_order_state_count = 1;
		statistics.invalid_state_count = 1;

		return check(
			statistics.droppedStateCount() ==
				std::numeric_limits<std::uint64_t>::max(),
			"transport drop total saturates at uint64 maximum");
	}

	// 验证转发器只转入通信层拒绝数，并且一次增量不会重复累计。
	bool testStatisticsForwarding()
	{
		FakeStatisticsSource source;
		source.pending.accepted_state_count = 9;
		source.pending.duplicate_state_count = 2;
		source.pending.out_of_order_state_count = 3;
		source.pending.invalid_state_count = 1;

		monitoring::SystemStatusDataCollector collector;
		application::StateReceiveStatisticsForwarder forwarder(
			source, collector);

		const communication::StateReceiveStatistics first =
			forwarder.forward();
		const communication::StateReceiveStatistics second =
			forwarder.forward();
		const monitoring::SystemStatusMonitoringInput snapshot =
			collector.readLatest();

		return
			check(first.accepted_state_count == 9,
				"forwarder returns the accepted count for diagnostics") &&
			check(first.droppedStateCount() == 6,
				"forwarder returns all transport rejection classes") &&
			check(second.accepted_state_count == 0 &&
				second.droppedStateCount() == 0,
				"second forwarding drains no duplicate increment") &&
			check(snapshot.dropped_state_count == 6,
				"collector receives transport drops exactly once");
	}

	// Mock 不在通信边界过滤状态，因此这里只统计成功进入接收队列的数量。
	bool testMockAcceptedStatisticsAndRestartReset()
	{
		communication::MockCommunication publisher;
		communication::MockCommunication receiver;

		if (!publisher.start(1) || !receiver.start(2))
		{
			publisher.stop();
			receiver.stop();
			return check(false, "Mock nodes start for statistics test");
		}

		if (!publisher.publishState(makeState(100)) ||
			!publisher.publishState(makeState(200)))
		{
			publisher.stop();
			receiver.stop();
			return check(false, "Mock states publish for statistics test");
		}

		const communication::StateReceiveStatistics first =
			receiver.takeStateReceiveStatistics();
		const communication::StateReceiveStatistics second =
			receiver.takeStateReceiveStatistics();

		if (!check(first.accepted_state_count == 2,
			"Mock counts both enqueued states as accepted") ||
			!check(first.droppedStateCount() == 0,
				"Mock transport does not duplicate application filtering") ||
			!check(second.accepted_state_count == 0 &&
				second.droppedStateCount() == 0,
				"Mock statistics use take-and-clear semantics"))
		{
			publisher.stop();
			receiver.stop();
			return false;
		}

		receiver.stop();
		if (!receiver.start(2))
		{
			publisher.stop();
			return check(false, "Mock receiver restarts after stop");
		}

		const communication::StateReceiveStatistics restarted =
			receiver.takeStateReceiveStatistics();
		receiver.stop();
		publisher.stop();

		return check(restarted.accepted_state_count == 0 &&
			restarted.droppedStateCount() == 0,
			"Mock restart begins with an empty statistics window");
	}
}

int main()
{
	if (!testDroppedCountSaturation() ||
		!testStatisticsForwarding() ||
		!testMockAcceptedStatisticsAndRestartReset())
	{
		return 1;
	}

	std::cout << "State receive statistics tests passed." << std::endl;
	return 0;
}
