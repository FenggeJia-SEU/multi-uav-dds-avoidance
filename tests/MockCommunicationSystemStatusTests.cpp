#include "multi_uav/communication/MockCommunication.hpp"

#include <cstdlib>
#include <iostream>
#include <limits>
#include <vector>

namespace
{
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;

	core::SystemStatus makeStatus(
		std::uint32_t reporter_id,
		std::uint64_t sequence_number,
		core::SystemHealthLevel health_level)
	{
		core::SystemStatus status;
		status.reporter_id = reporter_id;
		status.sequence_number = sequence_number;
		status.timestamp_ms = 10000 + sequence_number;
		status.health_level = health_level;
		status.experiment_running = true;
		status.communication_healthy = true;
		status.active_uav_count = 3;
		status.stale_uav_count = 1;
		status.dropped_state_count = 2;
		status.max_state_age_ms = 120;
		status.max_compute_time_ms = 1.5;
		return status;
	}

	bool sameStatus(
		const core::SystemStatus& lhs,
		const core::SystemStatus& rhs)
	{
		return lhs.reporter_id == rhs.reporter_id &&
			lhs.sequence_number == rhs.sequence_number &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.health_level == rhs.health_level &&
			lhs.experiment_running == rhs.experiment_running &&
			lhs.communication_healthy == rhs.communication_healthy &&
			lhs.active_uav_count == rhs.active_uav_count &&
			lhs.stale_uav_count == rhs.stale_uav_count &&
			lhs.dropped_state_count == rhs.dropped_state_count &&
			lhs.max_state_age_ms == rhs.max_state_age_ms &&
			lhs.max_compute_time_ms == rhs.max_compute_time_ms;
	}

	const core::SystemStatus* findStatus(
		const std::vector<core::SystemStatus>& statuses,
		std::uint32_t reporter_id)
	{
		for (const core::SystemStatus& status : statuses)
		{
			if (status.reporter_id == reporter_id)
			{
				return &status;
			}
		}

		return nullptr;
	}

	bool testInvalidStatusIsRejected()
	{
		communication::MockCommunication publisher;

		core::SystemStatus status =
			makeStatus(
				1001,
				1,
				core::SystemHealthLevel::HEALTHY);

		// 通信节点尚未启动时不允许发布。
		if (publisher.publishSystemStatus(status))
		{
			return false;
		}

		if (!publisher.start(1001))
		{
			return false;
		}

		core::SystemStatus wrong_reporter = status;
		wrong_reporter.reporter_id = 9999;

		if (publisher.publishSystemStatus(wrong_reporter))
		{
			return false;
		}

		core::SystemStatus invalid_health = status;
		invalid_health.health_level =
			static_cast<core::SystemHealthLevel>(255);

		if (publisher.publishSystemStatus(invalid_health))
		{
			return false;
		}

		core::SystemStatus invalid_compute_time = status;
		invalid_compute_time.max_compute_time_ms =
			std::numeric_limits<double>::quiet_NaN();

		if (publisher.publishSystemStatus(invalid_compute_time))
		{
			return false;
		}

		invalid_compute_time.max_compute_time_ms = -1.0;

		if (publisher.publishSystemStatus(invalid_compute_time))
		{
			return false;
		}

		return true;
	}

	bool testStatusIsBroadcastToRunningNodes()
	{
		communication::MockCommunication publisher;
		communication::MockCommunication receiver_a;
		communication::MockCommunication receiver_b;

		if (!publisher.start(1101) ||
			!receiver_a.start(1102) ||
			!receiver_b.start(1103))
		{
			return false;
		}

		const core::SystemStatus expected =
			makeStatus(
				1101,
				7,
				core::SystemHealthLevel::DEGRADED);

		if (!publisher.publishSystemStatus(expected))
		{
			return false;
		}

		const std::vector<core::SystemStatus> received_a =
			receiver_a.takeReceivedSystemStatuses();

		const std::vector<core::SystemStatus> received_b =
			receiver_b.takeReceivedSystemStatuses();

		const std::vector<core::SystemStatus> received_self =
			publisher.takeReceivedSystemStatuses();

		return received_a.size() == 1 &&
			received_b.size() == 1 &&
			received_self.size() == 1 &&
			sameStatus(received_a.front(), expected) &&
			sameStatus(received_b.front(), expected) &&
			sameStatus(received_self.front(), expected);
	}

	bool testLatestStatusIsKeptPerReporter()
	{
		communication::MockCommunication publisher_a;
		communication::MockCommunication publisher_b;
		communication::MockCommunication receiver;

		if (!publisher_a.start(1201) ||
			!publisher_b.start(1202) ||
			!receiver.start(1299))
		{
			return false;
		}

		const core::SystemStatus first =
			makeStatus(
				1201,
				1,
				core::SystemHealthLevel::HEALTHY);

		const core::SystemStatus latest =
			makeStatus(
				1201,
				3,
				core::SystemHealthLevel::CRITICAL);

		const core::SystemStatus out_of_order =
			makeStatus(
				1201,
				2,
				core::SystemHealthLevel::DEGRADED);

		const core::SystemStatus second_reporter =
			makeStatus(
				1202,
				4,
				core::SystemHealthLevel::HEALTHY);

		if (!publisher_a.publishSystemStatus(first) ||
			!publisher_a.publishSystemStatus(latest) ||
			!publisher_a.publishSystemStatus(out_of_order) ||
			!publisher_b.publishSystemStatus(second_reporter))
		{
			return false;
		}

		const std::vector<core::SystemStatus> received =
			receiver.takeReceivedSystemStatuses();

		const core::SystemStatus* reporter_a =
			findStatus(received, 1201);

		const core::SystemStatus* reporter_b =
			findStatus(received, 1202);

		return received.size() == 2 &&
			reporter_a != nullptr &&
			reporter_b != nullptr &&
			sameStatus(*reporter_a, latest) &&
			sameStatus(*reporter_b, second_reporter);
	}

	bool testTakeClearsPendingButRetainsSequenceBaseline()
	{
		communication::MockCommunication publisher;
		communication::MockCommunication receiver;

		if (!publisher.start(1301) ||
			!receiver.start(1302))
		{
			return false;
		}

		const core::SystemStatus first =
			makeStatus(
				1301,
				10,
				core::SystemHealthLevel::HEALTHY);

		if (!publisher.publishSystemStatus(first))
		{
			return false;
		}

		if (receiver.takeReceivedSystemStatuses().size() != 1)
		{
			return false;
		}

		if (!receiver.takeReceivedSystemStatuses().empty())
		{
			return false;
		}

		// 已经取走的重复序列号不能重新进入待处理缓存。
		if (!publisher.publishSystemStatus(first))
		{
			return false;
		}

		if (!receiver.takeReceivedSystemStatuses().empty())
		{
			return false;
		}

		const core::SystemStatus newer =
			makeStatus(
				1301,
				11,
				core::SystemHealthLevel::DEGRADED);

		if (!publisher.publishSystemStatus(newer))
		{
			return false;
		}

		const std::vector<core::SystemStatus> received =
			receiver.takeReceivedSystemStatuses();

		return received.size() == 1 &&
			sameStatus(received.front(), newer);
	}

	bool testRestartClearsSequenceBaseline()
	{
		communication::MockCommunication publisher;
		communication::MockCommunication receiver;

		if (!publisher.start(1401) ||
			!receiver.start(1402))
		{
			return false;
		}

		const core::SystemStatus high_sequence =
			makeStatus(
				1401,
				20,
				core::SystemHealthLevel::HEALTHY);

		if (!publisher.publishSystemStatus(high_sequence) ||
			receiver.takeReceivedSystemStatuses().size() != 1)
		{
			return false;
		}

		receiver.stop();

		if (!receiver.start(1402))
		{
			return false;
		}

		const core::SystemStatus restarted_sequence =
			makeStatus(
				1401,
				1,
				core::SystemHealthLevel::HEALTHY);

		if (!publisher.publishSystemStatus(restarted_sequence))
		{
			return false;
		}

		const std::vector<core::SystemStatus> received =
			receiver.takeReceivedSystemStatuses();

		return received.size() == 1 &&
			sameStatus(received.front(), restarted_sequence);
	}

	int fail(const char* name)
	{
		std::cerr << "[FAIL] " << name << std::endl;
		return EXIT_FAILURE;
	}
}

int main()
{
	if (!testInvalidStatusIsRejected())
	{
		return fail("invalid system status is rejected");
	}

	if (!testStatusIsBroadcastToRunningNodes())
	{
		return fail("system status is broadcast to running nodes");
	}

	if (!testLatestStatusIsKeptPerReporter())
	{
		return fail("latest system status is kept per reporter");
	}

	if (!testTakeClearsPendingButRetainsSequenceBaseline())
	{
		return fail("take clears pending status and retains sequence baseline");
	}

	if (!testRestartClearsSequenceBaseline())
	{
		return fail("restart clears system status sequence baseline");
	}

	std::cout
		<< "[PASS] Mock system status channel test"
		<< std::endl;

	return EXIT_SUCCESS;
}