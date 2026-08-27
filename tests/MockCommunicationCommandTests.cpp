#include <cstdlib>
#include <iostream>

#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/core/Types.hpp"

namespace
{
	using multi_uav::communication::MockCommunication;
	using multi_uav::core::AvoidanceCommand;
	using multi_uav::core::UavId;

	int fail(const char* message)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		return EXIT_FAILURE;
	}

	/**
	 * @brief Creates a simple avoidance command for testing.
	 */
	AvoidanceCommand makeCommand(
		UavId target_id,
		multi_uav::core::TimestampMs timestamp_ms,
		double east_mps)
	{
		AvoidanceCommand command;
		command.uav_id = target_id;
		command.timestamp_ms = timestamp_ms;
		command.active = true;
		command.desired_velocity.east_mps = east_mps;
		return command;
	}

	/**
	 * @brief Compares the command fields used by this test.
	 */
	bool sameCommand(
		const AvoidanceCommand& lhs,
		const AvoidanceCommand& rhs)
	{
		return
			lhs.uav_id == rhs.uav_id &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.active == rhs.active &&
			lhs.desired_velocity.east_mps ==
			rhs.desired_velocity.east_mps;
	}
} // namespace

int main()
{
	MockCommunication sender;
	MockCommunication receiver;

	// Start two independent Mock communication nodes.
	if (!sender.start(1) || !receiver.start(2))
	{
		return fail("failed to start Mock communication nodes");
	}

	AvoidanceCommand output;

	// An empty command cache must return false.
	if (receiver.takeLatestAvoidanceCommand(output))
	{
		return fail("empty receiver returned a command");
	}

	// Target UAV ID zero is invalid and must be rejected.
	const AvoidanceCommand invalid = makeCommand(0, 100, 1.0);

	if (sender.publishAvoidanceCommand(invalid))
	{
		return fail("command with target UAV 0 was accepted");
	}

	// Publish three commands out of timestamp order:
	// 100 ms, 300 ms, then a delayed 200 ms command.
	const AvoidanceCommand oldest = makeCommand(2, 100, 1.0);
	const AvoidanceCommand newest = makeCommand(2, 300, 3.0);
	const AvoidanceCommand delayed = makeCommand(2, 200, 2.0);

	if (!sender.publishAvoidanceCommand(oldest) ||
		!sender.publishAvoidanceCommand(newest) ||
		!sender.publishAvoidanceCommand(delayed))
	{
		return fail("failed to publish valid commands");
	}

	// Only the newest command with timestamp 300 may be returned.
	if (!receiver.takeLatestAvoidanceCommand(output) ||
		!sameCommand(output, newest))
	{
		return fail("receiver did not return the newest command");
	}

	// A successful take consumes the command exactly once.
	if (receiver.takeLatestAvoidanceCommand(output))
	{
		return fail("command was returned more than once");
	}

	// An old delayed command must remain invalid even after take().
	if (!sender.publishAvoidanceCommand(delayed))
	{
		return fail("failed to publish delayed command");
	}

	if (receiver.takeLatestAvoidanceCommand(output))
	{
		return fail("old command was accepted after take");
	}

	// A node may publish and receive a command targeted at itself.
	const AvoidanceCommand self_command =
		makeCommand(1, 400, 4.0);

	if (!sender.publishAvoidanceCommand(self_command) ||
		!sender.takeLatestAvoidanceCommand(output) ||
		!sameCommand(output, self_command))
	{
		return fail("self-targeted command was not delivered");
	}

	// Stop the receiving node and clear its pending command state.
	receiver.stop();

	const AvoidanceCommand after_stop =
		makeCommand(2, 500, 5.0);

	// Like a DDS DataWriter, publication may succeed even when
	// no matching receiver is currently running.
	if (!sender.publishAvoidanceCommand(after_stop))
	{
		return fail("DDS-style write without reader should succeed");
	}

	// A stopped receiver must not expose a command.
	if (receiver.takeLatestAvoidanceCommand(output))
	{
		return fail("stopped receiver returned a command");
	}

	sender.stop();

	// A stopped sender must reject publication.
	if (sender.publishAvoidanceCommand(self_command))
	{
		return fail("stopped sender published a command");
	}

	std::cout
		<< "[PASS] Mock avoidance command channel test"
		<< std::endl;

	return EXIT_SUCCESS;
}