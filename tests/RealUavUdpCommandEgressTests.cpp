#include "multi_uav/platform/RealUavUdpCommandEgress.hpp"

#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace
{

using multi_uav::core::AvoidanceCommand;
using multi_uav::core::TimestampMs;
using multi_uav::platform::IRealUavUdpCommandDatagramSink;
using multi_uav::platform::RealUavUdpCommandEgress;
using multi_uav::platform::RealUavUdpCommandEgressConfig;
using multi_uav::platform::RealUavUdpCommandEgressStatus;

void require(bool condition, const char* message)
{
	if (!condition)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		std::exit(1);
	}
}

class RecordingSink final : public IRealUavUdpCommandDatagramSink
{
public:
	bool sendDatagram(const char* data, std::size_t size) override
	{
		if (fail_next_send)
		{
			fail_next_send = false;
			return false;
		}
		datagrams.emplace_back(data, size);
		return true;
	}

	bool fail_next_send = false;
	std::vector<std::string> datagrams;
};

RealUavUdpCommandEgressConfig validConfig()
{
	RealUavUdpCommandEgressConfig config;
	config.expected_uav_id = 3;
	config.max_command_age_ms = 300;
	config.max_future_skew_ms = 100;
	config.max_horizontal_speed_mps = 5.0;
	config.max_vertical_speed_mps = 2.0;
	return config;
}

AvoidanceCommand commandAt(TimestampMs timestamp_ms)
{
	AvoidanceCommand command;
	command.uav_id = 3;
	command.timestamp_ms = timestamp_ms;
	command.active = true;
	command.desired_velocity.east_mps = 3.0;
	command.desired_velocity.north_mps = 4.0;
	command.desired_velocity.up_mps = -2.0;
	return command;
}

void requireInvalidConfiguration(
	const RealUavUdpCommandEgressConfig& config,
	const char* message)
{
	RecordingSink sink;
	RealUavUdpCommandEgress egress(config, sink);
	require(egress.processCommand(commandAt(1000), 1000) ==
		RealUavUdpCommandEgressStatus::InvalidConfiguration,
		message);
	require(sink.datagrams.empty(),
		"invalid configuration must not call the sink");
}

void testValidCommandProducesExactVersionedDatagram()
{
	RecordingSink sink;
	RealUavUdpCommandEgress egress(validConfig(), sink);
	const AvoidanceCommand command = commandAt(1700000000000ULL);

	require(egress.processCommand(command, 1700000000300ULL) ==
		RealUavUdpCommandEgressStatus::Accepted,
		"exact age and speed boundaries accepted");
	require(sink.datagrams.size() == 1, "one datagram sent");
	require(sink.datagrams[0] ==
		"AVOIDANCE_COMMAND_V1,3,1700000000000,1700000000300,1,"
		"3.000000,4.000000,-2.000000",
		"wire record is deterministic");
	require(egress.hasSentTimestamp(), "sent timestamp recorded");
	require(egress.lastSentTimestamp() == 1700000000000ULL,
		"source timestamp preserved");
}

void testIdentityTimestampAndOrderingGates()
{
	RecordingSink sink;
	RealUavUdpCommandEgress egress(validConfig(), sink);

	AvoidanceCommand command = commandAt(1000);
	command.uav_id = 4;
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::UnexpectedUavId,
		"wrong target rejected");

	command = commandAt(0);
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::InvalidTimestamp,
		"zero timestamp rejected");

	command = commandAt(699);
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::StaleCommand,
		"command older than 300 ms rejected");

	command = commandAt(1101);
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::FutureCommand,
		"command beyond future skew rejected");

	command = commandAt(700);
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::Accepted,
		"exact stale boundary accepted");
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::NonMonotonicTimestamp,
		"duplicate timestamp rejected");
	command = commandAt(699);
	require(egress.processCommand(command, 699) ==
		RealUavUdpCommandEgressStatus::NonMonotonicTimestamp,
		"out-of-order timestamp rejected");

	egress.reset();
	require(!egress.hasSentTimestamp(), "reset clears ordering baseline");
	command = commandAt(1100);
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::Accepted,
		"exact future boundary accepted after reset");
}

void testVelocityAndConfigurationGates()
{
	RecordingSink sink;
	RealUavUdpCommandEgressConfig config = validConfig();
	config.expected_uav_id = 0;
	requireInvalidConfiguration(config, "nonzero target ID required");
	config = validConfig();
	config.max_command_age_ms = 0;
	requireInvalidConfiguration(config, "positive command age required");
	config = validConfig();
	config.min_command_age_ms = 301;
	requireInvalidConfiguration(config,
		"minimum command age cannot exceed initial age");
	config = validConfig();
	config.initial_command_age_ms = 301;
	requireInvalidConfiguration(config,
		"initial command age cannot exceed maximum age");
	config = validConfig();
	config.max_horizontal_speed_mps = 0.0;
	requireInvalidConfiguration(config,
		"positive horizontal speed limit required");
	config = validConfig();
	config.max_horizontal_speed_mps =
		std::numeric_limits<double>::quiet_NaN();
	requireInvalidConfiguration(config,
		"finite horizontal speed limit required");
	config = validConfig();
	config.max_vertical_speed_mps = -1.0;
	requireInvalidConfiguration(config,
		"positive vertical speed limit required");
	config = validConfig();
	config.max_vertical_speed_mps =
		std::numeric_limits<double>::infinity();
	requireInvalidConfiguration(config,
		"finite vertical speed limit required");

	RealUavUdpCommandEgress egress(validConfig(), sink);
	AvoidanceCommand command = commandAt(1000);
	command.desired_velocity.east_mps =
		std::numeric_limits<double>::quiet_NaN();
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::InvalidVelocity,
		"non-finite velocity rejected");

	command = commandAt(1000);
	command.desired_velocity.east_mps = 5.0;
	command.desired_velocity.north_mps = 0.01;
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::HorizontalSpeedExceeded,
		"horizontal norm above limit rejected");

	command = commandAt(1000);
	command.desired_velocity.up_mps = 2.01;
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::VerticalSpeedExceeded,
		"vertical magnitude above limit rejected");
	require(sink.datagrams.empty(),
		"rejected velocities must not call the sink");
}

void testSendFailureDoesNotAdvanceOrderingBaseline()
{
	RecordingSink sink;
	RealUavUdpCommandEgress egress(validConfig(), sink);
	AvoidanceCommand command = commandAt(1000);
	command.active = false;
	command.desired_velocity.east_mps = -0.0;
	command.desired_velocity.north_mps = 0.0;
	command.desired_velocity.up_mps = 0.0;

	sink.fail_next_send = true;
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::SendFailed,
		"sink failure reported");
	require(!egress.hasSentTimestamp(),
		"failed send does not advance ordering baseline");
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::Accepted,
		"same command can retry after send recovery");
	require(sink.datagrams.back() ==
		"AVOIDANCE_COMMAND_V1,3,1000,1300,0,0.000000,0.000000,0.000000",
		"inactive metadata preserves explicit zero velocity command");
}

void testValidityTimestampOverflowIsRejected()
{
	RecordingSink sink;
	RealUavUdpCommandEgress egress(validConfig(), sink);
	const AvoidanceCommand command = commandAt(
		std::numeric_limits<TimestampMs>::max() - 299);
	require(egress.processCommand(command, command.timestamp_ms) ==
		RealUavUdpCommandEgressStatus::InvalidTimestamp,
		"valid-until overflow rejected");
}

void testValidityWindowAdaptsToObservedCadenceWithinSafetyBounds()
{
	RecordingSink sink;
	RealUavUdpCommandEgressConfig config = validConfig();
	config.min_command_age_ms = 180;
	config.initial_command_age_ms = 300;
	config.max_command_age_ms = 300;
	RealUavUdpCommandEgress egress(config, sink);

	for (TimestampMs timestamp = 1000; timestamp <= 1400; timestamp += 50)
	{
		require(egress.processCommand(commandAt(timestamp), timestamp) ==
			RealUavUdpCommandEgressStatus::Accepted,
			"regular 20 Hz command accepted");
	}
	require(egress.currentValidityWindowMs() == 180,
		"regular 20 Hz cadence tightens validity to configured floor");
	require(sink.datagrams.back().find(",1400,1580,") != std::string::npos,
		"wire valid-until uses adaptive window");

	require(egress.processCommand(commandAt(1450), 1550) ==
		RealUavUdpCommandEgressStatus::Accepted,
		"bounded observed transport age is accepted");
	require(egress.currentValidityWindowMs() > 180 &&
		egress.currentValidityWindowMs() <= 300,
		"observed transport age widens validity within the ceiling");

	for (TimestampMs timestamp = 1550; timestamp <= 1950; timestamp += 100)
	{
		require(egress.processCommand(commandAt(timestamp), timestamp) ==
			RealUavUdpCommandEgressStatus::Accepted,
			"slower command cadence accepted");
	}
	require(egress.currentValidityWindowMs() > 180 &&
		egress.currentValidityWindowMs() <= 300,
		"slower cadence widens validity without exceeding DDS ceiling");

	egress.reset();
	require(egress.currentValidityWindowMs() == 300,
		"reset restores conservative initial validity");
}

} // namespace

int main()
{
	testValidCommandProducesExactVersionedDatagram();
	testIdentityTimestampAndOrderingGates();
	testVelocityAndConfigurationGates();
	testSendFailureDoesNotAdvanceOrderingBaseline();
	testValidityTimestampOverflowIsRejected();
	testValidityWindowAdaptsToObservedCadenceWithinSafetyBounds();
	std::cout << "[PASS] real UAV UDP command egress tests" << std::endl;
	return 0;
}
