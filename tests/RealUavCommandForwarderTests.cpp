#include "multi_uav/platform/RealUavCommandForwarder.hpp"

#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "multi_uav/communication/MockCommunication.hpp"

namespace
{

using multi_uav::communication::MockCommunication;
using multi_uav::core::AvoidanceCommand;
using multi_uav::core::TimestampMs;
using multi_uav::core::UavId;
using multi_uav::platform::IRealUavUdpCommandDatagramSink;
using multi_uav::platform::RealUavCommandForwarder;
using multi_uav::platform::RealUavCommandForwarderStatus;
using multi_uav::platform::RealUavCommandForwarderStepResult;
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
		++attempt_count;
		if (remaining_failures != 0)
		{
			--remaining_failures;
			return false;
		}
		datagrams.emplace_back(data, size);
		return true;
	}

	std::size_t remaining_failures = 0;
	std::size_t attempt_count = 0;
	std::vector<std::string> datagrams;
};

RealUavUdpCommandEgressConfig validConfig(UavId id)
{
	RealUavUdpCommandEgressConfig config;
	config.expected_uav_id = id;
	config.max_command_age_ms = 300;
	config.max_future_skew_ms = 100;
	config.max_horizontal_speed_mps = 5.0;
	config.max_vertical_speed_mps = 2.0;
	return config;
}

AvoidanceCommand commandAt(
	UavId id,
	TimestampMs timestamp_ms,
	double east_mps = 1.0)
{
	AvoidanceCommand command;
	command.uav_id = id;
	command.timestamp_ms = timestamp_ms;
	command.active = true;
	command.desired_velocity.east_mps = east_mps;
	command.desired_velocity.north_mps = 0.5;
	command.desired_velocity.up_mps = 0.25;
	return command;
}

void testNoCommandDoesNotCallSink()
{
	MockCommunication receiver;
	require(receiver.start(31), "start empty receiver");
	RecordingSink sink;
	RealUavCommandForwarder forwarder(
		validConfig(31), receiver, sink);

	const RealUavCommandForwarderStepResult result = forwarder.step(1000);
	require(result.status == RealUavCommandForwarderStatus::NoCommand,
		"empty source reports no command");
	require(!result.source_command_taken && !result.has_egress_status,
		"empty source does not report egress work");
	require(sink.attempt_count == 0, "empty source does not call sink");
	receiver.stop();
}

void testValidCommandIsForwardedExactlyOnce()
{
	MockCommunication sender;
	MockCommunication receiver;
	require(sender.start(40) && receiver.start(41),
		"start forwarding nodes");
	RecordingSink sink;
	RealUavCommandForwarder forwarder(
		validConfig(41), receiver, sink);
	require(sender.publishAvoidanceCommand(commandAt(41, 1000)),
		"publish forwarding command");

	const RealUavCommandForwarderStepResult first = forwarder.step(1000);
	require(first.status == RealUavCommandForwarderStatus::Forwarded,
		"valid command forwarded");
	require(first.source_command_taken && first.has_egress_status &&
		first.egress_status == RealUavUdpCommandEgressStatus::Accepted,
		"forward result exposes accepted egress status");
	require(first.command_timestamp_ms == 1000,
		"forward result exposes source timestamp");
	require(first.validity_window_ms == 300,
		"forward result exposes the actual command validity window");
	require(sink.datagrams.size() == 1 && sink.datagrams[0] ==
		"AVOIDANCE_COMMAND_V1,41,1000,1300,1,1.000000,0.500000,0.250000",
		"forwarder emits exact V1 record");

	const RealUavCommandForwarderStepResult second = forwarder.step(1001);
	require(second.status == RealUavCommandForwarderStatus::NoCommand,
		"successfully forwarded command is consumed once");
	require(sink.attempt_count == 1, "successful command is not repeated");
	receiver.stop();
	sender.stop();
}

void testRejectedCommandIsNotRetried()
{
	MockCommunication sender;
	MockCommunication receiver;
	require(sender.start(50) && receiver.start(51),
		"start rejection nodes");
	RecordingSink sink;
	RealUavCommandForwarder forwarder(
		validConfig(51), receiver, sink);
	require(sender.publishAvoidanceCommand(commandAt(51, 1000, 6.0)),
		"publish unsafe command");

	const RealUavCommandForwarderStepResult rejected =
		forwarder.step(1000);
	require(rejected.status == RealUavCommandForwarderStatus::Rejected,
		"unsafe command rejected");
	require(rejected.has_egress_status &&
		rejected.egress_status ==
			RealUavUdpCommandEgressStatus::HorizontalSpeedExceeded,
		"rejection reason preserved");
	require(!forwarder.hasRetryPending(),
		"validation failure is not retained for retry");
	require(forwarder.step(1001).status ==
		RealUavCommandForwarderStatus::NoCommand,
		"rejected command is consumed once");
	require(sink.attempt_count == 0, "rejected command never calls sink");
	receiver.stop();
	sender.stop();
}

void testSendFailureRetriesSameCommand()
{
	MockCommunication sender;
	MockCommunication receiver;
	require(sender.start(60) && receiver.start(61),
		"start retry nodes");
	RecordingSink sink;
	sink.remaining_failures = 1;
	RealUavCommandForwarder forwarder(
		validConfig(61), receiver, sink);
	require(sender.publishAvoidanceCommand(commandAt(61, 1000)),
		"publish retry command");

	const RealUavCommandForwarderStepResult failed = forwarder.step(1000);
	require(failed.status == RealUavCommandForwarderStatus::RetryPending &&
		failed.egress_status == RealUavUdpCommandEgressStatus::SendFailed,
		"send failure retained for retry");
	require(failed.source_command_taken && forwarder.hasRetryPending() &&
		forwarder.pendingTimestampMs() == 1000,
		"pending retry preserves source timestamp");

	const RealUavCommandForwarderStepResult retried = forwarder.step(1001);
	require(retried.status == RealUavCommandForwarderStatus::Forwarded,
		"pending command forwarded after sink recovery");
	require(!retried.source_command_taken,
		"retry does not require a duplicate source command");
	require(!forwarder.hasRetryPending() && sink.attempt_count == 2 &&
		sink.datagrams.size() == 1,
		"successful retry clears pending state");
	receiver.stop();
	sender.stop();
}

void testRetryExpiresAndNewerCommandSupersedesPending()
{
	MockCommunication sender;
	MockCommunication receiver;
	require(sender.start(70) && receiver.start(71),
		"start supersession nodes");
	RecordingSink sink;
	sink.remaining_failures = 1;
	RealUavCommandForwarder forwarder(
		validConfig(71), receiver, sink);
	require(sender.publishAvoidanceCommand(commandAt(71, 1000)),
		"publish first pending command");
	require(forwarder.step(1000).status ==
		RealUavCommandForwarderStatus::RetryPending,
		"first command becomes pending");

	require(sender.publishAvoidanceCommand(commandAt(71, 1100, 2.0)),
		"publish newer replacement command");
	const RealUavCommandForwarderStepResult replacement =
		forwarder.step(1100);
	require(replacement.status == RealUavCommandForwarderStatus::Forwarded &&
		replacement.source_command_taken &&
		replacement.command_timestamp_ms == 1100,
		"newer source command supersedes pending retry");
	require(sink.datagrams.size() == 1 &&
		sink.datagrams[0].find(",1100,1400,") != std::string::npos,
		"replacement datagram carries newer timestamp");

	RecordingSink expiring_sink;
	expiring_sink.remaining_failures = 1;
	MockCommunication expiring_receiver;
	require(expiring_receiver.start(72), "start expiring receiver");
	RealUavCommandForwarder expiring_forwarder(
		validConfig(72), expiring_receiver, expiring_sink);
	require(sender.publishAvoidanceCommand(commandAt(72, 2000)),
		"publish expiring retry command");
	require(expiring_forwarder.step(2000).status ==
		RealUavCommandForwarderStatus::RetryPending,
		"expiring command becomes pending");
	const RealUavCommandForwarderStepResult expired =
		expiring_forwarder.step(2301);
	require(expired.status == RealUavCommandForwarderStatus::Rejected &&
		expired.egress_status == RealUavUdpCommandEgressStatus::StaleCommand,
		"pending retry cannot outlive command freshness");
	require(!expiring_forwarder.hasRetryPending(),
		"expired retry is cleared");

	expiring_receiver.stop();
	receiver.stop();
	sender.stop();
}

void testOlderSourceCannotRollBackPendingRetry()
{
	MockCommunication sender;
	MockCommunication receiver;
	require(sender.start(75) && receiver.start(76),
		"start rollback-protection nodes");
	RecordingSink sink;
	sink.remaining_failures = 1;
	RealUavCommandForwarder forwarder(
		validConfig(76), receiver, sink);
	require(sender.publishAvoidanceCommand(commandAt(76, 1000)),
		"publish rollback baseline command");
	require(forwarder.step(1000).status ==
		RealUavCommandForwarderStatus::RetryPending,
		"rollback baseline becomes pending");

	// Restarting the source resets its own deduplication baseline. The
	// forwarder must still refuse to replace timestamp 1000 with 900.
	receiver.stop();
	require(receiver.start(76), "restart rollback source");
	require(sender.publishAvoidanceCommand(commandAt(76, 900, 2.0)),
		"publish older command after source restart");
	const RealUavCommandForwarderStepResult result = forwarder.step(900);
	require(result.status == RealUavCommandForwarderStatus::Forwarded &&
		result.source_command_taken && result.command_timestamp_ms == 1000,
		"older source timestamp cannot replace pending retry");
	require(sink.datagrams.size() == 1 &&
		sink.datagrams[0].find(",1000,1300,") != std::string::npos,
		"pending newer command is the one forwarded");

	receiver.stop();
	sender.stop();
}

void testResetClearsPendingRetry()
{
	MockCommunication sender;
	MockCommunication receiver;
	require(sender.start(80) && receiver.start(81),
		"start reset nodes");
	RecordingSink sink;
	sink.remaining_failures = 1;
	RealUavCommandForwarder forwarder(
		validConfig(81), receiver, sink);
	require(sender.publishAvoidanceCommand(commandAt(81, 1000)),
		"publish reset command");
	require(forwarder.step(1000).status ==
		RealUavCommandForwarderStatus::RetryPending,
		"reset command becomes pending");

	forwarder.reset();
	require(!forwarder.hasRetryPending() &&
		forwarder.pendingTimestampMs() == 0,
		"reset clears pending retry");
	require(forwarder.step(1001).status ==
		RealUavCommandForwarderStatus::NoCommand,
		"reset does not synthesize output");
	require(sink.attempt_count == 1,
		"reset prevents another send attempt");
	receiver.stop();
	sender.stop();
}

} // namespace

int main()
{
	testNoCommandDoesNotCallSink();
	testValidCommandIsForwardedExactlyOnce();
	testRejectedCommandIsNotRetried();
	testSendFailureRetriesSameCommand();
	testRetryExpiresAndNewerCommandSupersedesPending();
	testOlderSourceCannotRollBackPendingRetry();
	testResetClearsPendingRetry();
	std::cout << "[PASS] real UAV command forwarder tests" << std::endl;
	return 0;
}
