#include "multi_uav/platform/RealUavUdpCommandIngress.hpp"
#include "multi_uav/platform/RealUavUdpCommandEgress.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

namespace
{

using multi_uav::core::TimestampMs;
using multi_uav::core::Velocity3D;
using multi_uav::platform::IRealUavUdpCommandDatagramSink;
using multi_uav::platform::RealUavCommandResolution;
using multi_uav::platform::RealUavUdpCommandEgress;
using multi_uav::platform::RealUavUdpCommandEgressConfig;
using multi_uav::platform::RealUavUdpCommandEgressStatus;
using multi_uav::platform::RealUavUdpCommandIngress;
using multi_uav::platform::RealUavUdpCommandIngressConfig;
using multi_uav::platform::RealUavUdpCommandIngressStatus;

void require(bool condition, const char* message)
{
	if (!condition)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		std::exit(1);
	}
}

class RecordingDatagramSink final :
	public IRealUavUdpCommandDatagramSink
{
public:
	bool sendDatagram(const char* data, std::size_t size) override
	{
		datagram.assign(data, size);
		return true;
	}

	std::string datagram;
};

RealUavUdpCommandIngressConfig validConfig()
{
	RealUavUdpCommandIngressConfig config;
	config.expected_uav_id = 3;
	config.max_validity_window_ms = 300;
	config.max_future_skew_ms = 100;
	config.max_horizontal_speed_mps = 5.0;
	config.max_vertical_speed_mps = 2.0;
	return config;
}

RealUavUdpCommandIngressStatus process(
	RealUavUdpCommandIngress& ingress,
	const std::string& packet,
	TimestampMs now_ms)
{
	return ingress.processDatagram(packet.data(), packet.size(), now_ms);
}

std::string commandPacket(
	TimestampMs timestamp_ms,
	TimestampMs valid_until_ms,
	const std::string& active = "1",
	const std::string& east = "3.0",
	const std::string& north = "4.0",
	const std::string& up = "-2.0")
{
	return "AVOIDANCE_COMMAND_V1,3," + std::to_string(timestamp_ms) + ',' +
		std::to_string(valid_until_ms) + ',' + active + ',' + east + ',' +
		north + ',' + up;
}

void testValidPacketAndWatchdogBoundaries()
{
	RealUavUdpCommandIngress ingress(validConfig());
	const std::string packet =
		"  AVOIDANCE_COMMAND_V1, 3, 1700000000000, 1700000000300, "
		"0, 3.0, 4.0, -2.0\r\n";
	require(process(ingress, packet, 1700000000300ULL) ==
		RealUavUdpCommandIngressStatus::Accepted,
		"exact validity and speed boundaries accepted");
	require(ingress.hasAcceptedCommand(), "accepted command recorded");
	require(ingress.lastAcceptedCommand().uav_id == 3,
		"target ID preserved");
	require(!ingress.lastAcceptedCommand().active,
		"inactive metadata preserved");
	require(ingress.lastValidUntilMs() == 1700000000300ULL,
		"valid-until timestamp preserved");

	Velocity3D velocity;
	require(ingress.resolveVelocity(1700000000300ULL, velocity) ==
		RealUavCommandResolution::FreshCommand,
		"command remains fresh at exact expiry boundary");
	require(velocity.east_mps == 3.0 && velocity.north_mps == 4.0 &&
		velocity.up_mps == -2.0,
		"inactive metadata still resolves the authoritative velocity");
	require(ingress.resolveVelocity(1700000000301ULL, velocity) ==
		RealUavCommandResolution::ConservativeStop,
		"command expires one millisecond after boundary");
	require(velocity.east_mps == 0.0 && velocity.north_mps == 0.0 &&
		velocity.up_mps == 0.0,
		"expired command resolves to zero velocity");
}

void testEgressRecordIsAcceptedEndToEnd()
{
	RecordingDatagramSink sink;
	RealUavUdpCommandEgressConfig egress_config;
	egress_config.expected_uav_id = 3;
	egress_config.max_command_age_ms = 300;
	egress_config.max_future_skew_ms = 100;
	egress_config.max_horizontal_speed_mps = 5.0;
	egress_config.max_vertical_speed_mps = 2.0;
	RealUavUdpCommandEgress egress(egress_config, sink);

	multi_uav::core::AvoidanceCommand command;
	command.uav_id = 3;
	command.timestamp_ms = 1000;
	command.active = false;
	command.desired_velocity.east_mps = 1.0;
	command.desired_velocity.north_mps = 2.0;
	command.desired_velocity.up_mps = 0.5;
	require(egress.processCommand(command, 1000) ==
		RealUavUdpCommandEgressStatus::Accepted,
		"egress generated command record");

	RealUavUdpCommandIngress ingress(validConfig());
	require(process(ingress, sink.datagram, 1000) ==
		RealUavUdpCommandIngressStatus::Accepted,
		"ingress accepts the exact egress V1 record");
	Velocity3D velocity;
	require(ingress.resolveVelocity(1000, velocity) ==
		RealUavCommandResolution::FreshCommand,
		"round-trip record resolves as fresh");
	require(velocity.east_mps == 1.0 && velocity.north_mps == 2.0 &&
		velocity.up_mps == 0.5,
		"round-trip velocity is unchanged");
}

void testMalformedPacketsAreRejected()
{
	RealUavUdpCommandIngress ingress(validConfig());
	require(ingress.processDatagram(nullptr, 0, 1000) ==
		RealUavUdpCommandIngressStatus::EmptyPacket,
		"empty packet rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V2,3,1000,1300,1,0,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::UnsupportedVersion,
		"unsupported version rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,3,1000,1300,1,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidFieldCount,
		"missing field rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,0,1000,1300,1,0,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidUavId,
		"zero target rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,+3,1000,1300,1,0,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidUavId,
		"signed target rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,4294967296,1000,1300,1,0,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidUavId,
		"target above uint32 range rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,3,0,1300,1,0,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidTimestamp,
		"zero timestamp rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,3,-1,1300,1,0,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidTimestamp,
		"negative timestamp rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,3,18446744073709551616,1300,1,0,0,0",
		1000) == RealUavUdpCommandIngressStatus::InvalidTimestamp,
		"timestamp above uint64 range rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,3,1000,1300,true,0,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidActiveFlag,
		"noncanonical active flag rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,3,1000,1300,1,nan,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidNumber,
		"NaN rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,3,1000,1300,1,0,inf,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidNumber,
		"infinity rejected");
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,3,1000,1300,1,1.0suffix,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::InvalidNumber,
		"numeric trailing characters rejected");

	std::string embedded_null = commandPacket(1000, 1300);
	embedded_null.insert(10, 1, '\0');
	require(process(ingress, embedded_null, 1000) ==
		RealUavUdpCommandIngressStatus::EmbeddedNull,
		"embedded null rejected");

	const std::string oversized(
		multi_uav::platform::kRealUavUdpCommandIngressMaxPacketBytes + 1,
		'x');
	require(process(ingress, oversized, 1000) ==
		RealUavUdpCommandIngressStatus::PacketTooLarge,
		"oversized packet rejected");
}

void testIdentityTimeWindowAndOrderingGates()
{
	RealUavUdpCommandIngress ingress(validConfig());
	require(process(ingress,
		"AVOIDANCE_COMMAND_V1,4,1000,1300,1,0,0,0", 1000) ==
		RealUavUdpCommandIngressStatus::UnexpectedUavId,
		"wrong target rejected");
	require(process(ingress, commandPacket(1000, 1000), 1000) ==
		RealUavUdpCommandIngressStatus::InvalidValidityWindow,
		"zero-length validity window rejected");
	require(process(ingress, commandPacket(1000, 999), 1000) ==
		RealUavUdpCommandIngressStatus::InvalidValidityWindow,
		"backward validity window rejected");
	require(process(ingress, commandPacket(1000, 1301), 1000) ==
		RealUavUdpCommandIngressStatus::InvalidValidityWindow,
		"validity window above configured maximum rejected");
	require(process(ingress, commandPacket(1000, 1300), 1301) ==
		RealUavUdpCommandIngressStatus::ExpiredCommand,
		"expired command rejected");
	require(process(ingress, commandPacket(1101, 1300), 1000) ==
		RealUavUdpCommandIngressStatus::FutureCommand,
		"command beyond future skew rejected");
	require(process(ingress, commandPacket(1100, 1300), 1000) ==
		RealUavUdpCommandIngressStatus::Accepted,
		"exact future skew boundary accepted");
	require(process(ingress, commandPacket(1100, 1300), 1100) ==
		RealUavUdpCommandIngressStatus::NonMonotonicTimestamp,
		"duplicate timestamp rejected");
	require(process(ingress, commandPacket(1099, 1299), 1099) ==
		RealUavUdpCommandIngressStatus::NonMonotonicTimestamp,
		"out-of-order timestamp rejected");
}

void requireInvalidConfiguration(
	const RealUavUdpCommandIngressConfig& config,
	const char* message)
{
	RealUavUdpCommandIngress ingress(config);
	require(process(ingress, commandPacket(1000, 1300), 1000) ==
		RealUavUdpCommandIngressStatus::InvalidConfiguration,
		message);
}

void testConfigurationAndVelocityLimits()
{
	RealUavUdpCommandIngressConfig config = validConfig();
	config.expected_uav_id = 0;
	requireInvalidConfiguration(config, "nonzero target required");
	config = validConfig();
	config.max_validity_window_ms = 0;
	requireInvalidConfiguration(config, "positive validity limit required");
	config = validConfig();
	config.max_horizontal_speed_mps = 0.0;
	requireInvalidConfiguration(config,
		"positive horizontal limit required");
	config = validConfig();
	config.max_horizontal_speed_mps =
		std::numeric_limits<double>::quiet_NaN();
	requireInvalidConfiguration(config, "finite horizontal limit required");
	config = validConfig();
	config.max_vertical_speed_mps = -1.0;
	requireInvalidConfiguration(config, "positive vertical limit required");
	config = validConfig();
	config.max_vertical_speed_mps =
		std::numeric_limits<double>::infinity();
	requireInvalidConfiguration(config, "finite vertical limit required");

	RealUavUdpCommandIngress ingress(validConfig());
	require(process(ingress,
		commandPacket(1000, 1300, "1", "5.0", "0.01", "0"),
		1000) == RealUavUdpCommandIngressStatus::HorizontalSpeedExceeded,
		"horizontal norm above limit rejected");
	require(process(ingress,
		commandPacket(1000, 1300, "1", "0", "0", "-2.01"),
		1000) == RealUavUdpCommandIngressStatus::VerticalSpeedExceeded,
		"vertical magnitude above limit rejected");
	require(!ingress.hasAcceptedCommand(),
		"rejected velocities do not replace watchdog state");
}

void testRejectedPacketDoesNotReplaceFreshCommandAndResetStops()
{
	RealUavUdpCommandIngress ingress(validConfig());
	Velocity3D velocity;
	require(ingress.resolveVelocity(1000, velocity) ==
		RealUavCommandResolution::ConservativeStop,
		"receiver starts fail-closed");
	require(process(ingress,
		commandPacket(1000, 1300, "1", "1", "2", "0.5"), 1000) ==
		RealUavUdpCommandIngressStatus::Accepted,
		"fresh command accepted");
	require(process(ingress,
		commandPacket(1100, 1400, "1", "6", "0", "0"), 1100) ==
		RealUavUdpCommandIngressStatus::HorizontalSpeedExceeded,
		"later unsafe command rejected");
	require(ingress.resolveVelocity(1200, velocity) ==
		RealUavCommandResolution::FreshCommand,
		"rejection leaves previous fresh command intact");
	require(velocity.east_mps == 1.0 && velocity.north_mps == 2.0 &&
		velocity.up_mps == 0.5,
		"previous safe velocity preserved");
	require(ingress.resolveVelocity(899, velocity) ==
		RealUavCommandResolution::ConservativeStop,
		"large backward clock jump fails closed");
	require(velocity.east_mps == 0.0 && velocity.north_mps == 0.0 &&
		velocity.up_mps == 0.0,
		"clock rollback resolves to zero velocity");
	ingress.reset();
	require(!ingress.hasAcceptedCommand(), "reset clears command state");
	require(ingress.resolveVelocity(1200, velocity) ==
		RealUavCommandResolution::ConservativeStop,
		"reset resolves to conservative stop");
}

} // namespace

int main()
{
	testValidPacketAndWatchdogBoundaries();
	testEgressRecordIsAcceptedEndToEnd();
	testMalformedPacketsAreRejected();
	testIdentityTimeWindowAndOrderingGates();
	testConfigurationAndVelocityLimits();
	testRejectedPacketDoesNotReplaceFreshCommandAndResetStops();
	std::cout << "[PASS] real UAV UDP command ingress tests" << std::endl;
	return 0;
}
