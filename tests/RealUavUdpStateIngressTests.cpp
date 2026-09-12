#include "multi_uav/platform/RealUavUdpStateIngress.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "multi_uav/communication/MockCommunication.hpp"

namespace
{

using multi_uav::communication::MockCommunication;
using multi_uav::core::TimestampMs;
using multi_uav::platform::RealUavUdpStateIngress;
using multi_uav::platform::RealUavUdpStateIngressConfig;
using multi_uav::platform::RealUavUdpStateIngressStatus;

RealUavUdpStateIngressConfig validConfig()
{
	RealUavUdpStateIngressConfig config;
	config.expected_uav_id = 3;
	config.max_state_age_ms = 1000;
	config.max_future_skew_ms = 1000;
	config.max_horizontal_position_m = 100.0;
	config.min_up_m = -5.0;
	config.max_up_m = 50.0;
	config.max_horizontal_speed_mps = 10.0;
	config.max_vertical_speed_mps = 10.0;
	return config;
}

void require(bool condition, const char* message)
{
	if (!condition)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		std::exit(1);
	}
}

RealUavUdpStateIngressStatus process(
	RealUavUdpStateIngress& ingress,
	const std::string& packet,
	TimestampMs now_ms)
{
	return ingress.processDatagram(packet.data(), packet.size(), now_ms);
}

void testValidPacketPublishesExactState()
{
	MockCommunication publisher;
	MockCommunication receiver;
	require(publisher.start(3), "start publisher");
	require(receiver.start(99), "start receiver");

	RealUavUdpStateIngressConfig config = validConfig();
	config.max_state_age_ms = 1000;
	config.max_future_skew_ms = 100;
	RealUavUdpStateIngress ingress(config, publisher);

	const std::string packet =
		"  UAV_STATE_V1, 3, 1700000000000, 1.25, -2.5, 3.75, "
		"4.5, -5.25, 0.125\r\n";
	require(
		process(ingress, packet, 1700000000500) ==
			RealUavUdpStateIngressStatus::Accepted,
		"valid state accepted");

	const std::vector<multi_uav::core::UavState> states =
		receiver.takeReceivedStates();
	require(states.size() == 1, "one state published");
	require(states[0].uav_id == 3, "uav id preserved");
	require(states[0].timestamp_ms == 1700000000000ULL,
		"source timestamp preserved");
	require(std::fabs(states[0].position.east_m - 1.25) < 1e-12,
		"east position preserved");
	require(std::fabs(states[0].position.north_m + 2.5) < 1e-12,
		"north position preserved");
	require(std::fabs(states[0].velocity.up_mps - 0.125) < 1e-12,
		"up velocity preserved");
	require(ingress.hasAcceptedTimestamp(), "timestamp baseline recorded");
	require(ingress.lastAcceptedTimestamp() == 1700000000000ULL,
		"accepted timestamp exposed");
}

void testMalformedPacketsAreRejected()
{
	MockCommunication publisher;
	require(publisher.start(3), "start malformed publisher");
	RealUavUdpStateIngressConfig config = validConfig();
	config.max_state_age_ms = 1000;
	config.max_future_skew_ms = 1000;
	RealUavUdpStateIngress ingress(config, publisher);

	require(ingress.processDatagram(nullptr, 0, 1000) ==
		RealUavUdpStateIngressStatus::EmptyPacket, "empty packet rejected");
	require(process(ingress, "UAV_STATE_V2,3,1000,1,2,3,4,5,6", 1000) ==
		RealUavUdpStateIngressStatus::UnsupportedVersion,
		"unknown protocol version rejected");
	require(process(ingress, "UAV_STATE_V1,3,1000,1,2,3,4,5", 1000) ==
		RealUavUdpStateIngressStatus::InvalidFieldCount,
		"missing field rejected");
	require(process(ingress, "UAV_STATE_V1,0,1000,1,2,3,4,5,6", 1000) ==
		RealUavUdpStateIngressStatus::InvalidUavId,
		"zero uav id rejected");
	require(process(ingress, "UAV_STATE_V1,3,0,1,2,3,4,5,6", 1000) ==
		RealUavUdpStateIngressStatus::InvalidTimestamp,
		"zero timestamp rejected");
	require(process(ingress, "UAV_STATE_V1,3,1000,nan,2,3,4,5,6", 1000) ==
		RealUavUdpStateIngressStatus::InvalidNumber,
		"NaN rejected");
	require(process(ingress, "UAV_STATE_V1,3,1000,1,2,3,4,5,inf", 1000) ==
		RealUavUdpStateIngressStatus::InvalidNumber,
		"infinity rejected");

	std::string embedded_null = "UAV_STATE_V1,3,1000,1,2,3,4,5,6";
	embedded_null.insert(10, 1, '\0');
	require(process(ingress, embedded_null, 1000) ==
		RealUavUdpStateIngressStatus::EmbeddedNull,
		"embedded null rejected");

	const std::string oversized(
		multi_uav::platform::kRealUavUdpStateMaxPacketBytes + 1,
		'x');
	require(process(ingress, oversized, 1000) ==
		RealUavUdpStateIngressStatus::PacketTooLarge,
		"oversized packet rejected");
}

void testIdentityFreshnessAndOrderingGates()
{
	MockCommunication publisher;
	require(publisher.start(3), "start gate publisher");
	RealUavUdpStateIngressConfig config = validConfig();
	config.max_state_age_ms = 100;
	config.max_future_skew_ms = 20;
	RealUavUdpStateIngress ingress(config, publisher);

	require(process(ingress, "UAV_STATE_V1,4,1000,1,2,3,4,5,6", 1000) ==
		RealUavUdpStateIngressStatus::UnexpectedUavId,
		"wrong source identity rejected");
	require(process(ingress, "UAV_STATE_V1,3,899,1,2,3,4,5,6", 1000) ==
		RealUavUdpStateIngressStatus::StaleTimestamp,
		"state older than boundary rejected");
	require(process(ingress, "UAV_STATE_V1,3,1021,1,2,3,4,5,6", 1000) ==
		RealUavUdpStateIngressStatus::FutureTimestamp,
		"state beyond future boundary rejected");
	require(process(ingress, "UAV_STATE_V1,3,900,1,2,3,4,5,6", 1000) ==
		RealUavUdpStateIngressStatus::Accepted,
		"exact stale boundary accepted");
	require(process(ingress, "UAV_STATE_V1,3,900,1,2,3,4,5,6", 1000) ==
		RealUavUdpStateIngressStatus::NonMonotonicTimestamp,
		"duplicate timestamp rejected");
	require(process(ingress, "UAV_STATE_V1,3,899,1,2,3,4,5,6", 900) ==
		RealUavUdpStateIngressStatus::NonMonotonicTimestamp,
		"out-of-order timestamp rejected");
	ingress.reset();
	require(!ingress.hasAcceptedTimestamp(), "reset clears ordering baseline");
	require(process(ingress, "UAV_STATE_V1,3,920,1,2,3,4,5,6", 900) ==
		RealUavUdpStateIngressStatus::Accepted,
		"exact future boundary accepted after reset");
}

void testPublishFailureDoesNotAdvanceTimestamp()
{
	MockCommunication publisher;
	RealUavUdpStateIngressConfig config = validConfig();
	config.max_state_age_ms = 100;
	config.max_future_skew_ms = 100;
	RealUavUdpStateIngress ingress(config, publisher);
	const std::string packet = "UAV_STATE_V1,3,1000,1,2,3,4,5,6";

	require(process(ingress, packet, 1000) ==
		RealUavUdpStateIngressStatus::PublishFailed,
		"stopped backend reports publish failure");
	require(!ingress.hasAcceptedTimestamp(),
		"failed publish does not advance baseline");
	require(publisher.start(3), "start publisher after failure");
	require(process(ingress, packet, 1000) ==
		RealUavUdpStateIngressStatus::Accepted,
		"same state can retry after backend recovery");
}

void testPhysicalEnvelopeRejectsImplausibleState()
{
	MockCommunication publisher;
	require(publisher.start(3), "start envelope publisher");
	RealUavUdpStateIngressConfig config = validConfig();
	config.max_vertical_speed_mps = 5.0;
	RealUavUdpStateIngress ingress(config, publisher);

	require(process(ingress,
		"UAV_STATE_V1,3,1000,80,60.001,1,0,0,0", 1000) ==
		RealUavUdpStateIngressStatus::HorizontalPositionExceeded,
		"horizontal position outside envelope rejected");
	require(process(ingress,
		"UAV_STATE_V1,3,1000,0,0,50.001,0,0,0", 1000) ==
		RealUavUdpStateIngressStatus::AltitudeOutsideEnvelope,
		"altitude outside envelope rejected");
	require(process(ingress,
		"UAV_STATE_V1,3,1000,0,0,1,8,6.001,0", 1000) ==
		RealUavUdpStateIngressStatus::HorizontalSpeedExceeded,
		"horizontal speed outside envelope rejected");
	require(process(ingress,
		"UAV_STATE_V1,3,1000,0,0,1,0,0,-5.001", 1000) ==
		RealUavUdpStateIngressStatus::VerticalSpeedExceeded,
		"vertical speed outside envelope rejected");
	require(!ingress.hasAcceptedTimestamp(),
		"rejected physical states do not advance ordering baseline");
	require(process(ingress,
		"UAV_STATE_V1,3,1000,80,60,-5,8,6,-5", 1000) ==
		RealUavUdpStateIngressStatus::Accepted,
		"exact lower physical envelope boundaries accepted");
	ingress.reset();
	require(process(ingress,
		"UAV_STATE_V1,3,1001,-80,-60,50,-8,-6,5", 1001) ==
		RealUavUdpStateIngressStatus::Accepted,
		"exact upper physical envelope boundaries accepted");
}

void testInvalidPhysicalEnvelopeFailsClosed()
{
	MockCommunication publisher;
	require(publisher.start(3), "start invalid envelope publisher");
	const std::string packet = "UAV_STATE_V1,3,1000,0,0,1,0,0,0";

	RealUavUdpStateIngressConfig invalid = validConfig();
	invalid.max_horizontal_position_m = 0.0;
	RealUavUdpStateIngress invalid_position(invalid, publisher);
	require(process(invalid_position, packet, 1000) ==
		RealUavUdpStateIngressStatus::InvalidConfiguration,
		"missing horizontal position limit fails closed");

	invalid = validConfig();
	invalid.max_up_m = invalid.min_up_m;
	RealUavUdpStateIngress invalid_altitude(invalid, publisher);
	require(process(invalid_altitude, packet, 1000) ==
		RealUavUdpStateIngressStatus::InvalidConfiguration,
		"empty altitude range fails closed");

	invalid = validConfig();
	invalid.max_horizontal_speed_mps = 0.0;
	RealUavUdpStateIngress invalid_horizontal_speed(invalid, publisher);
	require(process(invalid_horizontal_speed, packet, 1000) ==
		RealUavUdpStateIngressStatus::InvalidConfiguration,
		"missing horizontal speed limit fails closed");

	invalid = validConfig();
	invalid.max_vertical_speed_mps = 0.0;
	RealUavUdpStateIngress invalid_vertical_speed(invalid, publisher);
	require(process(invalid_vertical_speed, packet, 1000) ==
		RealUavUdpStateIngressStatus::InvalidConfiguration,
		"missing vertical speed limit fails closed");

	RealUavUdpStateIngressConfig exact_time = validConfig();
	exact_time.max_state_age_ms = 0;
	RealUavUdpStateIngress zero_age(exact_time, publisher);
	require(process(zero_age, packet, 1000) ==
		RealUavUdpStateIngressStatus::Accepted,
		"zero age remains valid for an exact-timestamp-only policy");
}

} // namespace

int main()
{
	testValidPacketPublishesExactState();
	testMalformedPacketsAreRejected();
	testIdentityFreshnessAndOrderingGates();
	testPublishFailureDoesNotAdvanceTimestamp();
	testPhysicalEnvelopeRejectsImplausibleState();
	testInvalidPhysicalEnvelopeFailsClosed();
	std::cout << "[PASS] real UAV UDP state ingress tests" << std::endl;
	return 0;
}
