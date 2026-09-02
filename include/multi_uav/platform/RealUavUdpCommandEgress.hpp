#pragma once

#include <cstddef>
#include <cstdint>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace platform
{

constexpr std::size_t kRealUavUdpCommandMaxPacketBytes = 256;

/**
 * @brief Transport-neutral sink used by the future UDP socket adapter.
 */
class IRealUavUdpCommandDatagramSink
{
public:
	virtual ~IRealUavUdpCommandDatagramSink() = default;

	virtual bool sendDatagram(const char* data, std::size_t size) = 0;
};

enum class RealUavUdpCommandEgressStatus : std::uint8_t
{
	Accepted = 0,
	InvalidConfiguration,
	UnexpectedUavId,
	InvalidTimestamp,
	StaleCommand,
	FutureCommand,
	NonMonotonicTimestamp,
	InvalidVelocity,
	HorizontalSpeedExceeded,
	VerticalSpeedExceeded,
	DatagramTooLarge,
	SendFailed
};

const char* toString(RealUavUdpCommandEgressStatus status);

struct RealUavUdpCommandEgressConfig
{
	core::UavId expected_uav_id = 0;
	core::TimestampMs max_command_age_ms = 300;
	core::TimestampMs max_future_skew_ms = 100;
	double max_horizontal_speed_mps = 0.0;
	double max_vertical_speed_mps = 0.0;
};

/**
 * @brief Validates and serializes one real-UAV velocity command.
 *
 * Wire format (ASCII, comma-separated):
 * AVOIDANCE_COMMAND_V1,uav_id,timestamp_ms,valid_until_ms,active,
 * east_mps,north_mps,up_mps
 *
 * This class owns no socket and performs no ROS 2, serial, arming or flight
 * control operation. The monotonic timestamp baseline advances only after the
 * injected datagram sink reports a successful send.
 */
class RealUavUdpCommandEgress
{
public:
	RealUavUdpCommandEgress(
		const RealUavUdpCommandEgressConfig& config,
		IRealUavUdpCommandDatagramSink& sink);

	RealUavUdpCommandEgressStatus processCommand(
		const core::AvoidanceCommand& command,
		core::TimestampMs now_ms);

	void reset();

	bool hasSentTimestamp() const;
	core::TimestampMs lastSentTimestamp() const;

private:
	RealUavUdpCommandEgressConfig config_;
	IRealUavUdpCommandDatagramSink& sink_;
	bool has_sent_timestamp_;
	core::TimestampMs last_sent_timestamp_;
};

} // namespace platform
} // namespace multi_uav
