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
	core::TimestampMs min_command_age_ms = 200;
	core::TimestampMs initial_command_age_ms = 300;
	core::TimestampMs max_command_age_ms = 300;
	core::TimestampMs max_future_skew_ms = 100;
	double max_horizontal_speed_mps = 0.0;
	double max_vertical_speed_mps = 0.0;
	bool adaptive_command_age = true;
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
 * injected datagram sink reports a successful send. When adaptive command age
 * is enabled, the V1 valid_until field follows an EWMA of successful source
 * intervals and jitter while remaining inside configured safety bounds.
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
	core::TimestampMs currentValidityWindowMs() const;

private:
	core::TimestampMs projectedValidityWindowMs(
		core::TimestampMs command_timestamp_ms,
		core::TimestampMs now_ms,
		double& projected_period_ms,
		double& projected_jitter_ms,
		bool& projected_has_period) const;

	RealUavUdpCommandEgressConfig config_;
	IRealUavUdpCommandDatagramSink& sink_;
	bool has_sent_timestamp_;
	core::TimestampMs last_sent_timestamp_;
	bool has_period_estimate_;
	double smoothed_period_ms_;
	double smoothed_jitter_ms_;
	core::TimestampMs current_validity_window_ms_;
};

} // namespace platform
} // namespace multi_uav
