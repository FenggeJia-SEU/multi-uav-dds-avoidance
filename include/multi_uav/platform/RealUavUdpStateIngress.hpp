#pragma once

#include <cstddef>
#include <cstdint>

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace platform
{

constexpr std::size_t kRealUavUdpStateMaxPacketBytes = 512;

/**
 * @brief Result of processing one read-only real-UAV state datagram.
 */
enum class RealUavUdpStateIngressStatus : std::uint8_t
{
	Accepted = 0,
	InvalidConfiguration,
	EmptyPacket,
	PacketTooLarge,
	EmbeddedNull,
	UnsupportedVersion,
	InvalidFieldCount,
	InvalidUavId,
	InvalidTimestamp,
	InvalidNumber,
	UnexpectedUavId,
	StaleTimestamp,
	FutureTimestamp,
	NonMonotonicTimestamp,
	HorizontalPositionExceeded,
	AltitudeOutsideEnvelope,
	HorizontalSpeedExceeded,
	VerticalSpeedExceeded,
	PublishFailed
};

const char* toString(RealUavUdpStateIngressStatus status);

struct RealUavUdpStateIngressConfig
{
	core::UavId expected_uav_id = 0;
	core::TimestampMs max_state_age_ms = 1000;
	core::TimestampMs max_future_skew_ms = 1000;
	double max_horizontal_position_m = 0.0;
	double min_up_m = 0.0;
	double max_up_m = 0.0;
	double max_horizontal_speed_mps = 0.0;
	double max_vertical_speed_mps = 0.0;
};

/**
 * @brief Validates a versioned UDP state packet and publishes UAV_STATE.
 *
 * Wire format (ASCII, comma-separated):
 * UAV_STATE_V1,uav_id,timestamp_ms,east_m,north_m,up_m,
 * east_mps,north_mps,up_mps
 *
 * This class is transport-neutral and performs no socket or flight-control
 * operations. A timestamp is committed only after ICommunication accepts the
 * state, so a transient publish failure can be retried safely.
 */
class RealUavUdpStateIngress
{
public:
	RealUavUdpStateIngress(
		const RealUavUdpStateIngressConfig& config,
		communication::ICommunication& communication);

	RealUavUdpStateIngressStatus processDatagram(
		const char* data,
		std::size_t size,
		core::TimestampMs now_ms);

	void reset();

	bool hasAcceptedTimestamp() const;
	core::TimestampMs lastAcceptedTimestamp() const;

private:
	RealUavUdpStateIngressConfig config_;
	communication::ICommunication& communication_;
	bool has_accepted_timestamp_;
	core::TimestampMs last_accepted_timestamp_;
};

} // namespace platform
} // namespace multi_uav
