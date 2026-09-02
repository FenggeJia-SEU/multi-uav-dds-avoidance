#pragma once

#include <cstddef>
#include <cstdint>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace platform
{

constexpr std::size_t kRealUavUdpCommandIngressMaxPacketBytes = 256;

enum class RealUavUdpCommandIngressStatus : std::uint8_t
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
	InvalidValidityWindow,
	InvalidActiveFlag,
	InvalidNumber,
	UnexpectedUavId,
	ExpiredCommand,
	FutureCommand,
	NonMonotonicTimestamp,
	HorizontalSpeedExceeded,
	VerticalSpeedExceeded
};

const char* toString(RealUavUdpCommandIngressStatus status);

enum class RealUavCommandResolution : std::uint8_t
{
	FreshCommand = 0,
	ConservativeStop
};

struct RealUavUdpCommandIngressConfig
{
	core::UavId expected_uav_id = 0;
	core::TimestampMs max_validity_window_ms = 300;
	core::TimestampMs max_future_skew_ms = 100;
	double max_horizontal_speed_mps = 0.0;
	double max_vertical_speed_mps = 0.0;
};

/**
 * @brief Validates one V1 UDP command record for a real-UAV receiver.
 *
 * This class owns no socket and performs no ROS 2, serial, arming or flight
 * control operation. resolveVelocity() always returns a zero velocity when no
 * accepted command is fresh, providing the fail-closed watchdog decision for
 * a later Raspberry Pi adapter.
 */
class RealUavUdpCommandIngress
{
public:
	explicit RealUavUdpCommandIngress(
		const RealUavUdpCommandIngressConfig& config);

	RealUavUdpCommandIngressStatus processDatagram(
		const char* data,
		std::size_t size,
		core::TimestampMs now_ms);

	RealUavCommandResolution resolveVelocity(
		core::TimestampMs now_ms,
		core::Velocity3D& output_velocity) const;

	void reset();

	bool hasAcceptedCommand() const;
	const core::AvoidanceCommand& lastAcceptedCommand() const;
	core::TimestampMs lastValidUntilMs() const;

private:
	RealUavUdpCommandIngressConfig config_;
	bool has_accepted_command_;
	core::AvoidanceCommand last_accepted_command_;
	core::TimestampMs last_valid_until_ms_;
};

} // namespace platform
} // namespace multi_uav
