#include "multi_uav/platform/RealUavUdpCommandEgress.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <string>

namespace multi_uav
{
namespace platform
{
namespace
{

bool isFiniteVelocity(const core::Velocity3D& velocity)
{
	return std::isfinite(velocity.east_mps) &&
		std::isfinite(velocity.north_mps) &&
		std::isfinite(velocity.up_mps);
}

bool isValidConfig(const RealUavUdpCommandEgressConfig& config)
{
	return config.expected_uav_id != 0 &&
		config.min_command_age_ms != 0 &&
		config.min_command_age_ms <= config.initial_command_age_ms &&
		config.initial_command_age_ms <= config.max_command_age_ms &&
		std::isfinite(config.max_horizontal_speed_mps) &&
		config.max_horizontal_speed_mps > 0.0 &&
		std::isfinite(config.max_vertical_speed_mps) &&
		config.max_vertical_speed_mps > 0.0;
}

double canonicalZero(double value)
{
	return value == 0.0 ? 0.0 : value;
}

std::string serializeCommand(
	const core::AvoidanceCommand& command,
	core::TimestampMs valid_until_ms)
{
	std::ostringstream output;
	output.imbue(std::locale::classic());
	output << "AVOIDANCE_COMMAND_V1,"
		<< command.uav_id << ','
		<< command.timestamp_ms << ','
		<< valid_until_ms << ','
		<< (command.active ? 1 : 0) << ','
		<< std::fixed << std::setprecision(6)
		<< canonicalZero(command.desired_velocity.east_mps) << ','
		<< canonicalZero(command.desired_velocity.north_mps) << ','
		<< canonicalZero(command.desired_velocity.up_mps);
	return output.str();
}

} // namespace

const char* toString(RealUavUdpCommandEgressStatus status)
{
	switch (status)
	{
	case RealUavUdpCommandEgressStatus::Accepted:
		return "accepted";
	case RealUavUdpCommandEgressStatus::InvalidConfiguration:
		return "invalid_configuration";
	case RealUavUdpCommandEgressStatus::UnexpectedUavId:
		return "unexpected_uav_id";
	case RealUavUdpCommandEgressStatus::InvalidTimestamp:
		return "invalid_timestamp";
	case RealUavUdpCommandEgressStatus::StaleCommand:
		return "stale_command";
	case RealUavUdpCommandEgressStatus::FutureCommand:
		return "future_command";
	case RealUavUdpCommandEgressStatus::NonMonotonicTimestamp:
		return "non_monotonic_timestamp";
	case RealUavUdpCommandEgressStatus::InvalidVelocity:
		return "invalid_velocity";
	case RealUavUdpCommandEgressStatus::HorizontalSpeedExceeded:
		return "horizontal_speed_exceeded";
	case RealUavUdpCommandEgressStatus::VerticalSpeedExceeded:
		return "vertical_speed_exceeded";
	case RealUavUdpCommandEgressStatus::DatagramTooLarge:
		return "datagram_too_large";
	case RealUavUdpCommandEgressStatus::SendFailed:
		return "send_failed";
	default:
		return "unknown";
	}
}

RealUavUdpCommandEgress::RealUavUdpCommandEgress(
	const RealUavUdpCommandEgressConfig& config,
	IRealUavUdpCommandDatagramSink& sink)
	: config_(config),
	  sink_(sink),
	  has_sent_timestamp_(false),
	  last_sent_timestamp_(0),
	  has_period_estimate_(false),
	  smoothed_period_ms_(0.0),
	  smoothed_jitter_ms_(0.0),
	  current_validity_window_ms_(config.initial_command_age_ms)
{
}

core::TimestampMs RealUavUdpCommandEgress::projectedValidityWindowMs(
	core::TimestampMs command_timestamp_ms,
	core::TimestampMs now_ms,
	double& projected_period_ms,
	double& projected_jitter_ms,
	bool& projected_has_period) const
{
	projected_period_ms = smoothed_period_ms_;
	projected_jitter_ms = smoothed_jitter_ms_;
	projected_has_period = has_period_estimate_;
	if (!config_.adaptive_command_age || !has_sent_timestamp_)
	{
		return config_.adaptive_command_age
			? config_.initial_command_age_ms
			: config_.max_command_age_ms;
	}

	const double interval_ms = static_cast<double>(
		command_timestamp_ms - last_sent_timestamp_);
	if (!projected_has_period)
	{
		projected_period_ms = interval_ms;
		projected_jitter_ms = 0.0;
		projected_has_period = true;
	}
	else
	{
		// A slow EWMA avoids widening the flight watchdog after one outlier.
		const double deviation_ms = std::fabs(
			interval_ms - projected_period_ms);
		projected_period_ms = 0.875 * projected_period_ms +
			0.125 * interval_ms;
		projected_jitter_ms = 0.75 * projected_jitter_ms +
			0.25 * deviation_ms;
	}

	const double observed_age_ms = now_ms > command_timestamp_ms
		? static_cast<double>(now_ms - command_timestamp_ms)
		: 0.0;
	// Three observed periods, source jitter and current transport/queue age
	// tolerate measured variation while the configured ceiling stays fail-safe.
	const double requested_ms = std::ceil(
		3.0 * projected_period_ms + 2.0 * projected_jitter_ms +
		observed_age_ms);
	const double bounded_ms = std::max(
		static_cast<double>(config_.min_command_age_ms),
		std::min(static_cast<double>(config_.max_command_age_ms),
			requested_ms));
	return static_cast<core::TimestampMs>(bounded_ms);
}

RealUavUdpCommandEgressStatus RealUavUdpCommandEgress::processCommand(
	const core::AvoidanceCommand& command,
	core::TimestampMs now_ms)
{
	if (!isValidConfig(config_))
	{
		return RealUavUdpCommandEgressStatus::InvalidConfiguration;
	}

	if (command.uav_id == 0 || command.uav_id != config_.expected_uav_id)
	{
		return RealUavUdpCommandEgressStatus::UnexpectedUavId;
	}

	if (command.timestamp_ms == 0)
	{
		return RealUavUdpCommandEgressStatus::InvalidTimestamp;
	}

	if (has_sent_timestamp_ && command.timestamp_ms <= last_sent_timestamp_)
	{
		return RealUavUdpCommandEgressStatus::NonMonotonicTimestamp;
	}

	double projected_period_ms = 0.0;
	double projected_jitter_ms = 0.0;
	bool projected_has_period = false;
	const core::TimestampMs validity_window_ms = projectedValidityWindowMs(
		command.timestamp_ms,
		now_ms,
		projected_period_ms,
		projected_jitter_ms,
		projected_has_period);
	if (command.timestamp_ms >
		std::numeric_limits<core::TimestampMs>::max() - validity_window_ms)
	{
		return RealUavUdpCommandEgressStatus::InvalidTimestamp;
	}

	if (command.timestamp_ms <= now_ms)
	{
		if (now_ms - command.timestamp_ms > validity_window_ms)
		{
			return RealUavUdpCommandEgressStatus::StaleCommand;
		}
	}
	else if (command.timestamp_ms - now_ms > config_.max_future_skew_ms)
	{
		return RealUavUdpCommandEgressStatus::FutureCommand;
	}

	if (!isFiniteVelocity(command.desired_velocity))
	{
		return RealUavUdpCommandEgressStatus::InvalidVelocity;
	}

	const double horizontal_speed = std::hypot(
		command.desired_velocity.east_mps,
		command.desired_velocity.north_mps);
	if (horizontal_speed > config_.max_horizontal_speed_mps)
	{
		return RealUavUdpCommandEgressStatus::HorizontalSpeedExceeded;
	}

	if (std::fabs(command.desired_velocity.up_mps) >
		config_.max_vertical_speed_mps)
	{
		return RealUavUdpCommandEgressStatus::VerticalSpeedExceeded;
	}

	const core::TimestampMs valid_until_ms =
		command.timestamp_ms + validity_window_ms;
	const std::string datagram = serializeCommand(command, valid_until_ms);
	if (datagram.size() > kRealUavUdpCommandMaxPacketBytes)
	{
		return RealUavUdpCommandEgressStatus::DatagramTooLarge;
	}

	if (!sink_.sendDatagram(datagram.data(), datagram.size()))
	{
		return RealUavUdpCommandEgressStatus::SendFailed;
	}

	has_sent_timestamp_ = true;
	last_sent_timestamp_ = command.timestamp_ms;
	has_period_estimate_ = projected_has_period;
	smoothed_period_ms_ = projected_period_ms;
	smoothed_jitter_ms_ = projected_jitter_ms;
	current_validity_window_ms_ = validity_window_ms;
	return RealUavUdpCommandEgressStatus::Accepted;
}

void RealUavUdpCommandEgress::reset()
{
	has_sent_timestamp_ = false;
	last_sent_timestamp_ = 0;
	has_period_estimate_ = false;
	smoothed_period_ms_ = 0.0;
	smoothed_jitter_ms_ = 0.0;
	current_validity_window_ms_ = config_.initial_command_age_ms;
}

bool RealUavUdpCommandEgress::hasSentTimestamp() const
{
	return has_sent_timestamp_;
}

core::TimestampMs RealUavUdpCommandEgress::lastSentTimestamp() const
{
	return last_sent_timestamp_;
}

core::TimestampMs RealUavUdpCommandEgress::currentValidityWindowMs() const
{
	return current_validity_window_ms_;
}

} // namespace platform
} // namespace multi_uav
