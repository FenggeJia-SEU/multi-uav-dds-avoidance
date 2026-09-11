#include "multi_uav/platform/RealUavUdpStateIngress.hpp"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

namespace multi_uav
{
namespace platform
{
namespace
{

bool isAsciiWhitespace(char value)
{
	return value == ' ' || value == '\t' || value == '\r' || value == '\n';
}

std::string trim(const std::string& value)
{
	std::size_t begin = 0;
	while (begin < value.size() && isAsciiWhitespace(value[begin]))
	{
		++begin;
	}

	std::size_t end = value.size();
	while (end > begin && isAsciiWhitespace(value[end - 1]))
	{
		--end;
	}

	return value.substr(begin, end - begin);
}

std::vector<std::string> splitFields(const std::string& packet)
{
	std::vector<std::string> fields;
	std::size_t field_begin = 0;

	for (std::size_t index = 0; index <= packet.size(); ++index)
	{
		if (index == packet.size() || packet[index] == ',')
		{
			fields.push_back(trim(packet.substr(field_begin, index - field_begin)));
			field_begin = index + 1;
		}
	}

	return fields;
}

bool parseUnsigned64(const std::string& text, std::uint64_t& output)
{
	if (text.empty() || text[0] == '-' || text[0] == '+')
	{
		return false;
	}

	errno = 0;
	char* end = nullptr;
	const unsigned long long value = std::strtoull(text.c_str(), &end, 10);

	if (errno == ERANGE || end == text.c_str() || end == nullptr || *end != '\0')
	{
		return false;
	}

	output = static_cast<std::uint64_t>(value);
	return true;
}

bool parseFiniteDouble(const std::string& text, double& output)
{
	if (text.empty())
	{
		return false;
	}

	errno = 0;
	char* end = nullptr;
	const double value = std::strtod(text.c_str(), &end);

	if (errno == ERANGE || end == text.c_str() || end == nullptr ||
		*end != '\0' || !std::isfinite(value))
	{
		return false;
	}

	output = value;
	return true;
}

RealUavUdpStateIngressStatus parsePacket(
	const char* data,
	std::size_t size,
	core::UavState& state)
{
	if (data == nullptr || size == 0)
	{
		return RealUavUdpStateIngressStatus::EmptyPacket;
	}

	if (size > kRealUavUdpStateMaxPacketBytes)
	{
		return RealUavUdpStateIngressStatus::PacketTooLarge;
	}

	const std::string packet = trim(std::string(data, size));
	if (packet.empty())
	{
		return RealUavUdpStateIngressStatus::EmptyPacket;
	}

	if (packet.find('\0') != std::string::npos)
	{
		return RealUavUdpStateIngressStatus::EmbeddedNull;
	}

	const std::vector<std::string> fields = splitFields(packet);
	if (fields.empty() || fields[0] != "UAV_STATE_V1")
	{
		return RealUavUdpStateIngressStatus::UnsupportedVersion;
	}

	if (fields.size() != 9)
	{
		return RealUavUdpStateIngressStatus::InvalidFieldCount;
	}

	std::uint64_t uav_id = 0;
	if (!parseUnsigned64(fields[1], uav_id) || uav_id == 0 ||
		uav_id > std::numeric_limits<core::UavId>::max())
	{
		return RealUavUdpStateIngressStatus::InvalidUavId;
	}

	std::uint64_t timestamp_ms = 0;
	if (!parseUnsigned64(fields[2], timestamp_ms) || timestamp_ms == 0)
	{
		return RealUavUdpStateIngressStatus::InvalidTimestamp;
	}

	core::UavState parsed;
	parsed.uav_id = static_cast<core::UavId>(uav_id);
	parsed.timestamp_ms = static_cast<core::TimestampMs>(timestamp_ms);

	if (!parseFiniteDouble(fields[3], parsed.position.east_m) ||
		!parseFiniteDouble(fields[4], parsed.position.north_m) ||
		!parseFiniteDouble(fields[5], parsed.position.up_m) ||
		!parseFiniteDouble(fields[6], parsed.velocity.east_mps) ||
		!parseFiniteDouble(fields[7], parsed.velocity.north_mps) ||
		!parseFiniteDouble(fields[8], parsed.velocity.up_mps))
	{
		return RealUavUdpStateIngressStatus::InvalidNumber;
	}

	state = parsed;
	return RealUavUdpStateIngressStatus::Accepted;
}

bool isValidConfig(const RealUavUdpStateIngressConfig& config)
{
	return config.expected_uav_id != 0 &&
		config.max_state_age_ms != 0 &&
		std::isfinite(config.max_horizontal_position_m) &&
		config.max_horizontal_position_m > 0.0 &&
		std::isfinite(config.min_up_m) &&
		std::isfinite(config.max_up_m) &&
		config.max_up_m > config.min_up_m &&
		std::isfinite(config.max_horizontal_speed_mps) &&
		config.max_horizontal_speed_mps > 0.0 &&
		std::isfinite(config.max_vertical_speed_mps) &&
		config.max_vertical_speed_mps > 0.0;
}

} // namespace

const char* toString(RealUavUdpStateIngressStatus status)
{
	switch (status)
	{
	case RealUavUdpStateIngressStatus::Accepted:
		return "accepted";
	case RealUavUdpStateIngressStatus::InvalidConfiguration:
		return "invalid_configuration";
	case RealUavUdpStateIngressStatus::EmptyPacket:
		return "empty_packet";
	case RealUavUdpStateIngressStatus::PacketTooLarge:
		return "packet_too_large";
	case RealUavUdpStateIngressStatus::EmbeddedNull:
		return "embedded_null";
	case RealUavUdpStateIngressStatus::UnsupportedVersion:
		return "unsupported_version";
	case RealUavUdpStateIngressStatus::InvalidFieldCount:
		return "invalid_field_count";
	case RealUavUdpStateIngressStatus::InvalidUavId:
		return "invalid_uav_id";
	case RealUavUdpStateIngressStatus::InvalidTimestamp:
		return "invalid_timestamp";
	case RealUavUdpStateIngressStatus::InvalidNumber:
		return "invalid_number";
	case RealUavUdpStateIngressStatus::UnexpectedUavId:
		return "unexpected_uav_id";
	case RealUavUdpStateIngressStatus::StaleTimestamp:
		return "stale_timestamp";
	case RealUavUdpStateIngressStatus::FutureTimestamp:
		return "future_timestamp";
	case RealUavUdpStateIngressStatus::NonMonotonicTimestamp:
		return "non_monotonic_timestamp";
	case RealUavUdpStateIngressStatus::HorizontalPositionExceeded:
		return "horizontal_position_exceeded";
	case RealUavUdpStateIngressStatus::AltitudeOutsideEnvelope:
		return "altitude_outside_envelope";
	case RealUavUdpStateIngressStatus::HorizontalSpeedExceeded:
		return "horizontal_speed_exceeded";
	case RealUavUdpStateIngressStatus::VerticalSpeedExceeded:
		return "vertical_speed_exceeded";
	case RealUavUdpStateIngressStatus::PublishFailed:
		return "publish_failed";
	default:
		return "unknown";
	}
}

RealUavUdpStateIngress::RealUavUdpStateIngress(
	const RealUavUdpStateIngressConfig& config,
	communication::ICommunication& communication)
	: config_(config),
	  communication_(communication),
	  has_accepted_timestamp_(false),
	  last_accepted_timestamp_(0)
{
}

RealUavUdpStateIngressStatus RealUavUdpStateIngress::processDatagram(
	const char* data,
	std::size_t size,
	core::TimestampMs now_ms)
{
	if (!isValidConfig(config_))
	{
		return RealUavUdpStateIngressStatus::InvalidConfiguration;
	}

	core::UavState state;
	const RealUavUdpStateIngressStatus parse_status =
		parsePacket(data, size, state);

	if (parse_status != RealUavUdpStateIngressStatus::Accepted)
	{
		return parse_status;
	}

	if (config_.expected_uav_id == 0 ||
		state.uav_id != config_.expected_uav_id)
	{
		return RealUavUdpStateIngressStatus::UnexpectedUavId;
	}

	if (state.timestamp_ms <= now_ms)
	{
		if (now_ms - state.timestamp_ms > config_.max_state_age_ms)
		{
			return RealUavUdpStateIngressStatus::StaleTimestamp;
		}
	}
	else if (state.timestamp_ms - now_ms > config_.max_future_skew_ms)
	{
		return RealUavUdpStateIngressStatus::FutureTimestamp;
	}

	if (has_accepted_timestamp_ &&
		state.timestamp_ms <= last_accepted_timestamp_)
	{
		return RealUavUdpStateIngressStatus::NonMonotonicTimestamp;
	}

	if (std::hypot(state.position.east_m, state.position.north_m) >
		config_.max_horizontal_position_m)
	{
		return RealUavUdpStateIngressStatus::HorizontalPositionExceeded;
	}

	if (state.position.up_m < config_.min_up_m ||
		state.position.up_m > config_.max_up_m)
	{
		return RealUavUdpStateIngressStatus::AltitudeOutsideEnvelope;
	}

	if (std::hypot(state.velocity.east_mps, state.velocity.north_mps) >
		config_.max_horizontal_speed_mps)
	{
		return RealUavUdpStateIngressStatus::HorizontalSpeedExceeded;
	}

	if (std::fabs(state.velocity.up_mps) > config_.max_vertical_speed_mps)
	{
		return RealUavUdpStateIngressStatus::VerticalSpeedExceeded;
	}

	if (!communication_.publishState(state))
	{
		return RealUavUdpStateIngressStatus::PublishFailed;
	}

	has_accepted_timestamp_ = true;
	last_accepted_timestamp_ = state.timestamp_ms;
	return RealUavUdpStateIngressStatus::Accepted;
}

void RealUavUdpStateIngress::reset()
{
	has_accepted_timestamp_ = false;
	last_accepted_timestamp_ = 0;
}

bool RealUavUdpStateIngress::hasAcceptedTimestamp() const
{
	return has_accepted_timestamp_;
}

core::TimestampMs RealUavUdpStateIngress::lastAcceptedTimestamp() const
{
	return last_accepted_timestamp_;
}

} // namespace platform
} // namespace multi_uav
