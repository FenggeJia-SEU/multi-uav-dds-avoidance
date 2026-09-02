#include "multi_uav/platform/RealUavUdpCommandIngress.hpp"

#include <cmath>
#include <limits>
#include <locale>
#include <sstream>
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
			fields.push_back(trim(
				packet.substr(field_begin, index - field_begin)));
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

	std::istringstream input(text);
	input.imbue(std::locale::classic());
	input >> std::noskipws >> output;
	return input && input.eof();
}

bool parseFiniteDouble(const std::string& text, double& output)
{
	if (text.empty())
	{
		return false;
	}

	std::istringstream input(text);
	input.imbue(std::locale::classic());
	input >> std::noskipws >> output;
	return input && input.eof() && std::isfinite(output);
}

bool isValidConfig(const RealUavUdpCommandIngressConfig& config)
{
	return config.expected_uav_id != 0 &&
		config.max_validity_window_ms != 0 &&
		std::isfinite(config.max_horizontal_speed_mps) &&
		config.max_horizontal_speed_mps > 0.0 &&
		std::isfinite(config.max_vertical_speed_mps) &&
		config.max_vertical_speed_mps > 0.0;
}

RealUavUdpCommandIngressStatus parsePacket(
	const char* data,
	std::size_t size,
	core::AvoidanceCommand& command,
	core::TimestampMs& valid_until_ms)
{
	if (data == nullptr || size == 0)
	{
		return RealUavUdpCommandIngressStatus::EmptyPacket;
	}

	if (size > kRealUavUdpCommandIngressMaxPacketBytes)
	{
		return RealUavUdpCommandIngressStatus::PacketTooLarge;
	}

	const std::string packet = trim(std::string(data, size));
	if (packet.empty())
	{
		return RealUavUdpCommandIngressStatus::EmptyPacket;
	}

	if (packet.find('\0') != std::string::npos)
	{
		return RealUavUdpCommandIngressStatus::EmbeddedNull;
	}

	const std::vector<std::string> fields = splitFields(packet);
	if (fields.empty() || fields[0] != "AVOIDANCE_COMMAND_V1")
	{
		return RealUavUdpCommandIngressStatus::UnsupportedVersion;
	}

	if (fields.size() != 8)
	{
		return RealUavUdpCommandIngressStatus::InvalidFieldCount;
	}

	std::uint64_t uav_id = 0;
	if (!parseUnsigned64(fields[1], uav_id) || uav_id == 0 ||
		uav_id > std::numeric_limits<core::UavId>::max())
	{
		return RealUavUdpCommandIngressStatus::InvalidUavId;
	}

	std::uint64_t timestamp_ms = 0;
	if (!parseUnsigned64(fields[2], timestamp_ms) || timestamp_ms == 0)
	{
		return RealUavUdpCommandIngressStatus::InvalidTimestamp;
	}

	std::uint64_t parsed_valid_until_ms = 0;
	if (!parseUnsigned64(fields[3], parsed_valid_until_ms) ||
		parsed_valid_until_ms == 0)
	{
		return RealUavUdpCommandIngressStatus::InvalidValidityWindow;
	}

	if (fields[4] != "0" && fields[4] != "1")
	{
		return RealUavUdpCommandIngressStatus::InvalidActiveFlag;
	}

	core::AvoidanceCommand parsed;
	parsed.uav_id = static_cast<core::UavId>(uav_id);
	parsed.timestamp_ms = static_cast<core::TimestampMs>(timestamp_ms);
	parsed.active = fields[4] == "1";

	if (!parseFiniteDouble(
			fields[5], parsed.desired_velocity.east_mps) ||
		!parseFiniteDouble(
			fields[6], parsed.desired_velocity.north_mps) ||
		!parseFiniteDouble(
			fields[7], parsed.desired_velocity.up_mps))
	{
		return RealUavUdpCommandIngressStatus::InvalidNumber;
	}

	command = parsed;
	valid_until_ms = static_cast<core::TimestampMs>(parsed_valid_until_ms);
	return RealUavUdpCommandIngressStatus::Accepted;
}

} // namespace

const char* toString(RealUavUdpCommandIngressStatus status)
{
	switch (status)
	{
	case RealUavUdpCommandIngressStatus::Accepted:
		return "accepted";
	case RealUavUdpCommandIngressStatus::InvalidConfiguration:
		return "invalid_configuration";
	case RealUavUdpCommandIngressStatus::EmptyPacket:
		return "empty_packet";
	case RealUavUdpCommandIngressStatus::PacketTooLarge:
		return "packet_too_large";
	case RealUavUdpCommandIngressStatus::EmbeddedNull:
		return "embedded_null";
	case RealUavUdpCommandIngressStatus::UnsupportedVersion:
		return "unsupported_version";
	case RealUavUdpCommandIngressStatus::InvalidFieldCount:
		return "invalid_field_count";
	case RealUavUdpCommandIngressStatus::InvalidUavId:
		return "invalid_uav_id";
	case RealUavUdpCommandIngressStatus::InvalidTimestamp:
		return "invalid_timestamp";
	case RealUavUdpCommandIngressStatus::InvalidValidityWindow:
		return "invalid_validity_window";
	case RealUavUdpCommandIngressStatus::InvalidActiveFlag:
		return "invalid_active_flag";
	case RealUavUdpCommandIngressStatus::InvalidNumber:
		return "invalid_number";
	case RealUavUdpCommandIngressStatus::UnexpectedUavId:
		return "unexpected_uav_id";
	case RealUavUdpCommandIngressStatus::ExpiredCommand:
		return "expired_command";
	case RealUavUdpCommandIngressStatus::FutureCommand:
		return "future_command";
	case RealUavUdpCommandIngressStatus::NonMonotonicTimestamp:
		return "non_monotonic_timestamp";
	case RealUavUdpCommandIngressStatus::HorizontalSpeedExceeded:
		return "horizontal_speed_exceeded";
	case RealUavUdpCommandIngressStatus::VerticalSpeedExceeded:
		return "vertical_speed_exceeded";
	default:
		return "unknown";
	}
}

RealUavUdpCommandIngress::RealUavUdpCommandIngress(
	const RealUavUdpCommandIngressConfig& config)
	: config_(config),
	  has_accepted_command_(false),
	  last_accepted_command_(),
	  last_valid_until_ms_(0)
{
}

RealUavUdpCommandIngressStatus RealUavUdpCommandIngress::processDatagram(
	const char* data,
	std::size_t size,
	core::TimestampMs now_ms)
{
	if (!isValidConfig(config_))
	{
		return RealUavUdpCommandIngressStatus::InvalidConfiguration;
	}

	core::AvoidanceCommand command;
	core::TimestampMs valid_until_ms = 0;
	const RealUavUdpCommandIngressStatus parse_status =
		parsePacket(data, size, command, valid_until_ms);
	if (parse_status != RealUavUdpCommandIngressStatus::Accepted)
	{
		return parse_status;
	}

	if (command.uav_id != config_.expected_uav_id)
	{
		return RealUavUdpCommandIngressStatus::UnexpectedUavId;
	}

	if (valid_until_ms <= command.timestamp_ms ||
		valid_until_ms - command.timestamp_ms >
			config_.max_validity_window_ms)
	{
		return RealUavUdpCommandIngressStatus::InvalidValidityWindow;
	}

	if (now_ms > valid_until_ms)
	{
		return RealUavUdpCommandIngressStatus::ExpiredCommand;
	}

	if (command.timestamp_ms > now_ms &&
		command.timestamp_ms - now_ms > config_.max_future_skew_ms)
	{
		return RealUavUdpCommandIngressStatus::FutureCommand;
	}

	if (has_accepted_command_ &&
		command.timestamp_ms <= last_accepted_command_.timestamp_ms)
	{
		return RealUavUdpCommandIngressStatus::NonMonotonicTimestamp;
	}

	const double horizontal_speed = std::hypot(
		command.desired_velocity.east_mps,
		command.desired_velocity.north_mps);
	if (horizontal_speed > config_.max_horizontal_speed_mps)
	{
		return RealUavUdpCommandIngressStatus::HorizontalSpeedExceeded;
	}

	if (std::fabs(command.desired_velocity.up_mps) >
		config_.max_vertical_speed_mps)
	{
		return RealUavUdpCommandIngressStatus::VerticalSpeedExceeded;
	}

	has_accepted_command_ = true;
	last_accepted_command_ = command;
	last_valid_until_ms_ = valid_until_ms;
	return RealUavUdpCommandIngressStatus::Accepted;
}

RealUavCommandResolution RealUavUdpCommandIngress::resolveVelocity(
	core::TimestampMs now_ms,
	core::Velocity3D& output_velocity) const
{
	output_velocity = core::Velocity3D();
	if (!has_accepted_command_ || now_ms > last_valid_until_ms_)
	{
		return RealUavCommandResolution::ConservativeStop;
	}

	if (last_accepted_command_.timestamp_ms > now_ms &&
		last_accepted_command_.timestamp_ms - now_ms >
			config_.max_future_skew_ms)
	{
		return RealUavCommandResolution::ConservativeStop;
	}

	output_velocity = last_accepted_command_.desired_velocity;
	return RealUavCommandResolution::FreshCommand;
}

void RealUavUdpCommandIngress::reset()
{
	has_accepted_command_ = false;
	last_accepted_command_ = core::AvoidanceCommand();
	last_valid_until_ms_ = 0;
}

bool RealUavUdpCommandIngress::hasAcceptedCommand() const
{
	return has_accepted_command_;
}

const core::AvoidanceCommand&
	RealUavUdpCommandIngress::lastAcceptedCommand() const
{
	return last_accepted_command_;
}

core::TimestampMs RealUavUdpCommandIngress::lastValidUntilMs() const
{
	return last_valid_until_ms_;
}

} // namespace platform
} // namespace multi_uav
