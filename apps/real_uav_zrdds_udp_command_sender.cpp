#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <string>
#include <thread>

#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/platform/RealUavRuntimeDefaults.hpp"
#include "multi_uav/platform/RealUavCommandForwarder.hpp"
#include "multi_uav/platform/RealUavUdpCommandSocketSender.hpp"

namespace
{

volatile std::sig_atomic_t g_running = 1;
constexpr std::uint64_t kMaximumCommandAgeMs = 300;
constexpr std::uint64_t kMaximumFutureSkewMs = 100;
constexpr std::uint64_t kMaximumPollMs = 100;

void signalHandler(int)
{
	g_running = 0;
}

struct AppConfig
{
	multi_uav::core::UavId uav_id = 0;
	std::uint32_t domain_id =
		multi_uav::platform::kDefaultRealUavDdsDomainId;
	std::string source_ipv4;
	std::string destination_ipv4;
	std::uint16_t destination_port = 0;
	multi_uav::core::TimestampMs min_age_ms = 200;
	multi_uav::core::TimestampMs initial_age_ms = 300;
	multi_uav::core::TimestampMs max_age_ms = 300;
	multi_uav::core::TimestampMs max_future_ms = 100;
	double max_horizontal_speed_mps = 0.0;
	double max_vertical_speed_mps = 0.0;
	std::uint32_t poll_ms = 10;
	multi_uav::core::TimestampMs duration_ms = 0;
};

void printUsage()
{
	std::cout
		<< "Usage: real_uav_zrdds_udp_command_sender --uav-id <id> "
		<< "--source-address <Windows IPv4> "
		<< "--destination-address <Raspberry Pi IPv4> "
		<< "--destination-port <port> "
		<< "--max-horizontal-speed-mps <m/s> "
		<< "--max-vertical-speed-mps <m/s> [options]\n"
		<< "Options:\n"
		<< "  --domain-id <0..230>    DDS domain (default 80)\n"
		<< "  --min-age-ms <ms>       Adaptive validity floor (default 200)\n"
		<< "  --initial-age-ms <ms>   Initial validity window (default 300)\n"
		<< "  --max-age-ms <ms>       Adaptive validity ceiling 1..300 "
		<< "(default 300)\n"
		<< "  --max-future-ms <ms>    Future-clock limit 0..100 "
		<< "(default 100)\n"
		<< "  --poll-ms <ms>          DDS polling period 1..100 "
		<< "(default 10)\n"
		<< "  --duration-ms <ms>      Stop after duration; 0 runs until "
		<< "Ctrl+C\n"
		<< "  --help                  Show this message\n"
		<< "\nREAL UDP OUTPUT ENABLED: one source IPv4 and one unicast "
		<< "destination are required.\n";
}

bool parseUnsigned(const char* text, std::uint64_t& output)
{
	if (text == nullptr || *text == '\0' || *text == '-' || *text == '+')
	{
		return false;
	}

	std::istringstream input(text);
	input.imbue(std::locale::classic());
	input >> std::noskipws >> output;
	return input && input.eof();
}

bool parsePositiveFiniteDouble(const char* text, double& output)
{
	if (text == nullptr || *text == '\0')
	{
		return false;
	}

	std::istringstream input(text);
	input.imbue(std::locale::classic());
	input >> std::noskipws >> output;
	return input && input.eof() && std::isfinite(output) && output > 0.0;
}

enum class ArgumentParseResult
{
	Ok,
	Help,
	Error
};

ArgumentParseResult parseArguments(int argc, char** argv, AppConfig& config)
{
	for (int index = 1; index < argc; ++index)
	{
		const std::string argument(argv[index]);
		if (argument == "--help")
		{
			printUsage();
			return ArgumentParseResult::Help;
		}

		if (index + 1 >= argc)
		{
			std::cerr << "Missing value for " << argument << std::endl;
			return ArgumentParseResult::Error;
		}

		const char* value = argv[++index];
		std::uint64_t parsed = 0;
		if (argument == "--uav-id")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed >
					std::numeric_limits<multi_uav::core::UavId>::max())
			{
				std::cerr << "Invalid UAV id" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.uav_id = static_cast<multi_uav::core::UavId>(parsed);
		}
		else if (argument == "--domain-id")
		{
			if (!parseUnsigned(value, parsed) ||
				parsed > multi_uav::platform::kMaximumRealUavDdsDomainId)
			{
				std::cerr << "Invalid DDS domain" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.domain_id = static_cast<std::uint32_t>(parsed);
		}
		else if (argument == "--source-address")
		{
			config.source_ipv4 = value;
		}
		else if (argument == "--destination-address")
		{
			config.destination_ipv4 = value;
		}
		else if (argument == "--destination-port")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 || parsed > 65535)
			{
				std::cerr << "Invalid UDP destination port" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.destination_port = static_cast<std::uint16_t>(parsed);
		}
		else if (argument == "--max-horizontal-speed-mps")
		{
			if (!parsePositiveFiniteDouble(
					value, config.max_horizontal_speed_mps))
			{
				std::cerr << "Invalid horizontal speed limit" << std::endl;
				return ArgumentParseResult::Error;
			}
		}
		else if (argument == "--max-vertical-speed-mps")
		{
			if (!parsePositiveFiniteDouble(
					value, config.max_vertical_speed_mps))
			{
				std::cerr << "Invalid vertical speed limit" << std::endl;
				return ArgumentParseResult::Error;
			}
		}
		else if (argument == "--min-age-ms")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed > kMaximumCommandAgeMs)
			{
				std::cerr << "Invalid minimum age" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.min_age_ms = parsed;
		}
		else if (argument == "--initial-age-ms")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed > kMaximumCommandAgeMs)
			{
				std::cerr << "Invalid initial age" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.initial_age_ms = parsed;
		}
		else if (argument == "--max-age-ms")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed > kMaximumCommandAgeMs)
			{
				std::cerr << "Invalid max age" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.max_age_ms = parsed;
		}
		else if (argument == "--max-future-ms")
		{
			if (!parseUnsigned(value, parsed) ||
				parsed > kMaximumFutureSkewMs)
			{
				std::cerr << "Invalid future skew" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.max_future_ms = parsed;
		}
		else if (argument == "--poll-ms")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed > kMaximumPollMs)
			{
				std::cerr << "Invalid polling period" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.poll_ms = static_cast<std::uint32_t>(parsed);
		}
		else if (argument == "--duration-ms")
		{
			if (!parseUnsigned(value, parsed))
			{
				std::cerr << "Invalid duration" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.duration_ms = parsed;
		}
		else
		{
			std::cerr << "Unknown option: " << argument << std::endl;
			return ArgumentParseResult::Error;
		}
	}

	if (config.uav_id == 0 || config.source_ipv4.empty() ||
		config.destination_ipv4.empty() || config.destination_port == 0 ||
		!(config.max_horizontal_speed_mps > 0.0) ||
		!(config.max_vertical_speed_mps > 0.0))
	{
		std::cerr << "UAV id, Windows source address, Raspberry Pi destination "
			<< "address/port and both speed limits are required" << std::endl;
		return ArgumentParseResult::Error;
	}
	if (config.min_age_ms > config.initial_age_ms ||
		config.initial_age_ms > config.max_age_ms)
	{
		std::cerr << "Command ages must satisfy min <= initial <= max"
			<< std::endl;
		return ArgumentParseResult::Error;
	}

	return ArgumentParseResult::Ok;
}

multi_uav::core::TimestampMs wallClockMs()
{
	const std::int64_t value =
		std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::system_clock::now().time_since_epoch()).count();
	return value > 0
		? static_cast<multi_uav::core::TimestampMs>(value)
		: 0;
}

} // namespace

int main(int argc, char** argv)
{
	AppConfig config;
	const ArgumentParseResult parse_result =
		parseArguments(argc, argv, config);
	if (parse_result != ArgumentParseResult::Ok)
	{
		return parse_result == ArgumentParseResult::Help ? 0 : 2;
	}

	multi_uav::platform::RealUavUdpCommandSocketSenderConfig sender_config;
	sender_config.source_ipv4 = config.source_ipv4;
	sender_config.destination_ipv4 = config.destination_ipv4;
	sender_config.destination_port = config.destination_port;
	multi_uav::platform::RealUavUdpCommandSocketSender sender(sender_config);
	if (!sender.start())
	{
		std::cerr << "UDP sender start failed: " << sender.lastSocketError()
			<< std::endl;
		return 1;
	}

	multi_uav::communication::ZrddsCommunication communication(
		config.domain_id);
	if (!communication.start(config.uav_id))
	{
		std::cerr << "ZRDDS start failed for UAV " << config.uav_id
			<< std::endl;
		sender.stop();
		return 1;
	}

	multi_uav::platform::RealUavUdpCommandEgressConfig egress_config;
	egress_config.expected_uav_id = config.uav_id;
	egress_config.min_command_age_ms = config.min_age_ms;
	egress_config.initial_command_age_ms = config.initial_age_ms;
	egress_config.max_command_age_ms = config.max_age_ms;
	egress_config.max_future_skew_ms = config.max_future_ms;
	egress_config.max_horizontal_speed_mps = config.max_horizontal_speed_mps;
	egress_config.max_vertical_speed_mps = config.max_vertical_speed_mps;
	multi_uav::platform::RealUavCommandForwarder forwarder(
		egress_config,
		communication,
		sender);

	std::signal(SIGINT, signalHandler);
	std::signal(SIGTERM, signalHandler);
	std::cout << "[SAFETY] REAL UDP OUTPUT ENABLED" << std::endl;
	std::cout << "[SAFETY] target_uav_id=" << config.uav_id
		<< " dds_domain_id=" << config.domain_id
		<< " source_ipv4=" << config.source_ipv4
		<< " destination=" << config.destination_ipv4 << ':'
		<< config.destination_port << std::endl;
	std::cout << "[SAFETY] single_unicast_only=true broadcast=false "
		<< "multicast=false arbitrary_target=false" << std::endl;
	std::cout << "[SAFETY] horizontal_speed_mps="
		<< config.max_horizontal_speed_mps
		<< " vertical_speed_mps=" << config.max_vertical_speed_mps
		<< " adaptive_validity=true min_age_ms=" << config.min_age_ms
		<< " initial_age_ms=" << config.initial_age_ms
		<< " max_age_ms=" << config.max_age_ms
		<< " max_future_ms=" << config.max_future_ms << std::endl;

	std::uint64_t forwarded_count = 0;
	std::uint64_t rejected_count = 0;
	std::uint64_t retry_count = 0;
	std::uint64_t socket_error_count = 0;
	const std::chrono::steady_clock::time_point start_time =
		std::chrono::steady_clock::now();

	while (g_running != 0)
	{
		if (config.duration_ms != 0)
		{
			const std::int64_t elapsed_ms =
				std::chrono::duration_cast<std::chrono::milliseconds>(
					std::chrono::steady_clock::now() - start_time).count();
			if (elapsed_ms >= 0 &&
				static_cast<std::uint64_t>(elapsed_ms) >= config.duration_ms)
			{
				break;
			}
		}

		const multi_uav::platform::RealUavCommandForwarderStepResult result =
			forwarder.step(wallClockMs());
		switch (result.status)
		{
		case multi_uav::platform::RealUavCommandForwarderStatus::Forwarded:
			++forwarded_count;
			std::cout << "[UDP] sent command timestamp="
				<< result.command_timestamp_ms
				<< " validity_window_ms=" << result.validity_window_ms
				<< std::endl;
			break;
		case multi_uav::platform::RealUavCommandForwarderStatus::Rejected:
			++rejected_count;
			std::cerr << "[UDP] rejected command timestamp="
				<< result.command_timestamp_ms << " reason="
				<< multi_uav::platform::toString(result.egress_status)
				<< std::endl;
			break;
		case multi_uav::platform::RealUavCommandForwarderStatus::RetryPending:
			++retry_count;
			++socket_error_count;
			std::cerr << "[UDP] send failed; retry pending error="
				<< sender.lastSocketError() << std::endl;
			break;
		case multi_uav::platform::RealUavCommandForwarderStatus::NoCommand:
		default:
			break;
		}

		std::this_thread::sleep_for(
			std::chrono::milliseconds(config.poll_ms));
	}

	communication.stop();
	sender.stop();
	std::cout << "Real UDP sender stopped. forwarded=" << forwarded_count
		<< ", rejected=" << rejected_count
		<< ", retry_pending_steps=" << retry_count
		<< ", socket_errors=" << socket_error_count << std::endl;
	return 0;
}
