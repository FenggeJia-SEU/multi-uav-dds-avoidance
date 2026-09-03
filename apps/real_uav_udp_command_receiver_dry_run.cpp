#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <string>

#include "multi_uav/platform/RealUavUdpCommandSocketReceiver.hpp"

namespace
{

volatile std::sig_atomic_t g_running = 1;
constexpr std::uint64_t kMaximumValidityWindowMs = 300;
constexpr std::uint64_t kMaximumFutureSkewMs = 100;
constexpr std::uint64_t kMaximumReceiveTimeoutMs = 100;

void signalHandler(int)
{
	g_running = 0;
}

struct AppConfig
{
	multi_uav::core::UavId uav_id = 0;
	std::string listen_ipv4 = "0.0.0.0";
	std::uint16_t listen_port = 0;
	std::string expected_source_ipv4;
	double max_horizontal_speed_mps = 0.0;
	double max_vertical_speed_mps = 0.0;
	multi_uav::core::TimestampMs max_validity_window_ms = 300;
	multi_uav::core::TimestampMs max_future_skew_ms = 100;
	std::uint32_t receive_timeout_ms = 20;
	multi_uav::core::TimestampMs duration_ms = 0;
};

void printUsage()
{
	std::cout
		<< "Usage: real_uav_udp_command_receiver_dry_run --uav-id <id> "
		<< "--listen-port <port> --source-address <Windows IPv4> "
		<< "--max-horizontal-speed-mps <m/s> "
		<< "--max-vertical-speed-mps <m/s> [options]\n"
		<< "Options:\n"
		<< "  --listen-address <IPv4> Bind address (default 0.0.0.0)\n"
		<< "  --max-validity-ms <ms>  Validity window 1..300 "
		<< "(default 300)\n"
		<< "  --max-future-ms <ms>    Future-clock limit 0..100 "
		<< "(default 100)\n"
		<< "  --receive-timeout-ms <ms> Socket poll timeout 1..100 "
		<< "(default 20)\n"
		<< "  --duration-ms <ms>      Stop after duration; 0 runs until "
		<< "Ctrl+C\n"
		<< "  --help                  Show this message\n"
		<< "\nDRY RUN ONLY: receives and validates UDP records but has no "
		<< "ROS 2 or flight-control output.\n";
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
		else if (argument == "--listen-address")
		{
			config.listen_ipv4 = value;
		}
		else if (argument == "--listen-port")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed > 65535)
			{
				std::cerr << "Invalid UDP listen port" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.listen_port = static_cast<std::uint16_t>(parsed);
		}
		else if (argument == "--source-address")
		{
			config.expected_source_ipv4 = value;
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
		else if (argument == "--max-validity-ms")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed > kMaximumValidityWindowMs)
			{
				std::cerr << "Invalid maximum validity window" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.max_validity_window_ms = parsed;
		}
		else if (argument == "--max-future-ms")
		{
			if (!parseUnsigned(value, parsed) ||
				parsed > kMaximumFutureSkewMs)
			{
				std::cerr << "Invalid future skew" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.max_future_skew_ms = parsed;
		}
		else if (argument == "--receive-timeout-ms")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed > kMaximumReceiveTimeoutMs)
			{
				std::cerr << "Invalid receive timeout" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.receive_timeout_ms =
				static_cast<std::uint32_t>(parsed);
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

	if (config.uav_id == 0 || config.listen_port == 0 ||
		config.expected_source_ipv4.empty() ||
		!(config.max_horizontal_speed_mps > 0.0) ||
		!(config.max_vertical_speed_mps > 0.0))
	{
		std::cerr << "UAV id, listen port, Windows source address and both "
			"speed limits are required" << std::endl;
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

	multi_uav::platform::RealUavUdpCommandSocketReceiverConfig
		receiver_config;
	receiver_config.listen_ipv4 = config.listen_ipv4;
	receiver_config.listen_port = config.listen_port;
	receiver_config.expected_source_ipv4 = config.expected_source_ipv4;
	receiver_config.receive_timeout_ms = config.receive_timeout_ms;
	receiver_config.ingress.expected_uav_id = config.uav_id;
	receiver_config.ingress.max_validity_window_ms =
		config.max_validity_window_ms;
	receiver_config.ingress.max_future_skew_ms = config.max_future_skew_ms;
	receiver_config.ingress.max_horizontal_speed_mps =
		config.max_horizontal_speed_mps;
	receiver_config.ingress.max_vertical_speed_mps =
		config.max_vertical_speed_mps;

	multi_uav::platform::RealUavUdpCommandSocketReceiver receiver(
		receiver_config);
	if (!receiver.start())
	{
		std::cerr << "UDP receiver start failed: "
			<< std::strerror(receiver.lastSocketError()) << std::endl;
		return 1;
	}

	std::signal(SIGINT, signalHandler);
	std::signal(SIGTERM, signalHandler);
	std::cout << "DRY RUN ONLY: listening on " << config.listen_ipv4 << ':'
		<< receiver.boundPort() << " for UAV " << config.uav_id
		<< ", accepting Windows source " << config.expected_source_ipv4
		<< std::endl;
	std::cout << "No ROS 2, serial or flight-control output is active."
		<< std::endl;

	std::uint64_t accepted_count = 0;
	std::uint64_t rejected_count = 0;
	std::uint64_t unexpected_source_count = 0;
	int exit_code = 0;
	const std::chrono::steady_clock::time_point start_time =
		std::chrono::steady_clock::now();
	multi_uav::platform::RealUavCommandResolution last_resolution =
		multi_uav::platform::RealUavCommandResolution::ConservativeStop;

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

		const multi_uav::core::TimestampMs now_ms = wallClockMs();
		const multi_uav::platform::RealUavUdpCommandSocketReceiveResult
			result = receiver.receiveOnce(now_ms);
		switch (result.status)
		{
		case multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::Accepted:
		{
			++accepted_count;
			const multi_uav::core::AvoidanceCommand& command =
				receiver.lastAcceptedCommand();
			std::cout << "[DRY-RUN] accepted source=" << result.source_ipv4
				<< ':' << result.source_port
				<< " timestamp=" << command.timestamp_ms
				<< " valid_until=" << receiver.lastValidUntilMs()
				<< " active=" << (command.active ? 1 : 0)
				<< " velocity_enu_mps=("
				<< command.desired_velocity.east_mps << ','
				<< command.desired_velocity.north_mps << ','
				<< command.desired_velocity.up_mps << ')' << std::endl;
			break;
		}
		case multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::UnexpectedSource:
			++unexpected_source_count;
			if (unexpected_source_count == 1 ||
				unexpected_source_count % 100 == 0)
			{
				std::cerr << "[DRY-RUN] rejected unexpected source="
					<< result.source_ipv4 << ':' << result.source_port
					<< ", total=" << unexpected_source_count << std::endl;
			}
			break;
		case multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::DatagramRejected:
			++rejected_count;
			std::cerr << "[DRY-RUN] rejected datagram reason="
				<< multi_uav::platform::toString(result.ingress_status)
				<< ", total=" << rejected_count << std::endl;
			break;
		case multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::SocketError:
			std::cerr << "UDP receive failed: "
				<< std::strerror(result.socket_error) << std::endl;
			exit_code = 1;
			g_running = 0;
			break;
		case multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::NoDatagram:
		case multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::NotStarted:
		default:
			break;
		}

		multi_uav::core::Velocity3D resolved_velocity;
		const multi_uav::platform::RealUavCommandResolution resolution =
			receiver.resolveVelocity(wallClockMs(), resolved_velocity);
		if (resolution != last_resolution)
		{
			if (resolution ==
				multi_uav::platform::RealUavCommandResolution::FreshCommand)
			{
				std::cout << "[DRY-RUN] watchdog=fresh velocity_enu_mps=("
					<< resolved_velocity.east_mps << ','
					<< resolved_velocity.north_mps << ','
					<< resolved_velocity.up_mps << ')' << std::endl;
			}
			else
			{
				std::cout << "[DRY-RUN] watchdog=conservative_stop "
					"velocity_enu_mps=(0,0,0)" << std::endl;
			}
			last_resolution = resolution;
		}
	}

	receiver.stop();
	std::cout << "Dry run receiver stopped. accepted=" << accepted_count
		<< ", rejected=" << rejected_count
		<< ", unexpected_source=" << unexpected_source_count << std::endl;
	return exit_code;
}
