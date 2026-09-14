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
		<< "Usage: real_uav_zrdds_command_dry_run --uav-id <id> "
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
		<< "\nDRY RUN ONLY: this program has no UDP destination and opens "
		<< "no socket.\n";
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

	if (config.uav_id == 0)
	{
		std::cerr << "--uav-id is required" << std::endl;
		return ArgumentParseResult::Error;
	}
	if (!(config.max_horizontal_speed_mps > 0.0))
	{
		std::cerr << "--max-horizontal-speed-mps is required" << std::endl;
		return ArgumentParseResult::Error;
	}
	if (!(config.max_vertical_speed_mps > 0.0))
	{
		std::cerr << "--max-vertical-speed-mps is required" << std::endl;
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

class ConsoleDatagramSink final :
	public multi_uav::platform::IRealUavUdpCommandDatagramSink
{
public:
	bool sendDatagram(const char* data, std::size_t size) override
	{
		if (data == nullptr || size == 0)
		{
			return false;
		}

		std::cout << "[DRY-RUN] would_send_udp=";
		std::cout.write(data, static_cast<std::streamsize>(size));
		std::cout << std::endl;
		if (!std::cout.good())
		{
			return false;
		}

		++record_count_;
		return true;
	}

	std::uint64_t recordCount() const
	{
		return record_count_;
	}

private:
	std::uint64_t record_count_ = 0;
};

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

	multi_uav::communication::ZrddsCommunication communication(
		config.domain_id);
	if (!communication.start(config.uav_id))
	{
		std::cerr << "ZRDDS start failed for UAV " << config.uav_id
			<< std::endl;
		return 1;
	}

	ConsoleDatagramSink sink;
	multi_uav::platform::RealUavUdpCommandEgressConfig egress_config;
	egress_config.expected_uav_id = config.uav_id;
	egress_config.min_command_age_ms = config.min_age_ms;
	egress_config.initial_command_age_ms = config.initial_age_ms;
	egress_config.max_command_age_ms = config.max_age_ms;
	egress_config.max_future_skew_ms = config.max_future_ms;
	egress_config.max_horizontal_speed_mps =
		config.max_horizontal_speed_mps;
	egress_config.max_vertical_speed_mps =
		config.max_vertical_speed_mps;
	multi_uav::platform::RealUavCommandForwarder forwarder(
		egress_config,
		communication,
		sink);

	std::signal(SIGINT, signalHandler);
	std::signal(SIGTERM, signalHandler);
	std::cout << "DRY RUN ONLY for UAV " << config.uav_id
		<< " on DDS domain " << config.domain_id
		<< ". No UDP socket or flight-control output is active." << std::endl;
	std::cout << "limits: horizontal=" << config.max_horizontal_speed_mps
		<< " m/s, vertical=" << config.max_vertical_speed_mps
		<< " m/s, adaptive_validity=true min_age=" << config.min_age_ms
		<< " ms, initial_age=" << config.initial_age_ms
		<< " ms, max_age=" << config.max_age_ms
		<< " ms, future=" << config.max_future_ms << " ms" << std::endl;

	std::uint64_t forwarded_count = 0;
	std::uint64_t rejected_count = 0;
	std::uint64_t retry_count = 0;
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
			std::cout << "[DRY-RUN] forwarded command timestamp="
				<< result.command_timestamp_ms
				<< " validity_window_ms=" << result.validity_window_ms
				<< std::endl;
			break;
		case multi_uav::platform::RealUavCommandForwarderStatus::Rejected:
			++rejected_count;
			std::cerr << "[DRY-RUN] rejected command timestamp="
				<< result.command_timestamp_ms << " reason="
				<< multi_uav::platform::toString(result.egress_status)
				<< std::endl;
			break;
		case multi_uav::platform::RealUavCommandForwarderStatus::RetryPending:
			++retry_count;
			std::cerr << "[DRY-RUN] console output failed; retry pending"
				<< std::endl;
			break;
		case multi_uav::platform::RealUavCommandForwarderStatus::NoCommand:
		default:
			break;
		}

		std::this_thread::sleep_for(
			std::chrono::milliseconds(config.poll_ms));
	}

	communication.stop();
	std::cout << "Dry run stopped. forwarded=" << forwarded_count
		<< ", rejected=" << rejected_count
		<< ", retry_pending_steps=" << retry_count
		<< ", console_records=" << sink.recordCount() << std::endl;
	return 0;
}
