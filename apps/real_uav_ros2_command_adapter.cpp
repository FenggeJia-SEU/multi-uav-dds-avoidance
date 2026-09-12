#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <locale>
#include <memory>
#include <sstream>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "multi_uav/platform/RealUavUdpCommandSocketReceiver.hpp"
#include "multi_uav/platform/Ros2OdometryStateProvider.hpp"
#include "multi_uav/platform/Ros2VendorMissionCommandSink.hpp"
#include "multi_uav/platform/VendorMissionAdapter.hpp"

namespace
{

volatile std::sig_atomic_t g_running = 1;
constexpr std::uint64_t kMaximumValidityWindowMs = 300;
constexpr std::uint64_t kMaximumFutureSkewMs = 100;
constexpr std::uint64_t kMaximumReceiveTimeoutMs = 100;
constexpr std::uint64_t kMaximumStateAgeMs = 500;
constexpr double kMaximumPublishRateHz = 50.0;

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
	double max_horizontal_position_m = 0.0;
	double min_up_m = 0.0;
	double max_up_m = 0.0;
	multi_uav::core::TimestampMs max_validity_window_ms = 300;
	multi_uav::core::TimestampMs max_future_skew_ms = 100;
	std::uint32_t receive_timeout_ms = 20;
	std::string odometry_topic;
	std::string mission_topic;
	double publish_rate_hz = 20.0;
	multi_uav::core::TimestampMs max_state_age_ms = 300;
	multi_uav::core::TimestampMs duration_ms = 0;
	bool output_enabled = false;
	bool allow_nonzero_velocity = false;
};

class DryRunVendorMissionCommandSink final
	: public multi_uav::platform::IVendorMissionCommandSink
{
public:
	bool publish(const std::string&,
		const multi_uav::platform::VendorMissionCommand&) override
	{
		// Intentionally acknowledge the fully validated/mapped command without
		// creating a ROS publisher or producing any flight-control output.
		return true;
	}
};

void printUsage()
{
	std::cout
		<< "Usage: real_uav_ros2_command_adapter --uav-id <id> "
		<< "--listen-port <port> --source-address <Windows IPv4> "
		<< "--max-horizontal-speed-mps <m/s> "
		<< "--max-vertical-speed-mps <m/s> "
		<< "--max-horizontal-position-m <m> --min-up-m <m> "
		<< "--max-up-m <m> --odometry-topic <topic> "
		<< "--mission-topic <topic> [options]\n"
		<< "Options:\n"
		<< "  --listen-address <IPv4>       Bind address (default 0.0.0.0)\n"
		<< "  --max-validity-ms <ms>        Validity window 1..300\n"
		<< "  --max-future-ms <ms>          Future-clock limit 0..100\n"
		<< "  --receive-timeout-ms <ms>     Socket poll timeout 1..100\n"
		<< "  --max-horizontal-position-m <m> Required odometry radius limit\n"
		<< "  --min-up-m <m>                Required minimum odometry altitude\n"
		<< "  --max-up-m <m>                Required maximum odometry altitude\n"
		<< "  --publish-rate-hz <Hz>        ROS output rate 1..50 (default 20)\n"
		<< "  --max-state-age-ms <ms>       Odometry freshness 1..500\n"
		<< "  --duration-ms <ms>            0 runs until Ctrl+C\n"
		<< "  --enable-real-output          Create the ROS mission publisher\n"
		<< "  --allow-nonzero-output        Separately unlock nonzero velocity\n"
		<< "  --help                        Show this message\n\n"
		<< "Output is disabled by default. The program never arms, takes off, "
		<< "lands or changes flight mode. Enabling real output without the "
		<< "separate nonzero flag remains zero-only.\n";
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

bool parseFiniteDouble(const char* text, double& output)
{
	if (text == nullptr || *text == '\0')
	{
		return false;
	}
	std::istringstream input(text);
	input.imbue(std::locale::classic());
	input >> std::noskipws >> output;
	return input && input.eof() && std::isfinite(output);
}

enum class ArgumentParseResult { Ok, Help, Error };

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
		if (argument == "--enable-real-output")
		{
			config.output_enabled = true;
			continue;
		}
		if (argument == "--allow-nonzero-output")
		{
			config.allow_nonzero_velocity = true;
			continue;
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
				parsed > std::numeric_limits<multi_uav::core::UavId>::max())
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
			if (!parseUnsigned(value, parsed) || parsed == 0 || parsed > 65535)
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
			if (!parsePositiveFiniteDouble(value,
					config.max_horizontal_speed_mps))
			{
				std::cerr << "Invalid horizontal speed limit" << std::endl;
				return ArgumentParseResult::Error;
			}
		}
		else if (argument == "--max-vertical-speed-mps")
		{
			if (!parsePositiveFiniteDouble(value,
					config.max_vertical_speed_mps))
			{
				std::cerr << "Invalid vertical speed limit" << std::endl;
				return ArgumentParseResult::Error;
			}
		}
		else if (argument == "--max-horizontal-position-m")
		{
			if (!parsePositiveFiniteDouble(value,
					config.max_horizontal_position_m))
			{
				std::cerr << "Invalid horizontal position limit" << std::endl;
				return ArgumentParseResult::Error;
			}
		}
		else if (argument == "--min-up-m")
		{
			if (!parseFiniteDouble(value, config.min_up_m))
			{
				std::cerr << "Invalid minimum altitude" << std::endl;
				return ArgumentParseResult::Error;
			}
		}
		else if (argument == "--max-up-m")
		{
			if (!parseFiniteDouble(value, config.max_up_m))
			{
				std::cerr << "Invalid maximum altitude" << std::endl;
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
			if (!parseUnsigned(value, parsed) || parsed > kMaximumFutureSkewMs)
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
			config.receive_timeout_ms = static_cast<std::uint32_t>(parsed);
		}
		else if (argument == "--odometry-topic")
		{
			config.odometry_topic = value;
		}
		else if (argument == "--mission-topic")
		{
			config.mission_topic = value;
		}
		else if (argument == "--publish-rate-hz")
		{
			if (!parsePositiveFiniteDouble(value, config.publish_rate_hz) ||
				config.publish_rate_hz > kMaximumPublishRateHz)
			{
				std::cerr << "Invalid publish rate" << std::endl;
				return ArgumentParseResult::Error;
			}
		}
		else if (argument == "--max-state-age-ms")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed > kMaximumStateAgeMs)
			{
				std::cerr << "Invalid maximum state age" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.max_state_age_ms = parsed;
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
		config.expected_source_ipv4.empty() || config.odometry_topic.empty() ||
		config.mission_topic.empty() ||
		config.odometry_topic.front() != '/' ||
		config.mission_topic.front() != '/' ||
		!(config.max_horizontal_speed_mps > 0.0) ||
		!(config.max_vertical_speed_mps > 0.0) ||
		!(config.max_horizontal_position_m > 0.0) ||
		!(config.max_up_m > config.min_up_m))
	{
		std::cerr << "UAV id, UDP endpoint, physical state envelope, speed "
			"limits and absolute ROS topics are required" << std::endl;
		return ArgumentParseResult::Error;
	}
	if (config.allow_nonzero_velocity && !config.output_enabled)
	{
		std::cerr << "Nonzero output requires --enable-real-output" << std::endl;
		return ArgumentParseResult::Error;
	}
	return ArgumentParseResult::Ok;
}

multi_uav::core::TimestampMs wallClockMs()
{
	const std::int64_t value =
		std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::system_clock::now().time_since_epoch()).count();
	return value > 0 ? static_cast<multi_uav::core::TimestampMs>(value) : 0;
}

} // namespace

int main(int argc, char** argv)
{
	AppConfig config;
	const ArgumentParseResult parsed = parseArguments(argc, argv, config);
	if (parsed != ArgumentParseResult::Ok)
	{
		return parsed == ArgumentParseResult::Help ? 0 : 2;
	}

	rclcpp::init(argc, argv);
	const auto node = std::make_shared<rclcpp::Node>(
		"real_uav_ros2_command_adapter_" + std::to_string(config.uav_id));

	multi_uav::platform::Ros2OdometryStateProviderConfig state_config;
	state_config.odometry_topic = config.odometry_topic;
	state_config.max_horizontal_position_m =
		config.max_horizontal_position_m;
	state_config.min_up_m = config.min_up_m;
	state_config.max_up_m = config.max_up_m;
	state_config.max_horizontal_speed_mps =
		config.max_horizontal_speed_mps;
	state_config.max_vertical_speed_mps = config.max_vertical_speed_mps;
	multi_uav::platform::Ros2OdometryStateProvider state_provider(
		*node, state_config);
	if (!state_provider.isConfigurationValid())
	{
		std::cerr << "Invalid ROS 2 odometry state-envelope configuration"
			<< std::endl;
		rclcpp::shutdown();
		return 2;
	}

	multi_uav::platform::Ros2VendorMissionCommandSinkConfig sink_config;
	sink_config.output_enabled = config.output_enabled;
	sink_config.mission_topic = config.mission_topic;
	multi_uav::platform::Ros2VendorMissionCommandSink real_sink(
		*node, sink_config);
	DryRunVendorMissionCommandSink dry_run_sink;
	multi_uav::platform::IVendorMissionCommandSink* command_sink =
		&dry_run_sink;
	if (config.output_enabled)
	{
		command_sink = &real_sink;
	}

	multi_uav::platform::RealUavUdpCommandSocketReceiverConfig receiver_config;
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
		rclcpp::shutdown();
		return 1;
	}

	multi_uav::platform::HoldReferencePosition reference_policy;
	multi_uav::platform::EnuToVendorNeuFrameTransform transform;
	multi_uav::platform::MixedPositionVelocityMissionMapper mapper(transform);
	multi_uav::platform::VendorMissionAdapterConfig adapter_config;
	// The app-level sink selection is the physical-output boundary. Keeping
	// the adapter active in dry-run mode exercises state freshness, watchdog,
	// nonzero gating and frame mapping without creating a ROS publisher.
	adapter_config.output_enabled = true;
	adapter_config.allow_nonzero_velocity = config.allow_nonzero_velocity;
	adapter_config.mission_topic = config.mission_topic;
	adapter_config.publish_rate_hz = config.publish_rate_hz;
	adapter_config.max_state_age_ms = config.max_state_age_ms;
	multi_uav::platform::VendorMissionAdapter adapter(
		adapter_config,
		[&receiver](multi_uav::core::TimestampMs now_ms,
			multi_uav::core::Velocity3D& velocity)
		{
			return receiver.resolveVelocity(now_ms, velocity);
		},
		state_provider, reference_policy, mapper, *command_sink);

	std::signal(SIGINT, signalHandler);
	std::signal(SIGTERM, signalHandler);
	std::cout << (config.output_enabled
		? "[SAFETY] REAL ROS 2 MISSION OUTPUT ENABLED"
		: "[SAFETY] ROS 2 MISSION OUTPUT DISABLED") << std::endl;
	std::cout << "[SAFETY] uav_id=" << config.uav_id
		<< " listen=" << config.listen_ipv4 << ':' << receiver.boundPort()
		<< " source=" << config.expected_source_ipv4
		<< " odometry=" << config.odometry_topic
		<< " mission=" << config.mission_topic
		<< " nonzero=" << (config.allow_nonzero_velocity ? "enabled" : "blocked")
		<< " auto_arm=false auto_mode_switch=false" << std::endl;
	std::cout << "[SAFETY] odometry_radius_m="
		<< config.max_horizontal_position_m << " up_m=["
		<< config.min_up_m << ',' << config.max_up_m
		<< "] horizontal_speed_mps=" << config.max_horizontal_speed_mps
		<< " vertical_speed_mps=" << config.max_vertical_speed_mps
		<< std::endl;

	const std::chrono::steady_clock::time_point started =
		std::chrono::steady_clock::now();
	const std::chrono::duration<double> period(1.0 / config.publish_rate_hz);
	auto next_tick = std::chrono::steady_clock::now();
	multi_uav::platform::VendorMissionAdapterStatus last_status =
		multi_uav::platform::VendorMissionAdapterStatus::InvalidConfiguration;
	multi_uav::platform::RealUavCommandResolution last_resolution =
		multi_uav::platform::RealUavCommandResolution::ConservativeStop;
	bool has_last_result = false;
	int exit_code = 0;

	while (g_running != 0 && rclcpp::ok())
	{
		if (config.duration_ms != 0)
		{
			const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
				std::chrono::steady_clock::now() - started).count();
			if (elapsed >= 0 && static_cast<std::uint64_t>(elapsed) >=
				config.duration_ms)
			{
				break;
			}
		}

		rclcpp::spin_some(node);
		const auto receive_result = receiver.receiveOnce(wallClockMs());
		if (receive_result.status == multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::Accepted)
		{
			const auto& command = receiver.lastAcceptedCommand();
			std::cout << "[UDP] accepted source="
				<< receive_result.source_ipv4 << ':'
				<< receive_result.source_port
				<< " timestamp=" << command.timestamp_ms
				<< " valid_until=" << receiver.lastValidUntilMs()
				<< " active=" << (command.active ? 1 : 0)
				<< " velocity_enu_mps=("
				<< command.desired_velocity.east_mps << ','
				<< command.desired_velocity.north_mps << ','
				<< command.desired_velocity.up_mps << ')' << std::endl;
		}
		else if (receive_result.status == multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::DatagramRejected)
		{
			std::cerr << "[UDP] rejected="
				<< multi_uav::platform::toString(receive_result.ingress_status)
				<< std::endl;
		}
		else if (receive_result.status == multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::UnexpectedSource)
		{
			std::cerr << "[UDP] unexpected_source="
				<< receive_result.source_ipv4 << std::endl;
		}
		else if (receive_result.status == multi_uav::platform::
			RealUavUdpCommandSocketReceiveStatus::SocketError)
		{
			std::cerr << "UDP receive failed: "
				<< std::strerror(receive_result.socket_error) << std::endl;
			exit_code = 1;
			break;
		}

		const auto now_steady = std::chrono::steady_clock::now();
		if (now_steady >= next_tick)
		{
			const auto result = adapter.tick(wallClockMs());
			if (!has_last_result || result.status != last_status ||
				result.resolution != last_resolution)
			{
				std::cout << "[ADAPTER] status="
					<< multi_uav::platform::toString(result.status)
					<< " resolution="
					<< (result.resolution == multi_uav::platform::
						RealUavCommandResolution::FreshCommand
						? "fresh" : "conservative_stop") << std::endl;
				if (!config.output_enabled && result.status ==
					multi_uav::platform::VendorMissionAdapterStatus::Published)
				{
					std::cout << "[DRY-RUN] would_publish topic="
						<< config.mission_topic
						<< " position_neu_m=(" << result.command.px << ','
						<< result.command.py << ',' << result.command.pz << ')'
						<< " velocity_neu_mps=(" << result.command.vx << ','
						<< result.command.vy << ',' << result.command.vz << ')'
						<< " yaw_rad=" << result.command.yaw << std::endl;
				}
				last_status = result.status;
				last_resolution = result.resolution;
				has_last_result = true;
			}
			next_tick = now_steady +
				std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
		}
	}

	// Reset the PR6 receiver before the final tick so a real-output session
	// cannot terminate while leaving its last nonzero velocity selected.
	receiver.stop();
	if (config.output_enabled)
	{
		const auto final_stop = adapter.tick(wallClockMs());
		rclcpp::spin_some(node);
		std::cout << "[SAFETY] shutdown_stop="
			<< multi_uav::platform::toString(final_stop.status) << std::endl;
	}

	rclcpp::shutdown();
	return exit_code;
}
