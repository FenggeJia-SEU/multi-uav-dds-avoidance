#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/platform/RealUavRuntimeDefaults.hpp"

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <string>
#include <thread>
#include <vector>

namespace
{
namespace communication = multi_uav::communication;
namespace core = multi_uav::core;

volatile std::sig_atomic_t g_stop_requested = 0;

struct Follower
{
	core::UavId id = 0;
	core::Position3D offset;
	std::uint64_t sequence = 0;
};

struct RuntimeConfig
{
	core::UavId leader_id = 1;
	std::uint64_t mission_id = 0;
	std::uint32_t domain_id = multi_uav::platform::kDefaultRealUavDdsDomainId;
	std::uint32_t discovery_ms = 2000;
	std::uint32_t lease_period_ms = 500;
	std::uint32_t lease_duration_ms = 1500;
	std::uint64_t duration_ms = 15000;
	double formation_speed_mps = 0.3;
	std::vector<Follower> followers;
};

void requestStop(int)
{
	g_stop_requested = 1;
}

core::TimestampMs wallClockMs()
{
	return static_cast<core::TimestampMs>(
		std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::system_clock::now().time_since_epoch()).count());
}

void printUsage()
{
	std::cout
		<< "Usage: real_uav_task_supervisor --mission-id <id> "
			"--follower <id:east:north:up> [options]\n"
		<< "Options:\n"
		<< "  --leader-id <id>                default: 1\n"
		<< "  --domain-id <0..230>            default: 80\n"
		<< "  --follower <id:E:N:U>           repeat once per follower\n"
		<< "  --formation-speed-mps <m/s>     default: 0.3\n"
		<< "  --discovery-ms <ms>             default: 2000\n"
		<< "  --lease-period-ms <ms>          default: 500\n"
		<< "  --lease-duration-ms <ms>        default: 1500, maximum: 5000\n"
		<< "  --duration-ms <ms>              default: 15000, 0 means Ctrl+C\n"
		<< "\nPublishes DDS mission/formation leases only. It never opens UDP, "
			"ROS 2, serial or flight-control endpoints.\n";
}

bool parseUnsigned(const std::string& text, std::uint64_t& value)
{
	if (text.empty() || text[0] == '-') return false;
	try
	{
		std::size_t consumed = 0;
		const unsigned long long parsed = std::stoull(text, &consumed, 10);
		if (consumed != text.size()) return false;
		value = static_cast<std::uint64_t>(parsed);
		return true;
	}
	catch (...)
	{
		return false;
	}
}

bool parseDouble(const std::string& text, double& value)
{
	try
	{
		std::size_t consumed = 0;
		const double parsed = std::stod(text, &consumed);
		if (consumed != text.size() || !std::isfinite(parsed)) return false;
		value = parsed;
		return true;
	}
	catch (...)
	{
		return false;
	}
}

bool parseUavId(const std::string& text, core::UavId& value)
{
	std::uint64_t parsed = 0;
	if (!parseUnsigned(text, parsed) || parsed == 0 ||
		parsed > std::numeric_limits<core::UavId>::max()) return false;
	value = static_cast<core::UavId>(parsed);
	return true;
}

bool parseFollower(const std::string& text, Follower& follower)
{
	std::vector<std::string> fields;
	std::size_t begin = 0;
	while (begin <= text.size())
	{
		const std::size_t delimiter = text.find(':', begin);
		fields.push_back(text.substr(begin, delimiter == std::string::npos
			? std::string::npos : delimiter - begin));
		if (delimiter == std::string::npos) break;
		begin = delimiter + 1;
	}
	return fields.size() == 4 && parseUavId(fields[0], follower.id) &&
		parseDouble(fields[1], follower.offset.east_m) &&
		parseDouble(fields[2], follower.offset.north_m) &&
		parseDouble(fields[3], follower.offset.up_m);
}

bool parseArguments(int argc, char** argv, RuntimeConfig& config)
{
	for (int index = 1; index < argc; ++index)
	{
		const std::string argument = argv[index];
		if (argument == "--help" || argument == "-h")
		{
			printUsage();
			return false;
		}
		if (index + 1 >= argc)
		{
			std::cerr << "Missing value for " << argument << '\n';
			return false;
		}
		const std::string value = argv[++index];
		std::uint64_t parsed = 0;
		if (argument == "--leader-id")
		{
			if (!parseUavId(value, config.leader_id)) return false;
		}
		else if (argument == "--mission-id")
		{
			if (!parseUnsigned(value, config.mission_id) || config.mission_id == 0)
				return false;
		}
		else if (argument == "--domain-id")
		{
			if (!parseUnsigned(value, parsed) ||
				parsed > multi_uav::platform::kMaximumRealUavDdsDomainId) return false;
			config.domain_id = static_cast<std::uint32_t>(parsed);
		}
		else if (argument == "--follower")
		{
			Follower follower;
			if (!parseFollower(value, follower)) return false;
			config.followers.push_back(follower);
		}
		else if (argument == "--formation-speed-mps")
		{
			if (!parseDouble(value, config.formation_speed_mps)) return false;
		}
		else if (argument == "--discovery-ms")
		{
			if (!parseUnsigned(value, parsed) ||
				parsed > std::numeric_limits<std::uint32_t>::max()) return false;
			config.discovery_ms = static_cast<std::uint32_t>(parsed);
		}
		else if (argument == "--lease-period-ms")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 ||
				parsed > std::numeric_limits<std::uint32_t>::max()) return false;
			config.lease_period_ms = static_cast<std::uint32_t>(parsed);
		}
		else if (argument == "--lease-duration-ms")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 || parsed > 5000)
				return false;
			config.lease_duration_ms = static_cast<std::uint32_t>(parsed);
		}
		else if (argument == "--duration-ms")
		{
			if (!parseUnsigned(value, config.duration_ms)) return false;
		}
		else
		{
			std::cerr << "Unknown argument: " << argument << '\n';
			return false;
		}
	}
	return true;
}

bool validate(const RuntimeConfig& config)
{
	if (config.mission_id == 0 || config.followers.empty() ||
		config.formation_speed_mps <= 0.0 || config.formation_speed_mps > 100.0 ||
		config.lease_period_ms >= config.lease_duration_ms)
		return false;
	for (std::size_t i = 0; i < config.followers.size(); ++i)
	{
		if (config.followers[i].id == config.leader_id) return false;
		for (std::size_t j = i + 1; j < config.followers.size(); ++j)
			if (config.followers[i].id == config.followers[j].id) return false;
	}
	return true;
}

bool publishMission(communication::ZrddsCommunication& communication,
	const RuntimeConfig& config, core::MissionCommandType type,
	std::uint64_t sequence)
{
	const core::TimestampMs now = wallClockMs();
	core::MissionCommand command;
	command.target_uav_id = 0;
	command.mission_id = config.mission_id;
	command.sequence_number = sequence;
	command.timestamp_ms = now;
	command.valid_until_ms = now + 5000;
	command.command_type = type;
	return communication.publishMissionCommand(command);
}

bool publishLeases(communication::ZrddsCommunication& communication,
	RuntimeConfig& config, bool active)
{
	const core::TimestampMs now = wallClockMs();
	bool all_published = true;
	for (Follower& follower : config.followers)
	{
		core::FormationCommand command;
		command.target_uav_id = follower.id;
		command.leader_uav_id = config.leader_id;
		command.sequence_number = ++follower.sequence;
		command.timestamp_ms = now;
		command.valid_until_ms = now + config.lease_duration_ms;
		command.active = active;
		command.offset = follower.offset;
		command.max_speed_mps = config.formation_speed_mps;
		all_published = communication.publishFormationCommand(command) &&
			all_published;
	}
	return all_published;
}
}

int main(int argc, char** argv)
{
	RuntimeConfig config;
	if (!parseArguments(argc, argv, config))
		return (argc == 2 && (std::string(argv[1]) == "--help" ||
			std::string(argv[1]) == "-h")) ? 0 : 2;
	if (!validate(config))
	{
		std::cerr << "Invalid supervisor configuration.\n";
		return 2;
	}

	try
	{
		communication::ZrddsCommunication communication(config.domain_id);
		if (!communication.start(config.leader_id))
		{
			std::cerr << "Failed to start ZRDDS communication.\n";
			return 1;
		}
		std::signal(SIGINT, requestStop);
		std::cout << "[SUPERVISOR] ready leader_id=" << config.leader_id
			<< " mission_id=" << config.mission_id
			<< " followers=" << config.followers.size()
			<< " domain_id=" << config.domain_id << '\n';
		std::this_thread::sleep_for(std::chrono::milliseconds(config.discovery_ms));

		const std::chrono::steady_clock::time_point started =
			std::chrono::steady_clock::now();
		bool started_ok = false;
		// VOLATILE readers are started first by the deployment script. A short
		// same-sequence burst still covers late discovery without creating
		// multiple business transitions at receivers.
		for (int attempt = 0; attempt < 3; ++attempt)
		{
			started_ok = publishMission(
				communication, config, core::MissionCommandType::START, 1) ||
				started_ok;
			std::this_thread::sleep_for(std::chrono::milliseconds(250));
		}
		std::cout << "[MISSION] command=START published="
			<< (started_ok ? 1 : 0) << '\n';

		while (g_stop_requested == 0)
		{
			const auto now = std::chrono::steady_clock::now();
			if (config.duration_ms != 0 &&
				std::chrono::duration_cast<std::chrono::milliseconds>(
					now - started).count() >=
					static_cast<long long>(config.duration_ms)) break;
			const bool leases_ok = publishLeases(communication, config, true);
			std::cout << "[FORMATION] leases_published="
				<< (leases_ok ? 1 : 0) << '\n';
			std::this_thread::sleep_for(
				std::chrono::milliseconds(config.lease_period_ms));
		}

		bool abort_ok = false;
		for (int attempt = 0; attempt < 3; ++attempt)
		{
			abort_ok = publishMission(
				communication, config, core::MissionCommandType::ABORT, 2) ||
				abort_ok;
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}
		const bool stop_leases_ok = publishLeases(communication, config, false);
		std::cout << "[MISSION] command=ABORT published="
			<< (abort_ok ? 1 : 0) << '\n'
			<< "[FORMATION] stop_leases_published="
			<< (stop_leases_ok ? 1 : 0) << '\n';
		std::this_thread::sleep_for(std::chrono::milliseconds(250));
		communication.stop();
		return started_ok && abort_ok && stop_leases_ok ? 0 : 1;
	}
	catch (const std::exception& error)
	{
		std::cerr << "Supervisor failed: " << error.what() << '\n';
		return 1;
	}
}
