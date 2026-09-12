#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/platform/RealUavRuntimeDefaults.hpp"
#include "multi_uav/platform/RealUavUdpStateIngress.hpp"

namespace
{

std::atomic<bool> g_running(true);

BOOL WINAPI consoleHandler(DWORD signal)
{
	if (signal == CTRL_C_EVENT || signal == CTRL_BREAK_EVENT ||
		signal == CTRL_CLOSE_EVENT)
	{
		g_running.store(false);
		return TRUE;
	}
	return FALSE;
}

struct AppConfig
{
	multi_uav::core::UavId uav_id = 0;
	std::uint32_t domain_id =
		multi_uav::platform::kDefaultRealUavDdsDomainId;
	std::string listen_address = "0.0.0.0";
	std::uint16_t listen_port = 15001;
	std::string source_address;
	multi_uav::core::TimestampMs max_age_ms = 1000;
	multi_uav::core::TimestampMs max_future_ms = 1000;
	double max_horizontal_position_m = 0.0;
	double min_up_m = 0.0;
	double max_up_m = 0.0;
	double max_horizontal_speed_mps = 0.0;
	double max_vertical_speed_mps = 0.0;
};

void printUsage()
{
	std::cout
		<< "Usage: real_uav_udp_zrdds_bridge --uav-id <id> [options]\n"
		<< "Options:\n"
		<< "  --domain-id <0..230>     DDS domain (default 80)\n"
		<< "  --listen-address <IPv4>  Bind address (default 0.0.0.0)\n"
		<< "  --listen-port <port>     UDP port (default 15001)\n"
		<< "  --source-address <IPv4>  Required Raspberry Pi source address\n"
		<< "  --max-age-ms <ms>        Old-state limit (default 1000)\n"
		<< "  --max-future-ms <ms>     Future-clock limit (default 1000)\n"
		<< "  --max-horizontal-position-m <m>  Required ENU radius limit\n"
		<< "  --min-up-m <m>           Required minimum ENU altitude\n"
		<< "  --max-up-m <m>           Required maximum ENU altitude\n"
		<< "  --max-horizontal-speed-mps <m/s> Required horizontal speed limit\n"
		<< "  --max-vertical-speed-mps <m/s>   Required vertical speed limit\n"
		<< "  --help                   Show this message\n";
}

bool parseUnsigned(const char* text, std::uint64_t& output)
{
	if (text == nullptr || *text == '\0' || *text == '-' || *text == '+')
	{
		return false;
	}

	errno = 0;
	char* end = nullptr;
	const unsigned long long value = std::strtoull(text, &end, 10);
	if (errno == ERANGE || end == text || end == nullptr || *end != '\0')
	{
		return false;
	}

	output = static_cast<std::uint64_t>(value);
	return true;
}

bool parseFiniteDouble(const char* text, double& output)
{
	if (text == nullptr || *text == '\0')
	{
		return false;
	}

	errno = 0;
	char* end = nullptr;
	const double value = std::strtod(text, &end);
	if (errno == ERANGE || end == text || end == nullptr || *end != '\0' ||
		!std::isfinite(value))
	{
		return false;
	}

	output = value;
	return true;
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
				parsed > std::numeric_limits<multi_uav::core::UavId>::max())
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
		else if (argument == "--listen-address")
		{
			config.listen_address = value;
		}
		else if (argument == "--listen-port")
		{
			if (!parseUnsigned(value, parsed) || parsed == 0 || parsed > 65535)
			{
				std::cerr << "Invalid UDP port" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.listen_port = static_cast<std::uint16_t>(parsed);
		}
		else if (argument == "--source-address")
		{
			config.source_address = value;
		}
		else if (argument == "--max-age-ms")
		{
			if (!parseUnsigned(value, parsed))
			{
				std::cerr << "Invalid max age" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.max_age_ms = parsed;
		}
		else if (argument == "--max-future-ms")
		{
			if (!parseUnsigned(value, parsed))
			{
				std::cerr << "Invalid future skew" << std::endl;
				return ArgumentParseResult::Error;
			}
			config.max_future_ms = parsed;
		}
		else if (argument == "--max-horizontal-position-m")
		{
			if (!parseFiniteDouble(value, config.max_horizontal_position_m))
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
		else if (argument == "--max-horizontal-speed-mps")
		{
			if (!parseFiniteDouble(value, config.max_horizontal_speed_mps))
			{
				std::cerr << "Invalid horizontal speed limit" << std::endl;
				return ArgumentParseResult::Error;
			}
		}
		else if (argument == "--max-vertical-speed-mps")
		{
			if (!parseFiniteDouble(value, config.max_vertical_speed_mps))
			{
				std::cerr << "Invalid vertical speed limit" << std::endl;
				return ArgumentParseResult::Error;
			}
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
	if (config.source_address.empty())
	{
		std::cerr << "--source-address is required" << std::endl;
		return ArgumentParseResult::Error;
	}
	if (config.max_horizontal_position_m <= 0.0 ||
		config.max_up_m <= config.min_up_m ||
		config.max_horizontal_speed_mps <= 0.0 ||
		config.max_vertical_speed_mps <= 0.0)
	{
		std::cerr << "Explicit physical state-envelope limits are required"
			<< std::endl;
		return ArgumentParseResult::Error;
	}
	return ArgumentParseResult::Ok;
}

multi_uav::core::TimestampMs wallClockMs()
{
	return static_cast<multi_uav::core::TimestampMs>(
		std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::system_clock::now().time_since_epoch()).count());
}

} // namespace

int main(int argc, char** argv)
{
	AppConfig config;
	const ArgumentParseResult argument_result =
		parseArguments(argc, argv, config);
	if (argument_result != ArgumentParseResult::Ok)
	{
		return argument_result == ArgumentParseResult::Help ? 0 : 2;
	}

	WSADATA winsock_data;
	if (WSAStartup(MAKEWORD(2, 2), &winsock_data) != 0)
	{
		std::cerr << "WSAStartup failed" << std::endl;
		return 1;
	}

	SOCKET socket_handle = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if (socket_handle == INVALID_SOCKET)
	{
		std::cerr << "UDP socket creation failed: " << WSAGetLastError() << std::endl;
		WSACleanup();
		return 1;
	}

	DWORD receive_timeout_ms = 200;
	setsockopt(
		socket_handle,
		SOL_SOCKET,
		SO_RCVTIMEO,
		reinterpret_cast<const char*>(&receive_timeout_ms),
		sizeof(receive_timeout_ms));

	sockaddr_in local_address = {};
	local_address.sin_family = AF_INET;
	local_address.sin_port = htons(config.listen_port);
	if (InetPtonA(
			AF_INET,
			config.listen_address.c_str(),
			&local_address.sin_addr) != 1)
	{
		std::cerr << "Invalid listen IPv4 address" << std::endl;
		closesocket(socket_handle);
		WSACleanup();
		return 2;
	}

	in_addr expected_source_address = {};
	if (InetPtonA(
			AF_INET,
			config.source_address.c_str(),
			&expected_source_address) != 1)
	{
		std::cerr << "Invalid source IPv4 address" << std::endl;
		closesocket(socket_handle);
		WSACleanup();
		return 2;
	}

	if (bind(
			socket_handle,
			reinterpret_cast<const sockaddr*>(&local_address),
			sizeof(local_address)) == SOCKET_ERROR)
	{
		std::cerr << "UDP bind failed: " << WSAGetLastError() << std::endl;
		closesocket(socket_handle);
		WSACleanup();
		return 1;
	}

	multi_uav::communication::ZrddsCommunication communication(
		config.domain_id);
	if (!communication.start(config.uav_id))
	{
		std::cerr << "ZRDDS start failed for UAV " << config.uav_id << std::endl;
		closesocket(socket_handle);
		WSACleanup();
		return 1;
	}

	multi_uav::platform::RealUavUdpStateIngressConfig ingress_config;
	ingress_config.expected_uav_id = config.uav_id;
	ingress_config.max_state_age_ms = config.max_age_ms;
	ingress_config.max_future_skew_ms = config.max_future_ms;
	ingress_config.max_horizontal_position_m =
		config.max_horizontal_position_m;
	ingress_config.min_up_m = config.min_up_m;
	ingress_config.max_up_m = config.max_up_m;
	ingress_config.max_horizontal_speed_mps =
		config.max_horizontal_speed_mps;
	ingress_config.max_vertical_speed_mps = config.max_vertical_speed_mps;
	multi_uav::platform::RealUavUdpStateIngress ingress(
		ingress_config,
		communication);

	SetConsoleCtrlHandler(consoleHandler, TRUE);
	std::cout << "Read-only UDP -> ZRDDS bridge listening on "
		<< config.listen_address << ':' << config.listen_port
		<< " for UAV " << config.uav_id
		<< ", accepting source " << config.source_address
		<< ", domain " << config.domain_id << std::endl;
	std::cout << "Physical envelope: horizontal radius <= "
		<< config.max_horizontal_position_m << " m, up in ["
		<< config.min_up_m << ", " << config.max_up_m
		<< "] m, horizontal speed <= "
		<< config.max_horizontal_speed_mps
		<< " m/s, vertical speed <= "
		<< config.max_vertical_speed_mps << " m/s" << std::endl;
	std::cout << "No flight-control command path is active." << std::endl;

	std::uint64_t accepted_count = 0;
	std::uint64_t rejected_count = 0;
	char buffer[1024];

	while (g_running.load())
	{
		sockaddr_in remote_address = {};
		int remote_address_size = sizeof(remote_address);
		const int received = recvfrom(
			socket_handle,
			buffer,
			static_cast<int>(sizeof(buffer)),
			0,
			reinterpret_cast<sockaddr*>(&remote_address),
			&remote_address_size);

		if (received == SOCKET_ERROR)
		{
			const int error = WSAGetLastError();
			if (error == WSAETIMEDOUT || error == WSAEWOULDBLOCK)
			{
				continue;
			}
			std::cerr << "UDP receive failed: " << error << std::endl;
			break;
		}

		if (remote_address.sin_family != AF_INET ||
			remote_address.sin_addr.s_addr != expected_source_address.s_addr)
		{
			++rejected_count;
			if (rejected_count == 1 || rejected_count % 100 == 0)
			{
				std::cerr << "Rejected UDP state (unexpected_source), total rejected: "
					<< rejected_count << std::endl;
			}
			continue;
		}

		const multi_uav::platform::RealUavUdpStateIngressStatus status =
			ingress.processDatagram(
				buffer,
				static_cast<std::size_t>(received),
				wallClockMs());

		if (status == multi_uav::platform::RealUavUdpStateIngressStatus::Accepted)
		{
			++accepted_count;
			if (accepted_count == 1 || accepted_count % 50 == 0)
			{
				std::cout << "Published UAV_STATE samples: " << accepted_count << std::endl;
			}
		}
		else
		{
			++rejected_count;
			if (rejected_count == 1 || rejected_count % 100 == 0)
			{
				std::cerr << "Rejected UDP state ("
					<< multi_uav::platform::toString(status)
					<< "), total rejected: " << rejected_count << std::endl;
			}
		}
	}

	communication.stop();
	closesocket(socket_handle);
	WSACleanup();
	std::cout << "Bridge stopped. accepted=" << accepted_count
		<< ", rejected=" << rejected_count << std::endl;
	return 0;
}
