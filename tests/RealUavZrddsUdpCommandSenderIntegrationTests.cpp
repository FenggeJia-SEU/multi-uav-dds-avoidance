#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>

#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/platform/RealUavCommandForwarder.hpp"
#include "multi_uav/platform/RealUavUdpCommandSocketSender.hpp"
#include "FormationProcessCommunication.hpp"

namespace
{

using multi_uav::communication::ZrddsCommunication;
using multi_uav::core::AvoidanceCommand;
using multi_uav::core::TimestampMs;
using multi_uav::platform::RealUavCommandForwarder;
using multi_uav::platform::RealUavCommandForwarderStatus;
using multi_uav::platform::RealUavCommandForwarderStepResult;
using multi_uav::platform::RealUavUdpCommandEgressConfig;
using multi_uav::platform::RealUavUdpCommandSocketSender;
using multi_uav::platform::RealUavUdpCommandSocketSenderConfig;

void require(bool condition, const char* message)
{
	if (!condition)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		std::exit(1);
	}
}

class WinsockSession
{
public:
	WinsockSession()
	{
		WSADATA data = {};
		require(WSAStartup(MAKEWORD(2, 2), &data) == 0, "start Winsock");
	}

	~WinsockSession()
	{
		WSACleanup();
	}
};

class LoopbackReceiver
{
public:
	LoopbackReceiver()
	{
		socket_handle_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
		require(socket_handle_ != INVALID_SOCKET, "create UDP loopback receiver");
		DWORD timeout_ms = 100;
		require(setsockopt(
			socket_handle_, SOL_SOCKET, SO_RCVTIMEO,
			reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms)) !=
			SOCKET_ERROR,
			"set UDP loopback timeout");

		sockaddr_in endpoint = {};
		endpoint.sin_family = AF_INET;
		endpoint.sin_port = htons(0);
		require(InetPtonA(AF_INET, "127.0.0.1", &endpoint.sin_addr) == 1,
			"parse loopback address");
		require(bind(
			socket_handle_, reinterpret_cast<const sockaddr*>(&endpoint),
			sizeof(endpoint)) != SOCKET_ERROR,
			"bind UDP loopback receiver");
		int endpoint_size = sizeof(endpoint);
		require(getsockname(
			socket_handle_, reinterpret_cast<sockaddr*>(&endpoint),
			&endpoint_size) != SOCKET_ERROR,
			"read UDP loopback port");
		port_ = ntohs(endpoint.sin_port);
	}

	~LoopbackReceiver()
	{
		closesocket(socket_handle_);
	}

	std::uint16_t port() const
	{
		return port_;
	}

	bool receive(std::string& output)
	{
		char buffer[512] = {};
		const int received = recv(socket_handle_, buffer, sizeof(buffer), 0);
		if (received == SOCKET_ERROR)
		{
			const int error = WSAGetLastError();
			require(error == WSAETIMEDOUT || error == WSAEWOULDBLOCK,
				"unexpected UDP loopback receiver error");
			return false;
		}
		output.assign(buffer, static_cast<std::size_t>(received));
		return true;
	}

private:
	SOCKET socket_handle_ = INVALID_SOCKET;
	std::uint16_t port_ = 0;
};

TimestampMs wallClockMs()
{
	return static_cast<TimestampMs>(
		std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::system_clock::now().time_since_epoch()).count());
}

RealUavUdpCommandEgressConfig egressConfig()
{
	RealUavUdpCommandEgressConfig config;
	config.expected_uav_id = 3;
	config.max_command_age_ms = 300;
	config.max_future_skew_ms = 100;
	config.max_horizontal_speed_mps = 2.0;
	config.max_vertical_speed_mps = 1.0;
	return config;
}

AvoidanceCommand commandAt(
	multi_uav::core::UavId uav_id,
	TimestampMs timestamp_ms,
	double east_mps)
{
	AvoidanceCommand command;
	command.uav_id = uav_id;
	command.timestamp_ms = timestamp_ms;
	command.active = east_mps != 0.0;
	command.desired_velocity.east_mps = east_mps;
	command.desired_velocity.north_mps = 0.0;
	command.desired_velocity.up_mps = 0.0;
	return command;
}

bool publishUntilForwarded(
	multi_uav::communication::ICommunication& publisher,
	RealUavCommandForwarder& forwarder,
	AvoidanceCommand& command,
	RealUavCommandForwarderStepResult& result)
{
	for (int attempt = 0; attempt < 40; ++attempt)
	{
		command.timestamp_ms = wallClockMs();
		if (!publisher.publishAvoidanceCommand(command))
		{
			return false;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(25));
		result = forwarder.step(wallClockMs());
		if (result.status == RealUavCommandForwarderStatus::Forwarded)
		{
			return true;
		}
	}
	return false;
}

void testZrddsToFixedUdpUnicast(const std::string& executable)
{
	LoopbackReceiver receiver;
	RealUavUdpCommandSocketSenderConfig sender_config;
	sender_config.source_ipv4 = "127.0.0.1";
	sender_config.destination_ipv4 = "127.0.0.1";
	sender_config.destination_port = receiver.port();
	RealUavUdpCommandSocketSender sender(sender_config);
	require(sender.start(), "start fixed UDP sender");

	// Match deployment topology: each node owns one Participant in its own
	// process. This also avoids ZRDDS 2.5.0 racing a receive thread against
	// teardown when two Participants are destroyed inside one process.
	formation_test::ProcessCommunication publisher(executable, 80);
	formation_test::ProcessCommunication command_reader(executable, 80);
	require(publisher.start(9100), "start ZRDDS command publisher");
	require(command_reader.start(3), "start ZRDDS target command reader");
	RealUavCommandForwarder forwarder(egressConfig(), command_reader, sender);

	AvoidanceCommand zero = commandAt(3, wallClockMs(), 0.0);
	RealUavCommandForwarderStepResult result;
	require(publishUntilForwarded(publisher, forwarder, zero, result),
		"ZRDDS zero command is forwarded to UDP");

	std::string datagram;
	require(receiver.receive(datagram), "UDP receiver gets ZRDDS command");
	const std::string expected_prefix = "AVOIDANCE_COMMAND_V1,3," +
		std::to_string(result.command_timestamp_ms) + ',' +
		std::to_string(result.command_timestamp_ms + 300) +
		",0,0.000000,0.000000,0.000000";
	require(datagram == expected_prefix,
		"ZRDDS command serializes to exact V1 zero datagram");

	const TimestampMs duplicate_timestamp = result.command_timestamp_ms;
	require(publisher.publishAvoidanceCommand(commandAt(3, duplicate_timestamp, 0.0)),
		"publish duplicate target command");
	std::this_thread::sleep_for(std::chrono::milliseconds(100));
	require(forwarder.step(wallClockMs()).status ==
		RealUavCommandForwarderStatus::NoCommand,
		"duplicate ZRDDS timestamp is not forwarded");
	require(!receiver.receive(datagram), "duplicate does not reach UDP");

	require(publisher.publishAvoidanceCommand(commandAt(4, wallClockMs(), 0.0)),
		"publish non-target command");
	std::this_thread::sleep_for(std::chrono::milliseconds(100));
	require(forwarder.step(wallClockMs()).status ==
		RealUavCommandForwarderStatus::NoCommand,
		"non-target ZRDDS command is not forwarded");
	require(!receiver.receive(datagram), "non-target command does not reach UDP");

	bool saw_overspeed_rejection = false;
	for (int attempt = 0; attempt < 40; ++attempt)
	{
		require(publisher.publishAvoidanceCommand(
			commandAt(3, wallClockMs(), 2.1)),
			"publish overspeed target command");
		std::this_thread::sleep_for(std::chrono::milliseconds(25));
		const RealUavCommandForwarderStepResult rejected =
			forwarder.step(wallClockMs());
		if (rejected.status == RealUavCommandForwarderStatus::Rejected)
		{
			saw_overspeed_rejection = true;
			break;
		}
	}
	require(saw_overspeed_rejection,
		"overspeed ZRDDS command reaches egress rejection gate");
	require(!receiver.receive(datagram), "overspeed command does not reach UDP");

	sender.stop();
	publisher.requestProcessBoundaryExit();
	command_reader.requestProcessBoundaryExit();
	publisher.finishProcessBoundaryExit();
	command_reader.finishProcessBoundaryExit();
}

} // namespace

int main(int argc, char** argv)
{
	try
	{
		if (formation_test::workerMode(argc, argv))
		{
			ZrddsCommunication endpoint(formation_test::workerDomain(argv));
			return formation_test::serveWorker(endpoint, argv);
		}

		WinsockSession winsock;
		testZrddsToFixedUdpUnicast(argv[0]);
		std::cout << "[PASS] real UAV ZRDDS UDP command sender integration tests"
			<< std::endl;
		return 0;
	}
	catch (const std::exception& error)
	{
		std::cerr << "[FAIL] " << error.what() << std::endl;
		return 1;
	}
}
