#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>

#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/platform/RealUavCommandForwarder.hpp"
#include "multi_uav/platform/RealUavUdpCommandSocketSender.hpp"

namespace
{

using multi_uav::communication::MockCommunication;
using multi_uav::core::AvoidanceCommand;
using multi_uav::core::TimestampMs;
using multi_uav::core::UavId;
using multi_uav::platform::RealUavCommandForwarder;
using multi_uav::platform::RealUavCommandForwarderStatus;
using multi_uav::platform::RealUavUdpCommandEgress;
using multi_uav::platform::RealUavUdpCommandEgressConfig;
using multi_uav::platform::RealUavUdpCommandEgressStatus;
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

class LoopbackReceiver
{
public:
	LoopbackReceiver()
	{
		socket_handle_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
		require(socket_handle_ != INVALID_SOCKET, "create loopback receiver");

		DWORD timeout_ms = 100;
		require(setsockopt(
			socket_handle_,
			SOL_SOCKET,
			SO_RCVTIMEO,
			reinterpret_cast<const char*>(&timeout_ms),
			sizeof(timeout_ms)) != SOCKET_ERROR,
			"set loopback receiver timeout");

		sockaddr_in endpoint = {};
		endpoint.sin_family = AF_INET;
		endpoint.sin_port = htons(0);
		require(InetPtonA(AF_INET, "127.0.0.1", &endpoint.sin_addr) == 1,
			"parse loopback address");
		require(bind(
			socket_handle_, reinterpret_cast<const sockaddr*>(&endpoint),
			sizeof(endpoint)) != SOCKET_ERROR,
			"bind loopback receiver");

		int endpoint_size = sizeof(endpoint);
		require(getsockname(
			socket_handle_, reinterpret_cast<sockaddr*>(&endpoint),
			&endpoint_size) != SOCKET_ERROR,
			"read loopback receiver port");
		port_ = ntohs(endpoint.sin_port);
	}

	~LoopbackReceiver()
	{
		if (socket_handle_ != INVALID_SOCKET)
		{
			closesocket(socket_handle_);
		}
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
				"loopback receiver unexpected socket error");
			return false;
		}
		output.assign(buffer, static_cast<std::size_t>(received));
		return true;
	}

private:
	SOCKET socket_handle_ = INVALID_SOCKET;
	std::uint16_t port_ = 0;
};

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

RealUavUdpCommandSocketSenderConfig validConfig(std::uint16_t port)
{
	RealUavUdpCommandSocketSenderConfig config;
	config.source_ipv4 = "127.0.0.1";
	config.destination_ipv4 = "127.0.0.1";
	config.destination_port = port;
	return config;
}

RealUavUdpCommandEgressConfig validEgressConfig(UavId uav_id)
{
	RealUavUdpCommandEgressConfig config;
	config.expected_uav_id = uav_id;
	config.max_command_age_ms = 300;
	config.max_future_skew_ms = 100;
	config.max_horizontal_speed_mps = 2.0;
	config.max_vertical_speed_mps = 1.0;
	return config;
}

AvoidanceCommand commandAt(UavId uav_id, TimestampMs timestamp_ms)
{
	AvoidanceCommand command;
	command.uav_id = uav_id;
	command.timestamp_ms = timestamp_ms;
	command.active = false;
	command.desired_velocity.east_mps = 0.0;
	command.desired_velocity.north_mps = 0.0;
	command.desired_velocity.up_mps = 0.0;
	return command;
}

void testSenderOwnsWinsockLifecycle()
{
	RealUavUdpCommandSocketSender sender(validConfig(9));
	require(sender.start(),
		"sender starts without an externally initialized Winsock session");
	require(sender.isStarted(), "sender owns a live socket");
	require(sender.sendDatagram("x", 1),
		"connected UDP send succeeds without an external Winsock session");
	sender.stop();
	require(!sender.isStarted(), "owned Winsock session stops cleanly");
}

void testRejectsUnsafeConfiguration()
{
	const RealUavUdpCommandSocketSenderConfig base = validConfig(16003);

	RealUavUdpCommandSocketSenderConfig config = base;
	config.source_ipv4.clear();
	RealUavUdpCommandSocketSender empty_source(config);
	require(!empty_source.start(), "empty source address is rejected");

	config = base;
	config.destination_ipv4 = "not-an-ipv4-address";
	RealUavUdpCommandSocketSender invalid_destination(config);
	require(!invalid_destination.start(), "invalid destination is rejected");

	config = base;
	config.source_ipv4 = "0.0.0.0";
	RealUavUdpCommandSocketSender wildcard_source(config);
	require(!wildcard_source.start(), "wildcard source is rejected");

	config = base;
	config.source_ipv4 = "239.1.2.3";
	RealUavUdpCommandSocketSender multicast_source(config);
	require(!multicast_source.start(), "multicast source is rejected");

	config = base;
	config.destination_ipv4 = "255.255.255.255";
	RealUavUdpCommandSocketSender broadcast_destination(config);
	require(!broadcast_destination.start(), "broadcast destination is rejected");

	config = base;
	config.destination_ipv4 = "239.1.2.3";
	RealUavUdpCommandSocketSender multicast_destination(config);
	require(!multicast_destination.start(), "multicast destination is rejected");

	config = base;
	config.destination_port = 0;
	RealUavUdpCommandSocketSender zero_port(config);
	require(!zero_port.start(), "zero destination port is rejected");
}

void testFixedDestinationAndLifecycle()
{
	LoopbackReceiver configured_receiver;
	LoopbackReceiver other_receiver;
	RealUavUdpCommandSocketSender sender(validConfig(configured_receiver.port()));
	require(!sender.sendDatagram("x", 1), "send before start fails closed");
	require(sender.start(), "sender starts on loopback");
	require(sender.isStarted(), "sender reports started");

	const std::string datagram = "single-fixed-destination";
	require(sender.sendDatagram(datagram.data(), datagram.size()),
		"sender emits datagram");
	std::string received;
	require(configured_receiver.receive(received),
		"configured receiver receives datagram");
	require(received == datagram, "configured receiver gets exact datagram");
	require(!other_receiver.receive(received),
		"other receiver does not receive fixed-destination datagram");

	sender.stop();
	require(!sender.isStarted(), "sender stops cleanly");
	require(!sender.sendDatagram(datagram.data(), datagram.size()),
		"send after stop fails closed");
}

void testEgressValidationAndRetryWithRealSocket()
{
	LoopbackReceiver receiver;
	RealUavUdpCommandSocketSender sender(validConfig(receiver.port()));
	const TimestampMs now_ms = 1700000000000ULL;

	RealUavUdpCommandEgress egress(validEgressConfig(3), sender);
	AvoidanceCommand invalid_id = commandAt(4, now_ms);
	require(egress.processCommand(invalid_id, now_ms) ==
		RealUavUdpCommandEgressStatus::UnexpectedUavId,
		"wrong UAV id is rejected before socket send");
	AvoidanceCommand overspeed = commandAt(3, now_ms);
	overspeed.desired_velocity.east_mps = 2.1;
	require(egress.processCommand(overspeed, now_ms) ==
		RealUavUdpCommandEgressStatus::HorizontalSpeedExceeded,
		"overspeed command is rejected before socket send");
	std::string received;
	require(!receiver.receive(received), "rejected commands do not reach UDP");

	MockCommunication publisher;
	MockCommunication command_reader;
	require(publisher.start(800) && command_reader.start(3),
		"start Mock command publisher and reader");
	RealUavCommandForwarder forwarder(
		validEgressConfig(3), command_reader, sender);
	const AvoidanceCommand zero = commandAt(3, now_ms + 10);
	require(publisher.publishAvoidanceCommand(zero), "publish zero command");
	require(forwarder.step(now_ms + 10).status ==
		RealUavCommandForwarderStatus::RetryPending,
		"closed sender retains command for retry");
	require(sender.start(), "sender starts after retry is pending");
	require(forwarder.step(now_ms + 11).status ==
		RealUavCommandForwarderStatus::Forwarded,
		"retry forwards once sender is available");
	require(receiver.receive(received), "forwarded retry reaches UDP receiver");
	require(received ==
		"AVOIDANCE_COMMAND_V1,3,1700000000010,1700000000310,0,"
		"0.000000,0.000000,0.000000",
		"forwarded retry preserves V1 zero command");
	require(!receiver.receive(received), "successful retry is not duplicated");

	command_reader.stop();
	publisher.stop();
	sender.stop();
}

} // namespace

int main()
{
	testSenderOwnsWinsockLifecycle();
	WinsockSession winsock;
	testRejectsUnsafeConfiguration();
	testFixedDestinationAndLifecycle();
	testEgressValidationAndRetryWithRealSocket();
	std::cout << "[PASS] real UAV UDP command socket sender tests" << std::endl;
	return 0;
}
