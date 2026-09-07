#include "multi_uav/platform/RealUavUdpCommandSocketReceiver.hpp"
#include "multi_uav/platform/RealUavUdpCommandEgress.hpp"

#include <arpa/inet.h>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

namespace
{

using multi_uav::core::TimestampMs;
using multi_uav::core::Velocity3D;
using multi_uav::platform::IRealUavUdpCommandDatagramSink;
using multi_uav::platform::RealUavCommandResolution;
using multi_uav::platform::RealUavUdpCommandEgress;
using multi_uav::platform::RealUavUdpCommandEgressConfig;
using multi_uav::platform::RealUavUdpCommandEgressStatus;
using multi_uav::platform::RealUavUdpCommandIngressStatus;
using multi_uav::platform::RealUavUdpCommandSocketReceiveStatus;
using multi_uav::platform::RealUavUdpCommandSocketReceiver;
using multi_uav::platform::RealUavUdpCommandSocketReceiverConfig;

void require(bool condition, const char* message)
{
	if (!condition)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		std::exit(1);
	}
}

TimestampMs wallClockMs()
{
	return static_cast<TimestampMs>(
		std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::system_clock::now().time_since_epoch()).count());
}

RealUavUdpCommandSocketReceiverConfig validReceiverConfig()
{
	RealUavUdpCommandSocketReceiverConfig config;
	config.listen_ipv4 = "127.0.0.1";
	config.listen_port = 0;
	config.expected_source_ipv4 = "127.0.0.1";
	config.receive_timeout_ms = 20;
	config.ingress.expected_uav_id = 3;
	config.ingress.max_validity_window_ms = 300;
	config.ingress.max_future_skew_ms = 100;
	config.ingress.max_horizontal_speed_mps = 5.0;
	config.ingress.max_vertical_speed_mps = 2.0;
	return config;
}

class UdpSenderSink final : public IRealUavUdpCommandDatagramSink
{
public:
	UdpSenderSink(
		const char* source_ipv4,
		const char* destination_ipv4,
		std::uint16_t destination_port)
		: socket_fd_(socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)),
		  destination_()
	{
		if (socket_fd_ < 0)
		{
			return;
		}

		sockaddr_in source = {};
		source.sin_family = AF_INET;
		source.sin_port = 0;
		if (inet_pton(AF_INET, source_ipv4, &source.sin_addr) != 1 ||
			bind(
				socket_fd_,
				reinterpret_cast<const sockaddr*>(&source),
				sizeof(source)) != 0)
		{
			close(socket_fd_);
			socket_fd_ = -1;
			return;
		}

		destination_.sin_family = AF_INET;
		destination_.sin_port = htons(destination_port);
		if (inet_pton(
				AF_INET,
				destination_ipv4,
				&destination_.sin_addr) != 1)
		{
			close(socket_fd_);
			socket_fd_ = -1;
		}
	}

	~UdpSenderSink()
	{
		if (socket_fd_ >= 0)
		{
			close(socket_fd_);
		}
	}

	bool isOpen() const
	{
		return socket_fd_ >= 0;
	}

	bool sendDatagram(const char* data, std::size_t size) override
	{
		if (socket_fd_ < 0 || data == nullptr)
		{
			return false;
		}
		const ssize_t sent = sendto(
			socket_fd_,
			data,
			size,
			0,
			reinterpret_cast<const sockaddr*>(&destination_),
			sizeof(destination_));
		return sent >= 0 && static_cast<std::size_t>(sent) == size;
	}

	bool sendRaw(const std::string& datagram)
	{
		return sendDatagram(datagram.data(), datagram.size());
	}

private:
	int socket_fd_;
	sockaddr_in destination_;
};

std::string commandPacket(TimestampMs timestamp_ms)
{
	return "AVOIDANCE_COMMAND_V1,3," + std::to_string(timestamp_ms) + ',' +
		std::to_string(timestamp_ms + 300) + ",1,1.0,2.0,0.5";
}

void testLoopbackEgressSourceGateIngressAndWatchdog()
{
	RealUavUdpCommandSocketReceiver receiver(validReceiverConfig());
	require(receiver.start(), "loopback receiver starts");
	require(receiver.isStarted(), "receiver reports started");
	require(receiver.boundPort() != 0, "ephemeral port is resolved");

	UdpSenderSink trusted_sender(
		"127.0.0.1", "127.0.0.1", receiver.boundPort());
	require(trusted_sender.isOpen(), "trusted sender starts");

	RealUavUdpCommandEgressConfig egress_config;
	egress_config.expected_uav_id = 3;
	egress_config.max_command_age_ms = 300;
	egress_config.max_future_skew_ms = 100;
	egress_config.max_horizontal_speed_mps = 5.0;
	egress_config.max_vertical_speed_mps = 2.0;
	RealUavUdpCommandEgress egress(egress_config, trusted_sender);

	const TimestampMs now_ms = wallClockMs();
	multi_uav::core::AvoidanceCommand command;
	command.uav_id = 3;
	command.timestamp_ms = now_ms;
	command.active = true;
	command.desired_velocity.east_mps = 1.0;
	command.desired_velocity.north_mps = 2.0;
	command.desired_velocity.up_mps = 0.5;
	require(egress.processCommand(command, now_ms) ==
		RealUavUdpCommandEgressStatus::Accepted,
		"egress sends a real UDP V1 datagram");

	const auto accepted = receiver.receiveOnce(now_ms);
	require(accepted.status == RealUavUdpCommandSocketReceiveStatus::Accepted,
		"trusted source and valid V1 datagram are accepted");
	require(accepted.source_ipv4 == "127.0.0.1",
		"observed source address is preserved");

	Velocity3D velocity;
	require(receiver.resolveVelocity(now_ms + 300, velocity) ==
		RealUavCommandResolution::FreshCommand,
		"watchdog remains fresh at exact validity boundary");
	require(velocity.east_mps == 1.0 && velocity.north_mps == 2.0 &&
		velocity.up_mps == 0.5,
		"accepted ENU velocity is preserved");
	require(receiver.resolveVelocity(now_ms + 301, velocity) ==
		RealUavCommandResolution::ConservativeStop,
		"watchdog fails closed after expiry");
	require(velocity.east_mps == 0.0 && velocity.north_mps == 0.0 &&
		velocity.up_mps == 0.0,
		"expired command resolves to exact zero velocity");

	const TimestampMs next_timestamp = now_ms + 10;
	UdpSenderSink untrusted_sender(
		"127.0.0.2", "127.0.0.1", receiver.boundPort());
	require(untrusted_sender.isOpen(), "alternate loopback sender starts");
	require(untrusted_sender.sendRaw(commandPacket(next_timestamp)),
		"untrusted datagram reaches the UDP socket");
	const auto unexpected = receiver.receiveOnce(now_ms);
	require(unexpected.status ==
		RealUavUdpCommandSocketReceiveStatus::UnexpectedSource,
		"unexpected source is rejected before command parsing");
	require(unexpected.source_ipv4 == "127.0.0.2",
		"rejected source address is observable");

	require(trusted_sender.sendRaw(commandPacket(next_timestamp)),
		"trusted sender reuses the rejected timestamp");
	require(receiver.receiveOnce(now_ms).status ==
		RealUavUdpCommandSocketReceiveStatus::Accepted,
		"untrusted datagram did not advance ingress ordering state");

	require(trusted_sender.sendRaw("not-a-command"),
		"malformed datagram is sent");
	const auto malformed = receiver.receiveOnce(now_ms);
	require(malformed.status ==
		RealUavUdpCommandSocketReceiveStatus::DatagramRejected,
		"malformed trusted datagram is rejected by ingress");
	require(malformed.ingress_status ==
		RealUavUdpCommandIngressStatus::UnsupportedVersion,
		"ingress rejection reason is preserved");

	const std::string oversized(
		multi_uav::platform::kRealUavUdpCommandIngressMaxPacketBytes + 20,
		'x');
	require(trusted_sender.sendRaw(oversized), "oversized datagram is sent");
	const auto too_large = receiver.receiveOnce(now_ms);
	require(too_large.status ==
		RealUavUdpCommandSocketReceiveStatus::DatagramRejected,
		"oversized trusted datagram is rejected");
	require(too_large.ingress_status ==
		RealUavUdpCommandIngressStatus::PacketTooLarge,
		"MSG_TRUNC preserves oversized-datagram detection");

	require(receiver.receiveOnce(now_ms).status ==
		RealUavUdpCommandSocketReceiveStatus::NoDatagram,
		"receive timeout is reported without a socket error");
	receiver.stop();
	require(!receiver.isStarted(), "receiver stops cleanly");
	require(receiver.receiveOnce(now_ms).status ==
		RealUavUdpCommandSocketReceiveStatus::NotStarted,
		"receive after stop fails closed");
	require(receiver.resolveVelocity(now_ms, velocity) ==
		RealUavCommandResolution::ConservativeStop,
		"stop clears the accepted command");
}

void testInvalidSocketConfigurationIsRejected()
{
	RealUavUdpCommandSocketReceiverConfig config = validReceiverConfig();
	config.expected_source_ipv4 = "not-an-ipv4-address";
	RealUavUdpCommandSocketReceiver invalid_source(config);
	require(!invalid_source.start(), "invalid expected source is rejected");
	require(!invalid_source.isStarted(),
		"invalid configuration opens no socket");

	config = validReceiverConfig();
	config.expected_source_ipv4 = "0.0.0.0";
	RealUavUdpCommandSocketReceiver wildcard_source(config);
	require(!wildcard_source.start(),
		"wildcard expected source is rejected");

	config = validReceiverConfig();
	config.receive_timeout_ms = 0;
	RealUavUdpCommandSocketReceiver invalid_timeout(config);
	require(!invalid_timeout.start(), "zero receive timeout is rejected");
}

} // namespace

int main()
{
	testLoopbackEgressSourceGateIngressAndWatchdog();
	testInvalidSocketConfigurationIsRejected();
	std::cout << "[PASS] real UAV UDP command socket receiver tests"
		<< std::endl;
	return 0;
}
