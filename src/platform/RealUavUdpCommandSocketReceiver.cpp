#include "multi_uav/platform/RealUavUdpCommandSocketReceiver.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace multi_uav
{
namespace platform
{

const char* toString(RealUavUdpCommandSocketReceiveStatus status)
{
	switch (status)
	{
	case RealUavUdpCommandSocketReceiveStatus::Accepted:
		return "accepted";
	case RealUavUdpCommandSocketReceiveStatus::NoDatagram:
		return "no_datagram";
	case RealUavUdpCommandSocketReceiveStatus::UnexpectedSource:
		return "unexpected_source";
	case RealUavUdpCommandSocketReceiveStatus::DatagramRejected:
		return "datagram_rejected";
	case RealUavUdpCommandSocketReceiveStatus::SocketError:
		return "socket_error";
	case RealUavUdpCommandSocketReceiveStatus::NotStarted:
		return "not_started";
	default:
		return "unknown";
	}
}

RealUavUdpCommandSocketReceiver::RealUavUdpCommandSocketReceiver(
	const RealUavUdpCommandSocketReceiverConfig& config)
	: config_(config),
	  ingress_(config.ingress),
	  socket_fd_(-1),
	  expected_source_address_(0),
	  bound_port_(0),
	  last_socket_error_(0)
{
}

RealUavUdpCommandSocketReceiver::~RealUavUdpCommandSocketReceiver()
{
	stop();
}

bool RealUavUdpCommandSocketReceiver::start()
{
	stop();
	last_socket_error_ = 0;

	if (config_.listen_ipv4.empty() ||
		config_.expected_source_ipv4.empty() ||
		config_.receive_timeout_ms == 0)
	{
		last_socket_error_ = EINVAL;
		return false;
	}

	in_addr listen_address = {};
	in_addr expected_source_address = {};
	if (inet_pton(
			AF_INET,
			config_.listen_ipv4.c_str(),
			&listen_address) != 1 ||
		inet_pton(
			AF_INET,
			config_.expected_source_ipv4.c_str(),
			&expected_source_address) != 1)
	{
		last_socket_error_ = EINVAL;
		return false;
	}
	const std::uint32_t expected_source_host_order =
		ntohl(expected_source_address.s_addr);
	if (expected_source_host_order == INADDR_ANY ||
		expected_source_host_order == INADDR_BROADCAST ||
		IN_MULTICAST(expected_source_host_order))
	{
		last_socket_error_ = EINVAL;
		return false;
	}

	const int socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if (socket_fd < 0)
	{
		last_socket_error_ = errno;
		return false;
	}

	timeval timeout = {};
	timeout.tv_sec = static_cast<time_t>(config_.receive_timeout_ms / 1000);
	timeout.tv_usec = static_cast<suseconds_t>(
		(config_.receive_timeout_ms % 1000) * 1000);
	if (setsockopt(
			socket_fd,
			SOL_SOCKET,
			SO_RCVTIMEO,
			&timeout,
			sizeof(timeout)) != 0)
	{
		last_socket_error_ = errno;
		close(socket_fd);
		return false;
	}

	sockaddr_in local_address = {};
	local_address.sin_family = AF_INET;
	local_address.sin_port = htons(config_.listen_port);
	local_address.sin_addr = listen_address;
	if (bind(
			socket_fd,
			reinterpret_cast<const sockaddr*>(&local_address),
			sizeof(local_address)) != 0)
	{
		last_socket_error_ = errno;
		close(socket_fd);
		return false;
	}

	socklen_t local_address_size = sizeof(local_address);
	if (getsockname(
			socket_fd,
			reinterpret_cast<sockaddr*>(&local_address),
			&local_address_size) != 0)
	{
		last_socket_error_ = errno;
		close(socket_fd);
		return false;
	}

	ingress_.reset();
	socket_fd_ = socket_fd;
	expected_source_address_ = expected_source_address.s_addr;
	bound_port_ = ntohs(local_address.sin_port);
	return true;
}

void RealUavUdpCommandSocketReceiver::stop()
{
	if (socket_fd_ >= 0)
	{
		close(socket_fd_);
	}
	socket_fd_ = -1;
	expected_source_address_ = 0;
	bound_port_ = 0;
	ingress_.reset();
}

RealUavUdpCommandSocketReceiveResult
	RealUavUdpCommandSocketReceiver::receiveOnce(core::TimestampMs now_ms)
{
	RealUavUdpCommandSocketReceiveResult result;
	if (socket_fd_ < 0)
	{
		return result;
	}

	char buffer[kRealUavUdpCommandIngressMaxPacketBytes + 1] = {};
	sockaddr_in remote_address = {};
	socklen_t remote_address_size = sizeof(remote_address);
	const ssize_t received = recvfrom(
		socket_fd_,
		buffer,
		sizeof(buffer),
		MSG_TRUNC,
		reinterpret_cast<sockaddr*>(&remote_address),
		&remote_address_size);

	if (received < 0)
	{
		const int receive_error = errno;
		if (receive_error == EAGAIN || receive_error == EWOULDBLOCK ||
			receive_error == EINTR)
		{
			result.status =
				RealUavUdpCommandSocketReceiveStatus::NoDatagram;
			return result;
		}

		last_socket_error_ = receive_error;
		result.status = RealUavUdpCommandSocketReceiveStatus::SocketError;
		result.socket_error = receive_error;
		return result;
	}

	char source_text[INET_ADDRSTRLEN] = {};
	if (remote_address.sin_family == AF_INET &&
		inet_ntop(
			AF_INET,
			&remote_address.sin_addr,
			source_text,
			sizeof(source_text)) != nullptr)
	{
		result.source_ipv4 = source_text;
	}
	result.source_port = ntohs(remote_address.sin_port);

	if (remote_address.sin_family != AF_INET ||
		remote_address.sin_addr.s_addr != expected_source_address_)
	{
		result.status =
			RealUavUdpCommandSocketReceiveStatus::UnexpectedSource;
		return result;
	}

	result.ingress_status = ingress_.processDatagram(
		buffer,
		static_cast<std::size_t>(received),
		now_ms);
	result.status = result.ingress_status ==
		RealUavUdpCommandIngressStatus::Accepted
		? RealUavUdpCommandSocketReceiveStatus::Accepted
		: RealUavUdpCommandSocketReceiveStatus::DatagramRejected;
	return result;
}

RealUavCommandResolution
	RealUavUdpCommandSocketReceiver::resolveVelocity(
		core::TimestampMs now_ms,
		core::Velocity3D& output_velocity) const
{
	return ingress_.resolveVelocity(now_ms, output_velocity);
}

const core::AvoidanceCommand&
	RealUavUdpCommandSocketReceiver::lastAcceptedCommand() const
{
	return ingress_.lastAcceptedCommand();
}

core::TimestampMs
	RealUavUdpCommandSocketReceiver::lastValidUntilMs() const
{
	return ingress_.lastValidUntilMs();
}

bool RealUavUdpCommandSocketReceiver::isStarted() const
{
	return socket_fd_ >= 0;
}

std::uint16_t RealUavUdpCommandSocketReceiver::boundPort() const
{
	return bound_port_;
}

int RealUavUdpCommandSocketReceiver::lastSocketError() const
{
	return last_socket_error_;
}

} // namespace platform
} // namespace multi_uav
