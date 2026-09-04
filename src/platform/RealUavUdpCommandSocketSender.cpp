#include "multi_uav/platform/RealUavUdpCommandSocketSender.hpp"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>

#include <limits>

namespace multi_uav
{
namespace platform
{

class RealUavUdpCommandSocketSender::Impl
{
public:
	SOCKET socket_handle = INVALID_SOCKET;
	bool winsock_started = false;
	int last_socket_error = 0;
};

namespace
{

bool isAllowedUnicastAddress(const in_addr& address)
{
	const unsigned long host_order = ntohl(address.s_addr);
	return host_order != INADDR_ANY &&
		host_order != INADDR_BROADCAST &&
		!IN_MULTICAST(host_order);
}

} // namespace

RealUavUdpCommandSocketSender::RealUavUdpCommandSocketSender(
	const RealUavUdpCommandSocketSenderConfig& config)
	: config_(config),
	  impl_(new Impl())
{
}

RealUavUdpCommandSocketSender::~RealUavUdpCommandSocketSender()
{
	stop();
}

void RealUavUdpCommandSocketSender::closeSocket()
{
	if (impl_->socket_handle != INVALID_SOCKET)
	{
		closesocket(impl_->socket_handle);
		impl_->socket_handle = INVALID_SOCKET;
	}
	if (impl_->winsock_started)
	{
		WSACleanup();
		impl_->winsock_started = false;
	}
}

bool RealUavUdpCommandSocketSender::start()
{
	stop();
	impl_->last_socket_error = 0;

	if (config_.source_ipv4.empty() || config_.destination_ipv4.empty() ||
		config_.destination_port == 0)
	{
		impl_->last_socket_error = WSAEINVAL;
		return false;
	}

	WSADATA winsock_data = {};
	const int startup_result = WSAStartup(MAKEWORD(2, 2), &winsock_data);
	if (startup_result != 0)
	{
		impl_->last_socket_error = startup_result;
		return false;
	}
	impl_->winsock_started = true;

	in_addr source_address = {};
	in_addr destination_address = {};
	if (InetPtonA(AF_INET, config_.source_ipv4.c_str(), &source_address) != 1 ||
		InetPtonA(
			AF_INET,
			config_.destination_ipv4.c_str(),
			&destination_address) != 1 ||
		!isAllowedUnicastAddress(source_address) ||
		!isAllowedUnicastAddress(destination_address))
	{
		impl_->last_socket_error = WSAEINVAL;
		closeSocket();
		return false;
	}

	const SOCKET socket_handle = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if (socket_handle == INVALID_SOCKET)
	{
		impl_->last_socket_error = WSAGetLastError();
		closeSocket();
		return false;
	}
	impl_->socket_handle = socket_handle;

	const BOOL broadcast_disabled = FALSE;
	if (setsockopt(
			socket_handle,
			SOL_SOCKET,
			SO_BROADCAST,
			reinterpret_cast<const char*>(&broadcast_disabled),
			sizeof(broadcast_disabled)) == SOCKET_ERROR)
	{
		impl_->last_socket_error = WSAGetLastError();
		closeSocket();
		return false;
	}

	sockaddr_in local_endpoint = {};
	local_endpoint.sin_family = AF_INET;
	local_endpoint.sin_port = htons(0);
	local_endpoint.sin_addr = source_address;
	if (bind(
			socket_handle,
			reinterpret_cast<const sockaddr*>(&local_endpoint),
			sizeof(local_endpoint)) == SOCKET_ERROR)
	{
		impl_->last_socket_error = WSAGetLastError();
		closeSocket();
		return false;
	}

	sockaddr_in remote_endpoint = {};
	remote_endpoint.sin_family = AF_INET;
	remote_endpoint.sin_port = htons(config_.destination_port);
	remote_endpoint.sin_addr = destination_address;
	if (connect(
			socket_handle,
			reinterpret_cast<const sockaddr*>(&remote_endpoint),
			sizeof(remote_endpoint)) == SOCKET_ERROR)
	{
		impl_->last_socket_error = WSAGetLastError();
		closeSocket();
		return false;
	}

	return true;
}

void RealUavUdpCommandSocketSender::stop()
{
	closeSocket();
}

bool RealUavUdpCommandSocketSender::sendDatagram(
	const char* data,
	std::size_t size)
{
	if (impl_->socket_handle == INVALID_SOCKET)
	{
		impl_->last_socket_error = WSAENOTSOCK;
		return false;
	}
	if (data == nullptr || size == 0 || size > kRealUavUdpCommandMaxPacketBytes ||
		size > static_cast<std::size_t>(std::numeric_limits<int>::max()))
	{
		impl_->last_socket_error = WSAEMSGSIZE;
		return false;
	}

	const int sent = send(
		impl_->socket_handle,
		data,
		static_cast<int>(size),
		0);
	if (sent == SOCKET_ERROR)
	{
		impl_->last_socket_error = WSAGetLastError();
		return false;
	}
	if (sent != static_cast<int>(size))
	{
		impl_->last_socket_error = WSAEMSGSIZE;
		return false;
	}

	impl_->last_socket_error = 0;
	return true;
}

bool RealUavUdpCommandSocketSender::isStarted() const
{
	return impl_->socket_handle != INVALID_SOCKET;
}

int RealUavUdpCommandSocketSender::lastSocketError() const
{
	return impl_->last_socket_error;
}

const RealUavUdpCommandSocketSenderConfig&
	RealUavUdpCommandSocketSender::config() const
{
	return config_;
}

} // namespace platform
} // namespace multi_uav
