#pragma once

#include <cstdint>
#include <string>

#include "multi_uav/platform/RealUavUdpCommandIngress.hpp"

namespace multi_uav
{
namespace platform
{

enum class RealUavUdpCommandSocketReceiveStatus : std::uint8_t
{
	Accepted = 0,
	NoDatagram,
	UnexpectedSource,
	DatagramRejected,
	SocketError,
	NotStarted
};

const char* toString(RealUavUdpCommandSocketReceiveStatus status);

struct RealUavUdpCommandSocketReceiverConfig
{
	std::string listen_ipv4 = "0.0.0.0";
	std::uint16_t listen_port = 0;
	std::string expected_source_ipv4;
	std::uint32_t receive_timeout_ms = 20;
	RealUavUdpCommandIngressConfig ingress;
};

struct RealUavUdpCommandSocketReceiveResult
{
	RealUavUdpCommandSocketReceiveStatus status =
		RealUavUdpCommandSocketReceiveStatus::NotStarted;
	RealUavUdpCommandIngressStatus ingress_status =
		RealUavUdpCommandIngressStatus::EmptyPacket;
	std::string source_ipv4;
	std::uint16_t source_port = 0;
	int socket_error = 0;
};

/**
 * @brief POSIX UDP receiver with an exact IPv4 source allow-list.
 *
 * Accepted datagrams are passed to RealUavUdpCommandIngress. This class owns
 * no ROS 2 publisher, serial port or flight-control output.
 */
class RealUavUdpCommandSocketReceiver
{
public:
	explicit RealUavUdpCommandSocketReceiver(
		const RealUavUdpCommandSocketReceiverConfig& config);
	~RealUavUdpCommandSocketReceiver();

	RealUavUdpCommandSocketReceiver(
		const RealUavUdpCommandSocketReceiver&) = delete;
	RealUavUdpCommandSocketReceiver& operator=(
		const RealUavUdpCommandSocketReceiver&) = delete;

	bool start();
	void stop();

	RealUavUdpCommandSocketReceiveResult receiveOnce(
		core::TimestampMs now_ms);

	RealUavCommandResolution resolveVelocity(
		core::TimestampMs now_ms,
		core::Velocity3D& output_velocity) const;
	const core::AvoidanceCommand& lastAcceptedCommand() const;
	core::TimestampMs lastValidUntilMs() const;

	bool isStarted() const;
	std::uint16_t boundPort() const;
	int lastSocketError() const;

private:
	RealUavUdpCommandSocketReceiverConfig config_;
	RealUavUdpCommandIngress ingress_;
	int socket_fd_;
	std::uint32_t expected_source_address_;
	std::uint16_t bound_port_;
	int last_socket_error_;
};

} // namespace platform
} // namespace multi_uav
