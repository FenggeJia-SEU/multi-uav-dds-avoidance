#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "multi_uav/platform/RealUavUdpCommandEgress.hpp"

namespace multi_uav
{
namespace platform
{

/**
 * @brief Fixed local and remote endpoints for one Windows UDP command sender.
 *
 * Both addresses are numeric IPv4 literals. The sender binds source_ipv4 and
 * connects its datagram socket to destination_ipv4:destination_port, so the
 * command path cannot choose a destination per packet.
 */
struct RealUavUdpCommandSocketSenderConfig
{
	std::string source_ipv4;
	std::string destination_ipv4;
	std::uint16_t destination_port = 0;
};

/**
 * @brief Windows-only UDP unicast sink for validated command records.
 *
 * This class owns a single connected IPv4 datagram socket. It does not parse
 * commands, subscribe to DDS, publish ROS 2 data, or perform flight-control
 * operations. Validation and retry policy remain in RealUavUdpCommandEgress
 * and RealUavCommandForwarder.
 */
class RealUavUdpCommandSocketSender final :
	public IRealUavUdpCommandDatagramSink
{
public:
	explicit RealUavUdpCommandSocketSender(
		const RealUavUdpCommandSocketSenderConfig& config);
	~RealUavUdpCommandSocketSender() override;

	RealUavUdpCommandSocketSender(
		const RealUavUdpCommandSocketSender&) = delete;
	RealUavUdpCommandSocketSender& operator=(
		const RealUavUdpCommandSocketSender&) = delete;

	bool start();
	void stop();

	bool sendDatagram(const char* data, std::size_t size) override;

	bool isStarted() const;
	int lastSocketError() const;
	const RealUavUdpCommandSocketSenderConfig& config() const;

private:
	class Impl;
	void closeSocket();

	RealUavUdpCommandSocketSenderConfig config_;
	std::unique_ptr<Impl> impl_;
};

} // namespace platform
} // namespace multi_uav
