#pragma once

#include <cstdint>

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/platform/RealUavUdpCommandEgress.hpp"

namespace multi_uav
{
namespace platform
{

enum class RealUavCommandForwarderStatus : std::uint8_t
{
	NoCommand = 0,
	Forwarded,
	Rejected,
	RetryPending
};

const char* toString(RealUavCommandForwarderStatus status);

struct RealUavCommandForwarderStepResult
{
	RealUavCommandForwarderStatus status =
		RealUavCommandForwarderStatus::NoCommand;
	bool source_command_taken = false;
	bool has_egress_status = false;
	RealUavUdpCommandEgressStatus egress_status =
		RealUavUdpCommandEgressStatus::Accepted;
	core::TimestampMs command_timestamp_ms = 0;
	core::TimestampMs validity_window_ms = 0;
};

/**
 * @brief Composes DDS command consumption with safe UDP record generation.
 *
 * This class owns no socket. A SendFailed result is retained for retry; a
 * newer source command may replace that pending retry, while an older or equal
 * source timestamp cannot roll it back. All validation remains delegated to
 * RealUavUdpCommandEgress. The communication and sink dependencies are
 * non-owning and must outlive this single-threaded forwarder.
 */
class RealUavCommandForwarder
{
public:
	RealUavCommandForwarder(
		const RealUavUdpCommandEgressConfig& config,
		communication::ICommunication& communication,
		IRealUavUdpCommandDatagramSink& sink);

	RealUavCommandForwarderStepResult step(
		core::TimestampMs now_ms);

	void reset();

	bool hasRetryPending() const;
	core::TimestampMs pendingTimestampMs() const;

private:
	communication::ICommunication& communication_;
	RealUavUdpCommandEgress egress_;
	bool has_pending_command_;
	core::AvoidanceCommand pending_command_;
};

} // namespace platform
} // namespace multi_uav
