#include "multi_uav/platform/RealUavCommandForwarder.hpp"

namespace multi_uav
{
namespace platform
{

const char* toString(RealUavCommandForwarderStatus status)
{
	switch (status)
	{
	case RealUavCommandForwarderStatus::NoCommand:
		return "no_command";
	case RealUavCommandForwarderStatus::Forwarded:
		return "forwarded";
	case RealUavCommandForwarderStatus::Rejected:
		return "rejected";
	case RealUavCommandForwarderStatus::RetryPending:
		return "retry_pending";
	default:
		return "unknown";
	}
}

RealUavCommandForwarder::RealUavCommandForwarder(
	const RealUavUdpCommandEgressConfig& config,
	communication::ICommunication& communication,
	IRealUavUdpCommandDatagramSink& sink)
	: communication_(communication),
	  egress_(config, sink),
	  has_pending_command_(false),
	  pending_command_()
{
}

RealUavCommandForwarderStepResult RealUavCommandForwarder::step(
	core::TimestampMs now_ms)
{
	RealUavCommandForwarderStepResult result;
	core::AvoidanceCommand source_command;

	if (communication_.takeLatestAvoidanceCommand(source_command))
	{
		result.source_command_taken = true;
		if (!has_pending_command_ ||
			source_command.timestamp_ms > pending_command_.timestamp_ms)
		{
			pending_command_ = source_command;
			has_pending_command_ = true;
		}
	}

	if (!has_pending_command_)
	{
		return result;
	}

	result.has_egress_status = true;
	result.command_timestamp_ms = pending_command_.timestamp_ms;
	result.egress_status = egress_.processCommand(
		pending_command_,
		now_ms);

	if (result.egress_status == RealUavUdpCommandEgressStatus::Accepted)
	{
		result.validity_window_ms = egress_.currentValidityWindowMs();
		result.status = RealUavCommandForwarderStatus::Forwarded;
		has_pending_command_ = false;
		pending_command_ = core::AvoidanceCommand();
		return result;
	}

	if (result.egress_status == RealUavUdpCommandEgressStatus::SendFailed)
	{
		result.status = RealUavCommandForwarderStatus::RetryPending;
		return result;
	}

	result.status = RealUavCommandForwarderStatus::Rejected;
	has_pending_command_ = false;
	pending_command_ = core::AvoidanceCommand();
	return result;
}

void RealUavCommandForwarder::reset()
{
	has_pending_command_ = false;
	pending_command_ = core::AvoidanceCommand();
	egress_.reset();
}

bool RealUavCommandForwarder::hasRetryPending() const
{
	return has_pending_command_;
}

core::TimestampMs RealUavCommandForwarder::pendingTimestampMs() const
{
	return has_pending_command_ ? pending_command_.timestamp_ms : 0;
}

} // namespace platform
} // namespace multi_uav
