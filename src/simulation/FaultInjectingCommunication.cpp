#include "multi_uav/simulation/FaultInjectingCommunication.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace multi_uav
{
namespace simulation
{

FaultInjectingCommunication::FaultInjectingCommunication(
    communication::ICommunication& wrapped,
    const FaultInjectingCommunicationConfig& config)
    : wrapped_(wrapped), config_(config)
{
    const CommunicationOutageWindow windows[] = {
        config_.state_uplink.outage,
        config_.avoidance_downlink.outage,
        config_.mission_downlink.outage
    };
    for (const CommunicationOutageWindow& window : windows)
    {
        if (window.enabled && window.start_ms >= window.end_ms)
        {
            throw std::invalid_argument(
                "communication outage start must be before end");
        }
    }
}

bool FaultInjectingCommunication::hasFaults(
    const CommunicationChannelFaultConfig& config)
{
    return config.fixed_delay_ms != 0 ||
        config.drop_every_nth != 0 || config.outage.enabled;
}

bool FaultInjectingCommunication::isInOutage(
    const CommunicationChannelFaultConfig& config,
    core::TimestampMs now_ms)
{
    return config.outage.enabled &&
        now_ms >= config.outage.start_ms &&
        now_ms < config.outage.end_ms;
}

bool FaultInjectingCommunication::shouldDrop(
    const CommunicationChannelFaultConfig& config,
    std::uint64_t& observed_count)
{
    if (observed_count < std::numeric_limits<std::uint64_t>::max())
    {
        ++observed_count;
    }
    return config.drop_every_nth != 0 &&
        observed_count % config.drop_every_nth == 0;
}

bool FaultInjectingCommunication::addDelay(
    core::TimestampMs now_ms,
    core::TimestampMs delay_ms,
    core::TimestampMs& due_ms)
{
    if (delay_ms > std::numeric_limits<core::TimestampMs>::max() - now_ms)
    {
        return false;
    }
    due_ms = now_ms + delay_ms;
    return true;
}

void FaultInjectingCommunication::resetFaultState()
{
    has_now_ = false;
    now_ms_ = 0;
    state_observed_count_ = 0;
    avoidance_observed_count_ = 0;
    mission_observed_count_ = 0;
    delayed_states_.clear();
    delayed_avoidance_.clear();
    delayed_missions_.clear();
}

bool FaultInjectingCommunication::start(core::UavId local_uav_id)
{
    if (running_)
    {
        return false;
    }
    resetFaultState();
    running_ = wrapped_.start(local_uav_id);
    return running_;
}

void FaultInjectingCommunication::stop()
{
    wrapped_.stop();
    running_ = false;
    resetFaultState();
}

bool FaultInjectingCommunication::hasBusinessTime() const
{
    return has_now_;
}

core::TimestampMs FaultInjectingCommunication::nowMs() const
{
    return now_ms_;
}

void FaultInjectingCommunication::discardPendingInOutage()
{
    delayed_states_.erase(
        std::remove_if(delayed_states_.begin(), delayed_states_.end(),
            [this](const DelayedMessage<core::UavState>& item)
            { return isInOutage(config_.state_uplink, item.due_ms); }),
        delayed_states_.end());
    delayed_avoidance_.erase(
        std::remove_if(delayed_avoidance_.begin(), delayed_avoidance_.end(),
            [this](const DelayedMessage<core::AvoidanceCommand>& item)
            { return isInOutage(config_.avoidance_downlink, item.due_ms); }),
        delayed_avoidance_.end());
    delayed_missions_.erase(
        std::remove_if(delayed_missions_.begin(), delayed_missions_.end(),
            [this](const DelayedMessage<core::MissionCommand>& item)
            { return isInOutage(config_.mission_downlink, item.due_ms); }),
        delayed_missions_.end());
}

bool FaultInjectingCommunication::flushStates()
{
    bool success = true;
    while (!delayed_states_.empty() && delayed_states_.front().due_ms <= now_ms_)
    {
        const DelayedMessage<core::UavState> item = delayed_states_.front();
        delayed_states_.pop_front();
        if (!isInOutage(config_.state_uplink, item.due_ms) &&
            !isInOutage(config_.state_uplink, now_ms_))
        {
            success = wrapped_.publishState(item.message) && success;
        }
    }
    return success;
}

bool FaultInjectingCommunication::advanceTo(core::TimestampMs now_ms)
{
    if (!running_)
    {
        return false;
    }
    if (has_now_ && now_ms < now_ms_)
    {
        return false;
    }
    const bool had_time = has_now_;
    const core::TimestampMs previous_ms = now_ms_;
    has_now_ = true;
    now_ms_ = now_ms;
    discardPendingInOutage();

    const CommunicationChannelFaultConfig* configs[] = {
        &config_.avoidance_downlink, &config_.mission_downlink
    };
    for (int index = 0; index < 2; ++index)
    {
        const CommunicationChannelFaultConfig& channel = *configs[index];
        const bool crossed_window = channel.outage.enabled &&
            ((!had_time && now_ms_ >= channel.outage.start_ms) ||
             (had_time && previous_ms < channel.outage.end_ms &&
              now_ms_ >= channel.outage.start_ms));
        if (isInOutage(channel, now_ms_) ||
            (crossed_window && now_ms_ >= channel.outage.end_ms))
        {
            if (index == 0)
            {
                delayed_avoidance_.clear();
                core::AvoidanceCommand ignored;
                wrapped_.takeLatestAvoidanceCommand(ignored);
            }
            else
            {
                delayed_missions_.clear();
                core::MissionCommand ignored;
                wrapped_.takeLatestMissionCommand(now_ms_, ignored);
            }
        }
    }
    return flushStates();
}

bool FaultInjectingCommunication::publishState(const core::UavState& state)
{
    if (!hasFaults(config_.state_uplink)) return wrapped_.publishState(state);
    if (!running_ || !has_now_) return false;
    if (isInOutage(config_.state_uplink, now_ms_) ||
        shouldDrop(config_.state_uplink, state_observed_count_)) return true;

    core::TimestampMs due_ms = 0;
    if (!addDelay(now_ms_, config_.state_uplink.fixed_delay_ms, due_ms)) return true;
    if (config_.state_uplink.fixed_delay_ms == 0)
    {
        return wrapped_.publishState(state);
    }
    DelayedMessage<core::UavState> item;
    item.due_ms = due_ms;
    item.message = state;
    delayed_states_.push_back(item);
    return true;
}

std::vector<core::UavState> FaultInjectingCommunication::takeReceivedStates()
{ return wrapped_.takeReceivedStates(); }

bool FaultInjectingCommunication::publishCollisionAlert(
    const core::CollisionAlert& alert)
{ return wrapped_.publishCollisionAlert(alert); }

std::vector<core::CollisionAlert>
FaultInjectingCommunication::takeReceivedCollisionAlerts()
{ return wrapped_.takeReceivedCollisionAlerts(); }

bool FaultInjectingCommunication::publishMissionCommand(
    const core::MissionCommand& command)
{ return wrapped_.publishMissionCommand(command); }

bool FaultInjectingCommunication::takeLatestMissionCommand(
    core::TimestampMs now_ms, core::MissionCommand& output_command)
{
    if (!hasFaults(config_.mission_downlink))
        return wrapped_.takeLatestMissionCommand(now_ms, output_command);
    if (!running_ || !has_now_ || now_ms != now_ms_) return false;
    if (isInOutage(config_.mission_downlink, now_ms_))
    {
        core::MissionCommand ignored;
        wrapped_.takeLatestMissionCommand(now_ms_, ignored);
        delayed_missions_.clear();
        return false;
    }

    core::MissionCommand received;
    if (wrapped_.takeLatestMissionCommand(now_ms_, received) &&
        !shouldDrop(config_.mission_downlink, mission_observed_count_))
    {
        core::TimestampMs due_ms = 0;
        if (addDelay(now_ms_, config_.mission_downlink.fixed_delay_ms, due_ms) &&
            !isInOutage(config_.mission_downlink, due_ms))
        {
            DelayedMessage<core::MissionCommand> item;
            item.due_ms = due_ms;
            item.message = received;
            delayed_missions_.push_back(item);
        }
    }

    bool found = false;
    core::MissionCommand latest;
    while (!delayed_missions_.empty() && delayed_missions_.front().due_ms <= now_ms_)
    {
        const core::MissionCommand candidate = delayed_missions_.front().message;
        delayed_missions_.pop_front();
        if (candidate.timestamp_ms <= now_ms_ && now_ms_ <= candidate.valid_until_ms &&
            (!found || candidate.sequence_number > latest.sequence_number))
        {
            latest = candidate;
            found = true;
        }
    }
    if (found) output_command = latest;
    return found;
}

bool FaultInjectingCommunication::publishSystemStatus(
    const core::SystemStatus& status)
{ return wrapped_.publishSystemStatus(status); }

std::vector<core::SystemStatus>
FaultInjectingCommunication::takeReceivedSystemStatuses()
{ return wrapped_.takeReceivedSystemStatuses(); }

bool FaultInjectingCommunication::publishAvoidanceCommand(
    const core::AvoidanceCommand& command)
{ return wrapped_.publishAvoidanceCommand(command); }

bool FaultInjectingCommunication::takeLatestAvoidanceCommand(
    core::AvoidanceCommand& output_command)
{
    if (!hasFaults(config_.avoidance_downlink))
        return wrapped_.takeLatestAvoidanceCommand(output_command);
    if (!running_ || !has_now_) return false;
    if (isInOutage(config_.avoidance_downlink, now_ms_))
    {
        core::AvoidanceCommand ignored;
        wrapped_.takeLatestAvoidanceCommand(ignored);
        delayed_avoidance_.clear();
        return false;
    }

    core::AvoidanceCommand received;
    if (wrapped_.takeLatestAvoidanceCommand(received) &&
        !shouldDrop(config_.avoidance_downlink, avoidance_observed_count_))
    {
        core::TimestampMs due_ms = 0;
        if (addDelay(now_ms_, config_.avoidance_downlink.fixed_delay_ms, due_ms) &&
            !isInOutage(config_.avoidance_downlink, due_ms))
        {
            DelayedMessage<core::AvoidanceCommand> item;
            item.due_ms = due_ms;
            item.message = received;
            delayed_avoidance_.push_back(item);
        }
    }

    bool found = false;
    core::AvoidanceCommand latest;
    while (!delayed_avoidance_.empty() && delayed_avoidance_.front().due_ms <= now_ms_)
    {
        const core::AvoidanceCommand candidate = delayed_avoidance_.front().message;
        delayed_avoidance_.pop_front();
        if (!found || candidate.timestamp_ms > latest.timestamp_ms)
        {
            latest = candidate;
            found = true;
        }
    }
    if (found) output_command = latest;
    return found;
}

} // namespace simulation
} // namespace multi_uav
