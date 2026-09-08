#pragma once

#include <cstdint>
#include <deque>

#include "multi_uav/communication/ICommunication.hpp"

namespace multi_uav
{
namespace simulation
{

struct CommunicationOutageWindow
{
    bool enabled = false;
    core::TimestampMs start_ms = 0;
    core::TimestampMs end_ms = 0;
};

struct CommunicationChannelFaultConfig
{
    core::TimestampMs fixed_delay_ms = 0;
    // Zero disables dropping. N drops messages N, 2N, 3N, ... .
    std::uint64_t drop_every_nth = 0;
    // A half-open business-time interval: [start_ms, end_ms).
    CommunicationOutageWindow outage;
};

struct FaultInjectingCommunicationConfig
{
    CommunicationChannelFaultConfig state_uplink;
    CommunicationChannelFaultConfig avoidance_downlink;
    CommunicationChannelFaultConfig mission_downlink;
};

/**
 * @brief Deterministic, simulation-only ICommunication decorator.
 *
 * Call advanceTo(now_ms) before communication operations for a business-time
 * cycle, then publish commands and call SimulationUavNode::tick(now_ms).
 * Equal times are allowed; decreasing time is rejected. When all faults are
 * disabled, calls are delegated directly and advanceTo is optional. Injected
 * network loss is reported as a successful write because the local writer
 * accepted the sample; no remote delivery occurs.
 */
class FaultInjectingCommunication final : public communication::ICommunication
{
public:
    FaultInjectingCommunication(
        communication::ICommunication& wrapped,
        const FaultInjectingCommunicationConfig& config =
            FaultInjectingCommunicationConfig());

    FaultInjectingCommunication(const FaultInjectingCommunication&) = delete;
    FaultInjectingCommunication& operator=(
        const FaultInjectingCommunication&) = delete;

    bool advanceTo(core::TimestampMs now_ms);
    bool hasBusinessTime() const;
    core::TimestampMs nowMs() const;
    bool start(core::UavId local_uav_id) override;
    void stop() override;
    // Formation is passed through; the existing fault knobs cover their named channels only.
    bool publishFormationCommand(const core::FormationCommand& c) override {
        return running_ && wrapped_.publishFormationCommand(c);
    }
    bool takeLatestFormationCommand(core::UavId leader, core::TimestampMs now,
                                    core::FormationCommand& out) override {
        return running_ && wrapped_.takeLatestFormationCommand(leader,now,out);
    }
    bool publishState(const core::UavState& state) override;
    std::vector<core::UavState> takeReceivedStates() override;
    bool publishCollisionAlert(const core::CollisionAlert& alert) override;
    std::vector<core::CollisionAlert>
        takeReceivedCollisionAlerts() override;
    bool publishMissionCommand(const core::MissionCommand& command) override;
    bool takeLatestMissionCommand(
        core::TimestampMs now_ms,
        core::MissionCommand& output_command) override;
    bool publishSystemStatus(const core::SystemStatus& status) override;
    std::vector<core::SystemStatus>
        takeReceivedSystemStatuses() override;
    bool publishAvoidanceCommand(
        const core::AvoidanceCommand& command) override;
    bool takeLatestAvoidanceCommand(
        core::AvoidanceCommand& output_command) override;

private:
    template <typename Message>
    struct DelayedMessage
    {
        core::TimestampMs due_ms = 0;
        Message message;
    };

    static bool hasFaults(const CommunicationChannelFaultConfig& config);
    static bool isInOutage(
        const CommunicationChannelFaultConfig& config,
        core::TimestampMs now_ms);
    static bool shouldDrop(
        const CommunicationChannelFaultConfig& config,
        std::uint64_t& observed_count);
    static bool addDelay(
        core::TimestampMs now_ms,
        core::TimestampMs delay_ms,
        core::TimestampMs& due_ms);
    void resetFaultState();
    void discardPendingInOutage();
    bool flushStates();

    communication::ICommunication& wrapped_;
    FaultInjectingCommunicationConfig config_;
    bool running_ = false;
    bool has_now_ = false;
    core::TimestampMs now_ms_ = 0;
    std::uint64_t state_observed_count_ = 0;
    std::uint64_t avoidance_observed_count_ = 0;
    std::uint64_t mission_observed_count_ = 0;
    std::deque<DelayedMessage<core::UavState> > delayed_states_;
    std::deque<DelayedMessage<core::AvoidanceCommand> > delayed_avoidance_;
    std::deque<DelayedMessage<core::MissionCommand> > delayed_missions_;
};

} // namespace simulation
} // namespace multi_uav
