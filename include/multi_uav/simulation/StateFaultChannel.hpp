#pragma once
#include "multi_uav/communication/ICommunication.hpp"
#include <deque>
#include <string>

namespace multi_uav { namespace simulation {
// Simulation-only application fault, before the UAV_STATE DDS Writer. It does
// not change DDS QoS, claim transport loss, or own the wrapped participant.
bool validStateFault(const std::string& profile);
class StateFaultChannel final : public communication::ICommunication {
public:
    StateFaultChannel(communication::ICommunication& wrapped, std::string profile, core::UavId id);
    bool advanceTo(core::TimestampMs now);
    bool start(core::UavId id) override { return wrapped_.start(id); }
    void stop() override { wrapped_.stop(); }
    bool publishState(const core::UavState& state) override;
    std::vector<core::UavState> takeReceivedStates() override { return wrapped_.takeReceivedStates(); }
    bool publishCollisionAlert(const core::CollisionAlert& value) override { return wrapped_.publishCollisionAlert(value); }
    std::vector<core::CollisionAlert> takeReceivedCollisionAlerts() override { return wrapped_.takeReceivedCollisionAlerts(); }
    bool publishMissionCommand(const core::MissionCommand& value) override { return wrapped_.publishMissionCommand(value); }
    bool takeLatestMissionCommand(core::TimestampMs now, core::MissionCommand& value) override;
    bool publishSystemStatus(const core::SystemStatus& value) override { return wrapped_.publishSystemStatus(value); }
    std::vector<core::SystemStatus> takeReceivedSystemStatuses() override { return wrapped_.takeReceivedSystemStatuses(); }
    bool publishAvoidanceCommand(const core::AvoidanceCommand& value) override { return wrapped_.publishAvoidanceCommand(value); }
    bool takeLatestAvoidanceCommand(core::AvoidanceCommand& value) override { return wrapped_.takeLatestAvoidanceCommand(value); }
private:
    bool active() const;
    communication::ICommunication& wrapped_;
    std::string profile_;
    core::UavId id_;
    core::TimestampMs now_ = 0, epoch_ = 0;
    bool clock_set_ = false, started_ = false;
    unsigned ordinal_ = 0;
    std::deque<core::UavState> delayed_;
};
}}
