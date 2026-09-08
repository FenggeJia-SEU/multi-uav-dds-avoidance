#pragma once
#include "multi_uav/formation/FormationController.hpp"
#include "multi_uav/communication/ICommunication.hpp"

namespace multi_uav { namespace formation {
// Owns the UAV_STATE receive drain for this dedicated follower endpoint.
// Shared application composition should feed FormationController directly instead.
class FormationFollower {
public:
    FormationFollower(communication::ICommunication& communication, const FormationControllerConfig& config);
    FormationControlResult tick(const core::UavState& self, core::TimestampMs now);
    void reset(); // Call alongside transport stop/start, never on a normal pause.
private:
    communication::ICommunication& communication_;
    FormationControllerConfig config_;
    FormationController controller_;
    core::UavState leader_;
    bool has_leader_ = false;
    bool has_now_ = false;
    core::TimestampMs last_now_ = 0;
};
}} // namespace multi_uav::formation
