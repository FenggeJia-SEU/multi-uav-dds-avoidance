#include "multi_uav/formation/FormationFollower.hpp"
#include "multi_uav/detection/UavStateValidation.hpp"
namespace multi_uav { namespace formation {
FormationFollower::FormationFollower(communication::ICommunication& c, const FormationControllerConfig& config)
    : communication_(c), config_(config), controller_(config) {}
void FormationFollower::reset() {
    controller_.reset(); has_leader_ = false; has_now_ = false; last_now_ = 0;
}
FormationControlResult FormationFollower::tick(const core::UavState& self, core::TimestampMs now) {
    // Rollback invalidates the held lease and cached leader; require a new command after recovery.
    if (has_now_ && now < last_now_) {
        has_leader_ = false;
        return controller_.update(self,nullptr,now);
    }
    has_now_ = true; last_now_ = now;
    core::FormationCommand command;
    if (communication_.takeLatestFormationCommand(config_.leader_id,now,command))
        controller_.acceptCommand(command,now);
    for (const auto& state : communication_.takeReceivedStates()) {
        if (state.uav_id == config_.leader_id && state.timestamp_ms <= now
            && now-state.timestamp_ms <= config_.max_state_age_ms && detection::hasFiniteKinematics(state)
            && (!has_leader_ || state.timestamp_ms > leader_.timestamp_ms)) {
            leader_ = state; has_leader_ = true;
        }
    }
    return controller_.update(self,has_leader_ ? &leader_ : nullptr,now);
}
}} // namespace multi_uav::formation
