#pragma once
#include <deque>
#include "multi_uav/core/FormationCommand.hpp"

namespace multi_uav { namespace communication {
// Caller owns synchronization. A receiver binds one leader until stop/start.
// Keep a bounded ingress queue; validate business time before advancing dedup state.
class FormationCommandInbox {
public:
    void reset() { pending_.clear(); leader_ = 0; sequence_ = 0; timestamp_ = 0; }
    void enqueue(const core::FormationCommand& command, core::UavId local) {
        if (command.target_uav_id != local || !core::validFormationCommand(command)
            || (leader_ != 0 && command.leader_uav_id != leader_)) return;
        if (pending_.size() == 64) pending_.pop_front();
        pending_.push_back(command);
    }
    bool take(core::UavId expected_leader, core::TimestampMs now, core::FormationCommand& output) {
        if (expected_leader == 0 || (leader_ != 0 && leader_ != expected_leader)) return false;
        leader_ = expected_leader;
        bool found = false;
        for (const auto& c : pending_) {
            if (c.leader_uav_id != leader_ || !core::freshFormationCommand(c, now)
                || c.sequence_number <= sequence_ || c.timestamp_ms < timestamp_) continue;
            output = c; sequence_ = c.sequence_number; timestamp_ = c.timestamp_ms; found = true;
        }
        pending_.clear();
        return found;
    }
private:
    std::deque<core::FormationCommand> pending_;
    core::UavId leader_ = 0;
    std::uint64_t sequence_ = 0;
    core::TimestampMs timestamp_ = 0;
};
}} // namespace multi_uav::communication
