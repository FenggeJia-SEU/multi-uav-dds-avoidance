#pragma once
#include <deque>
#include "multi_uav/core/FormationCommand.hpp"

namespace multi_uav { namespace communication {
// Caller owns synchronization. A receiver binds one leader until stop/start.
// Keep a bounded ingress queue; validate business time before advancing dedup state.
class FormationCommandInbox {
public:
    void reset() { pending_.clear(); target_ = 0; leader_ = 0; sequence_ = 0; timestamp_ = 0; }
    void enqueue(const core::FormationCommand& command) {
        if (!core::validFormationCommand(command)) return;
        if (pending_.size() == 64) pending_.pop_front();
        pending_.push_back(command);
    }
    void enqueue(const core::FormationCommand& command, core::UavId local) {
        if (command.target_uav_id == local) enqueue(command);
    }
    bool take(core::UavId expected_leader, core::TimestampMs now, core::FormationCommand& output) {
        if (target_ == 0 && !pending_.empty()) target_ = pending_.front().target_uav_id;
        return takeFor(target_, expected_leader, now, output);
    }
    bool takeFor(core::UavId expected_target, core::UavId expected_leader,
                 core::TimestampMs now, core::FormationCommand& output) {
        if (expected_target == 0 || expected_leader == 0
            || (target_ != 0 && target_ != expected_target)
            || (leader_ != 0 && leader_ != expected_leader)) return false;
        target_ = expected_target;
        leader_ = expected_leader;
        bool found = false;
        for (const auto& c : pending_) {
            if (c.target_uav_id != target_ || c.leader_uav_id != leader_
                || !core::freshFormationCommand(c, now)
                || c.sequence_number <= sequence_ || c.timestamp_ms < timestamp_) continue;
            output = c; sequence_ = c.sequence_number; timestamp_ = c.timestamp_ms; found = true;
        }
        pending_.clear();
        return found;
    }
private:
    std::deque<core::FormationCommand> pending_;
    core::UavId target_ = 0;
    core::UavId leader_ = 0;
    std::uint64_t sequence_ = 0;
    core::TimestampMs timestamp_ = 0;
};
}} // namespace multi_uav::communication
