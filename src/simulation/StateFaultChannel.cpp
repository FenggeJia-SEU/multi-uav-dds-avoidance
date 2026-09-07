#include "multi_uav/simulation/StateFaultChannel.hpp"
#include <stdexcept>
#include <utility>

namespace multi_uav { namespace simulation {
bool validStateFault(const std::string& p) {
    return p == "none" || p == "state-delay" || p == "state-loss" || p == "state-outage";
}
StateFaultChannel::StateFaultChannel(communication::ICommunication& wrapped, std::string profile, core::UavId id)
    : wrapped_(wrapped), profile_(std::move(profile)), id_(id) {
    if (!validStateFault(profile_)) throw std::invalid_argument("invalid simulation state fault");
}
bool StateFaultChannel::active() const {
    return id_ == 64002 && started_ && now_ >= epoch_ && now_-epoch_ >= 4000 && now_-epoch_ < 7000;
}
bool StateFaultChannel::advanceTo(core::TimestampMs now) {
    if (clock_set_ && now < now_) return false;
    now_ = now; clock_set_ = true;
    // Recovery resumes current samples; never release old queued states after
    // a newer recovery sample and never rewrite source timestamps.
    if (!active()) delayed_.clear();
    while (!delayed_.empty() && now_ >= delayed_.front().timestamp_ms
           && now_-delayed_.front().timestamp_ms >= 500) {
        if (!wrapped_.publishState(delayed_.front())) return false;
        delayed_.pop_front();
    }
    return true;
}
bool StateFaultChannel::publishState(const core::UavState& state) {
    if (!clock_set_ || state.uav_id != id_ || state.timestamp_ms != now_) return false;
    if (!active() || profile_ == "none") return wrapped_.publishState(state);
    if (profile_ == "state-outage") return true;
    if (profile_ == "state-loss") return ++ordinal_ % 2 == 0 || wrapped_.publishState(state);
    // At the fixed 100 ms simulation cadence this holds at most five samples.
    // Bound it explicitly as well so invalid caller cadence fails visibly.
    if (delayed_.size() >= 32) return false;
    delayed_.push_back(state);
    return true;
}
bool StateFaultChannel::takeLatestMissionCommand(core::TimestampMs now, core::MissionCommand& value) {
    if (!wrapped_.takeLatestMissionCommand(now, value)) return false;
    if (!started_ && value.command_type == core::MissionCommandType::START) {
        started_ = true; epoch_ = value.mission_id;
    }
    return true;
}
}}
