#include "multi_uav/formation/FormationController.hpp"
#include "multi_uav/detection/UavStateValidation.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace multi_uav { namespace formation {
namespace {
double norm(double x, double y, double z) { return std::hypot(std::hypot(x,y),z); }
core::Position3D projected(const core::UavState& s, core::TimestampMs now) {
    const double dt = (now-s.timestamp_ms)/1000.0;
    core::Position3D p;
    p.east_m = s.position.east_m+s.velocity.east_mps*dt;
    p.north_m = s.position.north_m+s.velocity.north_mps*dt;
    p.up_m = s.position.up_m+s.velocity.up_mps*dt;
    return p;
}
bool fresh(const core::UavState& s, core::UavId id, core::TimestampMs now, core::TimestampMs age) {
    return s.uav_id == id && s.timestamp_ms <= now && now-s.timestamp_ms <= age
        && detection::hasFiniteKinematics(s);
}
}
core::Position3D formationOffset(FormationShape shape, unsigned index, double spacing) {
    if (!std::isfinite(spacing) || spacing < 0.5 || spacing > 100 || index >= 32)
        throw std::invalid_argument("invalid formation spacing or follower index");
    core::Position3D p;
    const double row = static_cast<double>(index/2+1);
    switch (shape) {
    case FormationShape::TRIANGLE:
        p.east_m = -row*spacing; p.north_m = (index%2 == 0 ? 1 : -1)*row*spacing; break;
    case FormationShape::LINE:
        p.north_m = (index%2 == 0 ? 1 : -1)*row*spacing; break;
    case FormationShape::COLUMN: p.east_m = -(index+1.0)*spacing; break;
    default: throw std::invalid_argument("unknown formation shape");
    }
    return p;
}
FormationController::FormationController(const FormationControllerConfig& config) : config_(config) {
    if (!config.follower_id || !config.leader_id || config.follower_id == config.leader_id
        || !std::isfinite(config.position_gain) || config.position_gain <= 0 || config.position_gain > 100
        || !std::isfinite(config.max_speed_mps) || config.max_speed_mps <= 0 || config.max_speed_mps > 100
        || config.max_state_age_ms == 0 || config.max_state_age_ms > 1000)
        throw std::invalid_argument("invalid formation controller configuration");
}
void FormationController::reset() {
    command_ = core::FormationCommand(); has_command_ = false; has_time_ = false;
    last_now_ = 0; last_sequence_ = 0; last_timestamp_ = 0;
}
bool FormationController::advanceClock(core::TimestampMs now) {
    if (has_time_ && now < last_now_) { has_command_ = false; return false; }
    has_time_ = true; last_now_ = now; return true;
}
bool FormationController::acceptCommand(const core::FormationCommand& c, core::TimestampMs now) {
    if (!advanceClock(now) || c.target_uav_id != config_.follower_id || c.leader_uav_id != config_.leader_id
        || !core::freshFormationCommand(c,now) || c.sequence_number <= last_sequence_
        || c.timestamp_ms < last_timestamp_) return false;
    command_ = c; has_command_ = true; last_sequence_ = c.sequence_number; last_timestamp_ = c.timestamp_ms;
    return true;
}
FormationControlResult FormationController::update(const core::UavState& self,
        const core::UavState* leader, core::TimestampMs now) {
    FormationControlResult r;
    if (!advanceClock(now)) { r.status = FormationTrackingStatus::CLOCK_ROLLBACK; return r; }
    if (!has_command_) return r;
    if (now >= command_.valid_until_ms) { r.status = FormationTrackingStatus::COMMAND_EXPIRED; return r; }
    if (!command_.active) { r.status = FormationTrackingStatus::DISABLED; return r; }
    if (!fresh(self,config_.follower_id,now,config_.max_state_age_ms)) {
        r.status = FormationTrackingStatus::INVALID_SELF; return r;
    }
    if (!leader || !fresh(*leader,config_.leader_id,now,config_.max_state_age_ms)) {
        r.status = FormationTrackingStatus::LEADER_UNAVAILABLE; return r;
    }
    // Align both measured states to the same time; extrapolation is capped by freshness above.
    const auto p = projected(self,now), l = projected(*leader,now);
    r.target.east_m = l.east_m+command_.offset.east_m;
    r.target.north_m = l.north_m+command_.offset.north_m;
    r.target.up_m = l.up_m+command_.offset.up_m;
    const double e = r.target.east_m-p.east_m, n = r.target.north_m-p.north_m, u = r.target.up_m-p.up_m;
    r.error_m = norm(e,n,u);
    auto& v = r.preferred_velocity;
    v.east_mps = leader->velocity.east_mps+config_.position_gain*e;
    v.north_mps = leader->velocity.north_mps+config_.position_gain*n;
    v.up_mps = leader->velocity.up_mps+config_.position_gain*u;
    const double speed = norm(v.east_mps,v.north_mps,v.up_mps);
    if (!std::isfinite(speed) || !std::isfinite(r.error_m)) {
        r = FormationControlResult(); r.status = FormationTrackingStatus::INVALID_RESULT; return r;
    }
    const double scale = std::max(1.0,speed/std::min(config_.max_speed_mps,command_.max_speed_mps));
    v.east_mps /= scale; v.north_mps /= scale; v.up_mps /= scale;
    r.status = FormationTrackingStatus::TRACKING;
    return r;
}
}} // namespace multi_uav::formation
