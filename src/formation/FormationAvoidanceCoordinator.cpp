#include "multi_uav/formation/FormationAvoidanceCoordinator.hpp"

#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"

#include <cmath>
#include <stdexcept>

namespace multi_uav { namespace formation {
namespace {
double velocityDistance(const core::Velocity3D& lhs, const core::Velocity3D& rhs) {
    const double east = lhs.east_mps-rhs.east_mps;
    const double north = lhs.north_mps-rhs.north_mps;
    const double up = lhs.up_mps-rhs.up_mps;
    return std::hypot(std::hypot(east,north),up);
}
bool finiteVelocity(const core::Velocity3D& velocity) {
    return std::isfinite(velocity.east_mps) && std::isfinite(velocity.north_mps)
        && std::isfinite(velocity.up_mps);
}
}

FormationAvoidanceCoordinator::FormationAvoidanceCoordinator(
        const FormationAvoidanceConfig& config) : config_(config) {
    if (!std::isfinite(config.intervention_threshold_mps)
        || config.intervention_threshold_mps < 0.0
        || config.intervention_threshold_mps > 100.0
        || !std::isfinite(config.recovery_error_tolerance_m)
        || config.recovery_error_tolerance_m < 0.0
        || config.recovery_error_tolerance_m > 1000.0
        || config.recovery_dwell_ms == 0
        || config.recovery_dwell_ms > 60000) {
        throw std::invalid_argument("invalid formation avoidance configuration");
    }
}

void FormationAvoidanceCoordinator::reset() {
    has_time_ = false;
    last_now_ms_ = 0;
    recovery_pending_ = false;
    dwelling_ = false;
    intervention_started_ms_ = 0;
    stable_started_ms_ = 0;
    last_recovery_ms_ = 0;
    recovery_count_ = 0;
}

FormationAvoidanceResult FormationAvoidanceCoordinator::unavailable(
        FormationAvoidanceStatus status, core::TimestampMs now_ms) {
    FormationAvoidanceResult result;
    result.status = status;
    result.mode = FormationAvoidanceMode::HOLDING;
    result.recovery_pending = recovery_pending_;
    result.recovery_count = recovery_count_;
    result.last_recovery_ms = last_recovery_ms_;
    dwelling_ = false;
    has_time_ = true;
    last_now_ms_ = now_ms;
    return result;
}

FormationAvoidanceResult FormationAvoidanceCoordinator::step(
        const FormationControlResult& formation_result,
        const detection::ConflictDetectionReport& detection_report,
        avoidance::AvoidanceService& avoidance_service,
        core::TimestampMs now_ms) {
    if (has_time_ && now_ms < last_now_ms_) {
        recovery_pending_ = false;
        dwelling_ = false;
        return unavailable(FormationAvoidanceStatus::CLOCK_ROLLBACK,now_ms);
    }
    if (!formation_result.tracking() || !finiteVelocity(formation_result.preferred_velocity)
        || !std::isfinite(formation_result.error_m)) {
        return unavailable(FormationAvoidanceStatus::FORMATION_UNAVAILABLE,now_ms);
    }
    if (!detection_report.has_aligned_self_state
        || detection_report.evaluation_timestamp_ms != now_ms) {
        return unavailable(FormationAvoidanceStatus::PLANNING_UNAVAILABLE,now_ms);
    }

    core::AvoidanceCommand command;
    if (avoidance_service.tryPlan(detection_report,
            formation_result.preferred_velocity,command)
            != avoidance::AvoidanceServicePlanStatus::Success) {
        return unavailable(FormationAvoidanceStatus::PLANNING_UNAVAILABLE,now_ms);
    }
    if (command.uav_id != detection_report.aligned_self_state.uav_id
        || command.timestamp_ms != detection_report.evaluation_timestamp_ms
        || !finiteVelocity(command.desired_velocity)) {
        return unavailable(FormationAvoidanceStatus::INVALID_COMMAND,now_ms);
    }

    FormationAvoidanceResult result;
    result.status = FormationAvoidanceStatus::READY;
    result.command = command;
    result.has_command = true;
    result.avoidance_intervention = command.active
        || velocityDistance(command.desired_velocity,
            formation_result.preferred_velocity) > config_.intervention_threshold_mps;

    if (result.avoidance_intervention) {
        intervention_started_ms_ = now_ms;
        recovery_pending_ = true;
        dwelling_ = false;
        result.mode = FormationAvoidanceMode::AVOIDING;
    } else if (recovery_pending_) {
        result.mode = FormationAvoidanceMode::RECOVERING;
        if (formation_result.error_m <= config_.recovery_error_tolerance_m) {
            if (!dwelling_) {
                dwelling_ = true;
                stable_started_ms_ = now_ms;
            }
            if (now_ms-stable_started_ms_ >= config_.recovery_dwell_ms) {
                recovery_pending_ = false;
                dwelling_ = false;
                last_recovery_ms_ = now_ms-intervention_started_ms_;
                ++recovery_count_;
                result.recovery_confirmed = true;
                result.mode = FormationAvoidanceMode::STABLE;
            }
        } else {
            dwelling_ = false;
        }
    } else {
        result.mode = formation_result.error_m <= config_.recovery_error_tolerance_m
            ? FormationAvoidanceMode::STABLE
            : FormationAvoidanceMode::TRACKING;
    }

    result.recovery_pending = recovery_pending_;
    result.recovery_count = recovery_count_;
    result.last_recovery_ms = last_recovery_ms_;
    has_time_ = true;
    last_now_ms_ = now_ms;
    return result;
}

const char* formationAvoidanceModeName(FormationAvoidanceMode mode) {
    switch (mode) {
    case FormationAvoidanceMode::HOLDING: return "HOLDING";
    case FormationAvoidanceMode::TRACKING: return "TRACKING";
    case FormationAvoidanceMode::AVOIDING: return "AVOIDING";
    case FormationAvoidanceMode::RECOVERING: return "RECOVERING";
    case FormationAvoidanceMode::STABLE: return "STABLE";
    }
    return "HOLDING";
}

}} // namespace multi_uav::formation
