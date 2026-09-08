#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/formation/FormationAvoidanceCoordinator.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
namespace avoidance = multi_uav::avoidance;
namespace core = multi_uav::core;
namespace detection = multi_uav::detection;
namespace formation = multi_uav::formation;

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

class RecordingPlanner final : public avoidance::IAvoidancePlanner {
public:
    core::AvoidanceCommand plan(
            const avoidance::AvoidancePlanningContext& context) override {
        ++calls;
        last_preferred = context.preferred_velocity;
        core::AvoidanceCommand command;
        command.uav_id = invalid_identity ? context.self_state.uav_id+1
                                          : context.self_state.uav_id;
        command.timestamp_ms = context.now_ms;
        command.active = intervene;
        command.desired_velocity = intervene ? override_velocity
                                             : context.preferred_velocity;
        return command;
    }
    const char* name() const override { return "recording"; }
    unsigned calls = 0;
    bool intervene = false;
    bool invalid_identity = false;
    core::Velocity3D override_velocity;
    core::Velocity3D last_preferred;
};

formation::FormationControlResult tracking(double error = 1.0) {
    formation::FormationControlResult result;
    result.status = formation::FormationTrackingStatus::TRACKING;
    result.error_m = error;
    result.preferred_velocity.east_mps = 1.25;
    result.preferred_velocity.north_mps = -0.5;
    result.preferred_velocity.up_mps = 0.1;
    return result;
}

detection::ConflictDetectionReport report(core::TimestampMs now) {
    detection::ConflictDetectionReport value;
    value.evaluation_timestamp_ms = now;
    value.has_aligned_self_state = true;
    value.self_state_status = detection::StateReadStatus::Fresh;
    value.aligned_self_state.uav_id = 61002;
    value.aligned_self_state.timestamp_ms = now;
    return value;
}
}

int main() {
    try {
        RecordingPlanner planner;
        avoidance::AvoidanceService service(planner);
        formation::FormationAvoidanceCoordinator coordinator;

        auto unavailable = tracking();
        unavailable.status = formation::FormationTrackingStatus::LEADER_UNAVAILABLE;
        auto result = coordinator.step(unavailable,report(1000),service,1000);
        check(result.status == formation::FormationAvoidanceStatus::FORMATION_UNAVAILABLE
            && result.mode == formation::FormationAvoidanceMode::HOLDING
            && !result.has_command && planner.calls == 0,
            "unavailable formation must HOLD without stale command");

        result = coordinator.step(tracking(0.2),report(1100),service,1100);
        check(result.status == formation::FormationAvoidanceStatus::READY
            && result.mode == formation::FormationAvoidanceMode::STABLE
            && result.has_command && !result.avoidance_intervention,
            "stable formation result");
        check(planner.last_preferred.east_mps == 1.25
            && planner.last_preferred.north_mps == -0.5
            && planner.last_preferred.up_mps == 0.1,
            "formation preferred velocity was not passed unchanged to avoidance");

        planner.intervene = true;
        planner.override_velocity.north_mps = 2.0;
        result = coordinator.step(tracking(0.3),report(1200),service,1200);
        check(result.mode == formation::FormationAvoidanceMode::AVOIDING
            && result.command.active && result.command.desired_velocity.north_mps == 2.0
            && result.recovery_pending,
            "avoidance command must override formation preference");

        planner.intervene = false;
        result = coordinator.step(tracking(1.5),report(1300),service,1300);
        check(result.mode == formation::FormationAvoidanceMode::RECOVERING
            && result.recovery_pending,
            "cleared conflict with large error must recover");
        result = coordinator.step(tracking(0.4),report(1400),service,1400);
        check(result.mode == formation::FormationAvoidanceMode::RECOVERING
            && !result.recovery_confirmed,
            "recovery must wait for dwell");

        auto missing = report(2000);
        missing.has_aligned_self_state = false;
        result = coordinator.step(tracking(0.2),missing,service,2000);
        check(result.mode == formation::FormationAvoidanceMode::HOLDING
            && result.recovery_pending && !result.has_command,
            "missing detection data must HOLD and preserve pending recovery");
        result = coordinator.step(tracking(0.2),report(2100),service,2100);
        result = coordinator.step(tracking(0.2),report(4099),service,4099);
        check(!result.recovery_confirmed && result.recovery_count == 0,
            "missing data must reset the stable dwell");
        result = coordinator.step(tracking(0.2),report(4100),service,4100);
        check(result.recovery_confirmed && !result.recovery_pending
            && result.recovery_count == 1
            && result.last_recovery_ms == 2900,
            "stable dwell must confirm exactly one recovery");
        result = coordinator.step(tracking(0.2),report(4200),service,4200);
        check(!result.recovery_confirmed && result.recovery_count == 1,
            "stable ticks must not double count recovery");

        planner.invalid_identity = true;
        result = coordinator.step(tracking(),report(4300),service,4300);
        check(result.status == formation::FormationAvoidanceStatus::INVALID_COMMAND
            && !result.has_command && result.mode == formation::FormationAvoidanceMode::HOLDING,
            "invalid planner output must be suppressed");
        planner.invalid_identity = false;

        result = coordinator.step(tracking(),report(4200),service,4200);
        check(result.status == formation::FormationAvoidanceStatus::CLOCK_ROLLBACK
            && !result.has_command && result.recovery_count == 1,
            "clock rollback must HOLD without fabricating a command");

        bool rejected = false;
        try {
            formation::FormationAvoidanceConfig invalid;
            invalid.recovery_dwell_ms = 0;
            formation::FormationAvoidanceCoordinator bad(invalid);
        } catch (const std::invalid_argument&) { rejected = true; }
        check(rejected,"invalid fusion configuration accepted");

        std::cout << "Formation/avoidance coordinator contracts passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "[FAIL] " << error.what() << '\n';
        return 1;
    }
}
