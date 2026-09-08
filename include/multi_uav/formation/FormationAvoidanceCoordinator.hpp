#pragma once

#include "multi_uav/formation/FormationController.hpp"

namespace multi_uav {
namespace avoidance { class AvoidanceService; }
namespace detection { struct ConflictDetectionReport; }
namespace formation {

enum class FormationAvoidanceStatus {
    WAITING,
    FORMATION_UNAVAILABLE,
    PLANNING_UNAVAILABLE,
    INVALID_COMMAND,
    CLOCK_ROLLBACK,
    READY
};

enum class FormationAvoidanceMode {
    HOLDING,
    TRACKING,
    AVOIDING,
    RECOVERING,
    STABLE
};

struct FormationAvoidanceConfig {
    double intervention_threshold_mps = 0.2;
    double recovery_error_tolerance_m = 0.5;
    core::TimestampMs recovery_dwell_ms = 2000;
};

struct FormationAvoidanceResult {
    FormationAvoidanceStatus status = FormationAvoidanceStatus::WAITING;
    FormationAvoidanceMode mode = FormationAvoidanceMode::HOLDING;
    core::AvoidanceCommand command;
    bool has_command = false;
    bool avoidance_intervention = false;
    bool recovery_pending = false;
    bool recovery_confirmed = false;
    unsigned recovery_count = 0;
    core::TimestampMs last_recovery_ms = 0;
};

// Transport-neutral fusion boundary. Formation produces the preferred velocity;
// the existing avoidance service remains the only producer of executable speed.
// When either input is unavailable, no command is returned and the caller must
// let its existing command watchdog HOLD the vehicle.
class FormationAvoidanceCoordinator {
public:
    explicit FormationAvoidanceCoordinator(
        const FormationAvoidanceConfig& config = FormationAvoidanceConfig());

    FormationAvoidanceResult step(
        const FormationControlResult& formation_result,
        const detection::ConflictDetectionReport& detection_report,
        avoidance::AvoidanceService& avoidance_service,
        core::TimestampMs now_ms);

    void reset();

private:
    FormationAvoidanceResult unavailable(
        FormationAvoidanceStatus status,
        core::TimestampMs now_ms);

    FormationAvoidanceConfig config_;
    bool has_time_ = false;
    core::TimestampMs last_now_ms_ = 0;
    bool recovery_pending_ = false;
    bool dwelling_ = false;
    core::TimestampMs intervention_started_ms_ = 0;
    core::TimestampMs stable_started_ms_ = 0;
    core::TimestampMs last_recovery_ms_ = 0;
    unsigned recovery_count_ = 0;
};

const char* formationAvoidanceModeName(FormationAvoidanceMode mode);

} // namespace formation
} // namespace multi_uav
