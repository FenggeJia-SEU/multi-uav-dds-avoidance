#include "multi_uav/simulation/AlgorithmSimulation.hpp"
#include "multi_uav/simulation/FormationGuidance.hpp"
#include "multi_uav/simulation/StateFaultChannel.hpp"
#include "multi_uav/simulation/ScenarioFactory.hpp"
#include "multi_uav/simulation/SimulationUavNode.hpp"
#include "multi_uav/communication/IMonitoringEventSource.hpp"
#include "multi_uav/application/CollisionAlertApplication.hpp"
#include "multi_uav/application/CommunicationCollisionAlertSink.hpp"
#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/avoidance/ApfPlanner.hpp"
#include "multi_uav/avoidance/VelocityObstaclePlanner.hpp"
#include "multi_uav/avoidance/OrcaPlanner.hpp"
#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/avoidance/PredictionAssistedAvoidancePlanner.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/formation/FormationAvoidanceCoordinator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <locale>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace multi_uav { namespace simulation {
namespace {
constexpr double safetyDistance = 3.0;
constexpr double collisionDistance = 1.0;
constexpr double goalTolerance = 0.25;
constexpr core::TimestampMs stateFreshness = 300;

detection::UavStateCacheConfig stateCacheConfig() {
    // v140 cannot aggregate-initialize configs with default member initializers.
    detection::UavStateCacheConfig config;
    config.max_state_age_ms = stateFreshness;
    return config;
}

double distance(const core::Position3D& a, const core::Position3D& b) {
    const double e = a.east_m-b.east_m, n = a.north_m-b.north_m, u = a.up_m-b.up_m;
    return std::sqrt(e*e+n*n+u*u);
}
double speed(const core::Velocity3D& v) {
    return std::sqrt(v.east_mps*v.east_mps+v.north_mps*v.north_mps+v.up_mps*v.up_mps);
}
core::Velocity3D guidance(const core::UavState& state, const AlgorithmVehicle& vehicle) {
    core::Velocity3D v;
    const double d = distance(state.position, vehicle.goal);
    if (d <= goalTolerance) return v;
    const double gain = std::min(0.8, vehicle.cruise_speed_mps/d);
    v.east_mps = (vehicle.goal.east_m-state.position.east_m)*gain;
    v.north_mps = (vehicle.goal.north_m-state.position.north_m)*gain;
    v.up_mps = (vehicle.goal.up_m-state.position.up_m)*gain;
    return v;
}
class NoAvoidancePlanner final : public avoidance::IAvoidancePlanner {
public:
    core::AvoidanceCommand plan(const avoidance::AvoidancePlanningContext& c) override {
        core::AvoidanceCommand command;
        command.uav_id = c.self_state.uav_id;
        command.timestamp_ms = c.now_ms;
        command.desired_velocity = c.preferred_velocity;
        // inactive still executes desired_velocity, per the shared contract.
        return command;
    }
    const char* name() const override { return "NONE"; }
};
std::unique_ptr<avoidance::IAvoidancePlanner> makePlanner(const std::string& name) {
    if (name == "none") return std::unique_ptr<avoidance::IAvoidancePlanner>(new NoAvoidancePlanner());
    if (name == "apf") return std::unique_ptr<avoidance::IAvoidancePlanner>(new avoidance::ApfPlanner());
    if (name == "orca") return std::unique_ptr<avoidance::IAvoidancePlanner>(new avoidance::OrcaPlanner());
    if (name == "prediction-assisted-orca") {
        std::unique_ptr<avoidance::IAvoidancePlanner> baseline(
            new avoidance::OrcaPlanner());
        return std::unique_ptr<avoidance::IAvoidancePlanner>(
            new avoidance::PredictionAssistedAvoidancePlanner(
                std::move(baseline)));
    }
    if (name == "delay-aware-orca") return std::unique_ptr<avoidance::IAvoidancePlanner>(new avoidance::DelayAwareOrcaPlanner());
    if (name == "vo" || name == "rvo") {
        avoidance::VelocityObstacleConfig config;
        config.mode = name == "vo" ? avoidance::VelocityObstacleMode::VO : avoidance::VelocityObstacleMode::RVO;
        return std::unique_ptr<avoidance::IAvoidancePlanner>(new avoidance::VelocityObstaclePlanner(config));
    }
    throw std::invalid_argument("unknown algorithm planner");
}
detection::CpaConflictConfig detectionConfig() {
    detection::CpaConflictConfig c;
    c.horizontal_threshold_m = safetyDistance;
    c.vertical_threshold_m = 1.0;
    c.lookahead_time_s = 8.0;
    return c;
}
class ReportHolder final : public application::IDetectionReportSource {
public:
    detection::ConflictDetectionReport value;
    detection::ConflictDetectionReport detect() override { return value; }
};
void vectorJson(std::ostream& out, const core::Position3D& p) {
    out << "{\"east\":" << p.east_m << ",\"north\":" << p.north_m << ",\"up\":" << p.up_m << '}';
}
}

std::vector<AlgorithmVehicle> makeAlgorithmScenario(
    const AlgorithmSimulationConfig& config, core::TimestampMs initial_time) {
    if (!validStateFault(config.fault)) throw std::invalid_argument("invalid simulation fault profile");
    makePlanner(config.planner); // Validate the same allowlist at every entry.
    if (config.duration_ms < 1000 || config.duration_ms > 120000)
        throw std::invalid_argument("experiment duration must be in [1000, 120000] ms");
    if (isFormationScenario(config.scenario) &&
        config.planner == "prediction-assisted-orca")
        throw std::invalid_argument(
            "prediction-assisted ORCA is restricted to avoidance scenarios");
    std::vector<core::UavId> ids = {64001, 64002};
    if (config.scenario == "convergence") ids.push_back(64003);
    std::vector<AlgorithmVehicle> result;
    if (isFormationScenario(config.scenario)) {
        const auto start = formationReference(config.scenario, 0);
        const auto finish = formationReference(config.scenario, 35000);
        for (std::size_t i=0; i<3; ++i) {
            AlgorithmVehicle v;
            v.initial_state.uav_id = static_cast<core::UavId>(64001+i);
            v.initial_state.timestamp_ms = initial_time;
            v.initial_state.position = start.slots[i];
            v.goal = finish.slots[i]; v.cruise_speed_mps = 3.0;
            result.push_back(v);
        }
        if (config.scenario == "formation-recovery") {
            AlgorithmVehicle intruder;
            intruder.initial_state.uav_id = 64004;
            intruder.initial_state.timestamp_ms = initial_time;
            intruder.initial_state.position.east_m = -2.0;
            intruder.initial_state.position.north_m = -20.0;
            intruder.initial_state.position.up_m = 5.0;
            intruder.goal = intruder.initial_state.position;
            intruder.goal.north_m = 20.0;
            intruder.cruise_speed_mps = 1.25;
            result.push_back(intruder);
        }
        return result;
    }
    ScenarioType type;
    if (config.scenario == "head-on") type = ScenarioType::HeadOn;
    else if (config.scenario == "crossing") type = ScenarioType::Crossing;
    else if (config.scenario == "overtaking") type = ScenarioType::Overtaking;
    else if (config.scenario == "convergence") type = ScenarioType::ThreeUavConvergence;
    else throw std::invalid_argument("unknown algorithm scenario");
    ScenarioConfig c;
    c.initial_timestamp_ms = initial_time;
    c.center.up_m = 5.0;
    c.initial_distance_m = 12.0;
    c.speed_mps = type == ScenarioType::Overtaking ? 2.4 : 2.0;
    c.lead_speed_mps = 0.8;
    for (const auto& state : ScenarioFactory::create(type, ids, c)) {
        AlgorithmVehicle v;
        v.initial_state = state;
        if (type == ScenarioType::HeadOn) {
            // The physical demonstration corridor runs southwest to northeast.
            // Rotate the standard E-W factory scenario by +45 degrees without
            // changing its distances, speeds or planner comparison contract.
            const double inv_sqrt_two = 0.70710678118654752440;
            const double east = v.initial_state.position.east_m;
            const double north = v.initial_state.position.north_m;
            v.initial_state.position.east_m = (east - north) * inv_sqrt_two;
            v.initial_state.position.north_m = (east + north) * inv_sqrt_two;
            const double velocity_east = v.initial_state.velocity.east_mps;
            const double velocity_north = v.initial_state.velocity.north_mps;
            v.initial_state.velocity.east_mps =
                (velocity_east - velocity_north) * inv_sqrt_two;
            v.initial_state.velocity.north_mps =
                (velocity_east + velocity_north) * inv_sqrt_two;
        }
        v.goal = state.position;
        v.goal.east_m = -v.initial_state.position.east_m;
        v.goal.north_m = -v.initial_state.position.north_m;
        if (type == ScenarioType::Overtaking) {
            // Different endpoints; the collision baseline comes from catching
            // the moving lead UAV, not two vehicles sharing a destination.
            v.goal.east_m = state.uav_id == ids[0] ? 36.0 : 20.0;
            v.cruise_speed_mps = state.uav_id == ids[0] ? c.speed_mps : c.lead_speed_mps;
        }
        result.push_back(v);
    }
    return result;
}

struct AlgorithmSimulationController::Impl {
    communication::ICommunication& communication;
    AlgorithmSimulationConfig config;
    std::vector<AlgorithmVehicle> vehicles;
    detection::UavStateCache cache;
    detection::ConflictDetectionService detector;
    std::vector<std::unique_ptr<avoidance::IAvoidancePlanner>> planners;
    std::vector<std::unique_ptr<multi_uav::formation::FormationController>> formation_controllers;
    std::vector<std::unique_ptr<multi_uav::formation::FormationAvoidanceCoordinator>> formation_coordinators;
    std::vector<multi_uav::formation::FormationAvoidanceResult> formation_fusion_results;
    AlgorithmSimulationMetrics metrics;
    std::string phase = "WAITING";
    core::TimestampMs first_time = 0, last_time = 0, started = 0, ready_since = 0;
    core::TimestampMs last_status = 0, last_mission = 0;
    bool has_time = false, was_ready = false;
    std::uint64_t mission_sequence = 0, status_sequence = 0, formation_sequence = 0, rejected_states = 0;
    std::map<core::UavId, core::UavState> previous;
    std::set<std::pair<core::UavId, core::UavId>> collisions, violations;
    bool formation_enabled = false;
    core::TimestampMs formation_time = 0;
    FormationReference formation;
    FormationObserver formation_observer;

    Impl(communication::ICommunication& comm, const AlgorithmSimulationConfig& cfg)
        : communication(comm), config(cfg), vehicles(makeAlgorithmScenario(cfg, 0)),
          cache(stateCacheConfig()), detector(detectionConfig()) {
        formation_enabled = isFormationScenario(config.scenario);
        if (formation_enabled) {
            formation = formationReference(config.scenario, 0);
            formation_fusion_results.resize(3);
            for (std::size_t i=0; i<3; ++i) {
                formation_coordinators.emplace_back(
                    new multi_uav::formation::FormationAvoidanceCoordinator());
                if (i == 0) {
                    formation_controllers.emplace_back();
                } else {
                    multi_uav::formation::FormationControllerConfig controller_config;
                    controller_config.leader_id = 64001;
                    controller_config.follower_id = static_cast<core::UavId>(64001+i);
                    formation_controllers.emplace_back(
                        new multi_uav::formation::FormationController(controller_config));
                }
            }
        }
        for (std::size_t i=0; i<vehicles.size(); ++i) {
            planners.push_back(makePlanner(config.planner));
        }
    }
    bool terminal() const { return phase == "COMPLETED" || phase == "TIMED_OUT" || phase == "FAILED"; }
    bool mission(core::TimestampMs now, core::MissionCommandType type) {
        core::MissionCommand m;
        // Simulation mission ID also carries the shared experiment epoch.
        m.mission_id = started ? started : 1;
        m.sequence_number = ++mission_sequence;
        m.timestamp_ms = now;
        m.valid_until_ms = now+1000;
        m.command_type = type;
        // Broadcast only inside the restricted simulation domain.
        last_mission = now;
        return communication.publishMissionCommand(m);
    }
    bool step(core::TimestampMs now) {
        if (has_time && now <= last_time) return false;
        if (!has_time) { first_time = now; has_time = true; }
        last_time = now;
        const auto compute_start = std::chrono::steady_clock::now();
        if (auto* events = dynamic_cast<communication::IMonitoringEventSource*>(&communication)) {
            for (const auto& alert : events->takeObservedCollisionAlerts()) {
                const auto known = [&](core::UavId id) { return std::any_of(vehicles.begin(), vehicles.end(),
                    [&](const AlgorithmVehicle& v) { return v.initial_state.uav_id == id; }); };
                if (!terminal() && known(alert.self_id) && known(alert.peer_id)) ++metrics.alerts_observed;
            }
        }
        for (const auto& state : communication.takeReceivedStates()) {
            const bool expected = std::any_of(vehicles.begin(), vehicles.end(), [&](const AlgorithmVehicle& v) {
                return state.uav_id == v.initial_state.uav_id;
            });
            // Future data must not poison the cache's sequence baseline.
            if (!expected || state.timestamp_ms > now || now-state.timestamp_ms > stateFreshness) {
                ++rejected_states;
                continue;
            }
            const auto accepted = cache.update(state);
            if (accepted != detection::StateUpdateStatus::Inserted && accepted != detection::StateUpdateStatus::Updated) {
                ++rejected_states;
                continue;
            }
            if (!terminal()) {
                ++metrics.state_samples;
                auto it = previous.find(state.uav_id);
                if (phase == "RUNNING" && it != previous.end() && state.timestamp_ms-it->second.timestamp_ms <= stateFreshness)
                    metrics.path_length_m += distance(state.position, it->second.position);
            }
            previous[state.uav_id] = state;
        }
        std::vector<core::UavState> states;
        core::TimestampMs maximum_age = 0;
        for (const auto& v : vehicles) {
            core::UavState s;
            if (cache.readFresh(v.initial_state.uav_id, now, s) == detection::StateReadStatus::Fresh) {
                states.push_back(s);
                maximum_age = std::max(maximum_age, now-s.timestamp_ms);
            }
        }
        const bool ready = states.size() == vehicles.size();
        if (phase == "WAITING") {
            if (!ready) was_ready = false;
            else if (!was_ready) { ready_since = now; was_ready = true; }
            if (ready && now-ready_since >= 1000) { phase = "RUNNING"; started = now; }
            else if (now-first_time >= 15000) phase = "FAILED";
        }
        bool ok = true;
        if (phase == "RUNNING") {
            metrics.elapsed_ms = now-started;
            if (!ready) ++metrics.incomplete_state_ticks;
            else {
                if (formation_enabled) {
                    if (metrics.complete_state_ticks > 0) formation_time = std::min<core::TimestampMs>(35000, formation_time+100);
                    formation = formationReference(config.scenario, formation_time);
                    for (std::size_t i=0; i<3; ++i) vehicles[i].goal = formation.slots[i];
                }
                ++metrics.complete_state_ticks;
                metrics.reached_uavs = 0;
                for (std::size_t i=0; i<states.size(); ++i) {
                    if (distance(states[i].position, vehicles[i].goal) <= goalTolerance && speed(states[i].velocity) <= 0.1)
                        ++metrics.reached_uavs;
                    for (std::size_t j=i+1; j<states.size(); ++j) {
                        const double d = distance(states[i].position, states[j].position);
                        if (!metrics.has_separation || d < metrics.minimum_separation_m) metrics.minimum_separation_m = d;
                        metrics.has_separation = true;
                        const auto key = std::make_pair(states[i].uav_id, states[j].uav_id);
                        if (d < collisionDistance) collisions.insert(key);
                        if (d < safetyDistance) violations.insert(key);
                    }
                }
                metrics.collision_pairs = static_cast<unsigned>(collisions.size());
                metrics.safety_violation_pairs = static_cast<unsigned>(violations.size());
                if (metrics.reached_uavs == vehicles.size() && (!formation_enabled || formation_time >= 35000)) phase = "COMPLETED";
            }
            if (phase == "RUNNING" && metrics.elapsed_ms >= config.duration_ms) phase = "TIMED_OUT";
        }
        bool intervention = false;
        bool formation_control_ready = ready;
        if (phase == "RUNNING") {
            if (last_mission == 0 || now-last_mission >= (metrics.elapsed_ms < 2000 ? 100 : 1000))
                ok = mission(now, core::MissionCommandType::START) && ok;
            if (ready) {
                const std::uint64_t command_sequence = formation_enabled
                    ? ++formation_sequence : 0;
                for (std::size_t i=0; i<vehicles.size(); ++i) {
                    const auto report = detector.detectAll(cache, states[i].uav_id, now);
                    avoidance::AvoidanceService service(*planners[i]);
                    core::AvoidanceCommand command;
                    bool planned = false;
                    if (formation_enabled && i < 3) {
                        multi_uav::formation::FormationControlResult control;
                        if (i == 0) {
                            control.status = multi_uav::formation::FormationTrackingStatus::TRACKING;
                            control.target = formation.slots[0];
                            control.preferred_velocity = formationPreferredVelocity(
                                states[0],formation.slots[0],formation.velocities[0]);
                            control.error_m = distance(states[0].position,formation.slots[0]);
                        } else {
                            core::FormationCommand formation_command;
                            formation_command.target_uav_id = states[i].uav_id;
                            formation_command.leader_uav_id = states[0].uav_id;
                            formation_command.sequence_number = command_sequence;
                            formation_command.timestamp_ms = now;
                            formation_command.valid_until_ms = now+500;
                            formation_command.active = true;
                            formation_command.offset.east_m = formation.slots[i].east_m-formation.slots[0].east_m;
                            formation_command.offset.north_m = formation.slots[i].north_m-formation.slots[0].north_m;
                            formation_command.offset.up_m = formation.slots[i].up_m-formation.slots[0].up_m;
                            formation_command.max_speed_mps = 3.0;
                            const bool accepted = formation_controllers[i]->acceptCommand(
                                formation_command,now);
                            control = formation_controllers[i]->update(states[i],&states[0],now);
                            formation_control_ready = formation_control_ready && accepted;
                            if (control.tracking()) formation.slots[i] = control.target;
                        }
                        formation_fusion_results[i] = formation_coordinators[i]->step(
                            control,report,service,now);
                        planned = formation_fusion_results[i].has_command;
                        formation_control_ready = formation_control_ready && planned;
                        intervention = intervention
                            || formation_fusion_results[i].avoidance_intervention;
                        if (planned) command = formation_fusion_results[i].command;
                    } else {
                        const auto preferred = guidance(states[i],vehicles[i]);
                        planned = service.tryPlan(report,preferred,command)
                            == avoidance::AvoidanceServicePlanStatus::Success;
                        if (planned) {
                            avoidance::PredictionAssistedAvoidancePlanner*
                                predictive = dynamic_cast<
                                    avoidance::PredictionAssistedAvoidancePlanner*>(
                                        planners[i].get());
                            if (predictive) {
                                const auto& evidence = predictive->lastReport();
                                if (evidence.model_ready)
                                    ++metrics.prediction_model_ready_plans;
                                if (evidence.predicted_conflict)
                                    ++metrics.predicted_conflict_plans;
                                metrics.prediction_evaluated_peer_tracks +=
                                    evidence.evaluated_peer_tracks;
                                if (evidence.intervention) {
                                    ++metrics.prediction_interventions;
                                    if (!metrics.has_prediction_intervention) {
                                        metrics.has_prediction_intervention = true;
                                        metrics.first_prediction_intervention_ms =
                                            metrics.elapsed_ms;
                                    }
                                    metrics.maximum_prediction_lead_ms = std::max(
                                        metrics.maximum_prediction_lead_ms,
                                        evidence.earliest_conflict_offset_ms);
                                }
                            }
                        }
                    }
                    if (planned) {
                        const bool published = communication.publishAvoidanceCommand(command);
                        if (published) ++metrics.commands_published;
                        ok = published && ok;
                    }
                }
            } else if (formation_enabled) {
                for (std::size_t i=0; i<formation_coordinators.size(); ++i) {
                    multi_uav::formation::FormationControlResult unavailable_control;
                    detection::ConflictDetectionReport unavailable_report;
                    unavailable_report.evaluation_timestamp_ms = now;
                    avoidance::AvoidanceService service(*planners[i]);
                    formation_fusion_results[i] = formation_coordinators[i]->step(
                        unavailable_control,unavailable_report,service,now);
                }
            }
        } else if (terminal() && (last_mission == 0 || now-last_mission >= 100)) {
            ok = mission(now, core::MissionCommandType::PAUSE) && ok;
        }
        if (formation_enabled && (phase == "RUNNING" || (terminal() && metrics.elapsed_ms == now-started))) {
            if (ready) formation.anchor = states[0].position;
            formation_observer.observe(formation, states,
                ready && formation_control_ready, intervention, now);
        }
        if (phase == "RUNNING") {
            metrics.max_compute_time_ms = std::max(metrics.max_compute_time_ms,
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-compute_start).count());
        }
        if (last_status == 0 || now-last_status >= 1000) {
            core::SystemStatus s;
            s.reporter_id = algorithmControllerId;
            s.sequence_number = ++status_sequence;
            s.timestamp_ms = now;
            s.experiment_running = phase == "RUNNING";
            s.communication_healthy = ready;
            s.health_level = ready ? core::SystemHealthLevel::HEALTHY : core::SystemHealthLevel::DEGRADED;
            s.active_uav_count = static_cast<std::uint32_t>(states.size());
            s.stale_uav_count = static_cast<std::uint32_t>(vehicles.size()-states.size());
            s.dropped_state_count = rejected_states;
            s.max_state_age_ms = maximum_age;
            s.max_compute_time_ms = metrics.max_compute_time_ms;
            ok = communication.publishSystemStatus(s) && ok;
            last_status = now;
        }
        if (!ok) phase = "FAILED";
        return ok;
    }
};

AlgorithmSimulationController::AlgorithmSimulationController(communication::ICommunication& comm, const AlgorithmSimulationConfig& config)
    : impl_(new Impl(comm, config)) {}
AlgorithmSimulationController::~AlgorithmSimulationController() = default;
bool AlgorithmSimulationController::step(core::TimestampMs now) { return impl_->step(now); }
const AlgorithmSimulationMetrics& AlgorithmSimulationController::metrics() const { return impl_->metrics; }
const std::string& AlgorithmSimulationController::phase() const { return impl_->phase; }
std::string AlgorithmSimulationController::metadataJson(core::TimestampMs now) const {
    const auto& p = *impl_;
    const auto& m = p.metrics;
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(12)
        << "{\"protocol\":\"algorithm-simulation/1\",\"timestamp_ms\":" << now
        << ",\"scenario\":\"" << p.config.scenario << "\",\"planner\":\"" << p.config.planner
        << "\",\"config_id\":\"" << (p.formation_enabled ? "formation-fusion-v2:" : "pr3-v1:") << p.config.scenario << ':' << p.config.duration_ms
        << (p.config.fault == "none" ? "" : ":pr6-v1:"+p.config.fault)
        << "\",\"phase\":\"" << p.phase << "\",\"duration_ms\":" << p.config.duration_ms
        << ",\"step_ms\":100,\"safety_distance_m\":3,\"collision_distance_m\":1,\"goal_tolerance_m\":0.25"
        << ",\"metrics\":{\"elapsed_ms\":" << m.elapsed_ms
        << ",\"state_samples\":" << m.state_samples << ",\"complete_state_ticks\":" << m.complete_state_ticks
        << ",\"incomplete_state_ticks\":" << m.incomplete_state_ticks << ",\"commands_published\":" << m.commands_published
        << ",\"alerts_observed\":" << m.alerts_observed << ",\"reached_uavs\":" << m.reached_uavs
        << ",\"collision_pairs\":" << m.collision_pairs << ",\"safety_violation_pairs\":" << m.safety_violation_pairs
        << ",\"minimum_separation_m\":";
    if (m.has_separation) out << m.minimum_separation_m; else out << "null";
    out << ",\"path_length_m\":" << m.path_length_m << ",\"max_compute_time_ms\":" << m.max_compute_time_ms << "},\"vehicles\":[";
    for (std::size_t i=0; i<p.vehicles.size(); ++i) {
        if (i) out << ',';
        const auto& v = p.vehicles[i];
        out << "{\"uav_id\":" << v.initial_state.uav_id << ",\"start_enu_m\":";
        vectorJson(out, v.initial_state.position);
        out << ",\"goal_enu_m\":";
        vectorJson(out, v.goal);
        out << ",\"cruise_speed_mps\":" << v.cruise_speed_mps << '}';
    }
    out << ']';
    if (p.config.fault != "none") out << ",\"fault\":{\"version\":1,\"profile\":\"" << p.config.fault
        << "\",\"target_uav_id\":64002,\"start_ms\":4000,\"end_ms\":7000,\"scope\":\"PRE_DDS_STATE_WRITER\"}";
    if (p.config.planner == "prediction-assisted-orca") {
        out << ",\"prediction_assistance\":{\"version\":1"
            << ",\"source\":\"CPP_TRAJECTORY_WORLD_MODEL\""
            << ",\"baseline_planner\":\"ORCA\""
            << ",\"model_ready_plans\":" << m.prediction_model_ready_plans
            << ",\"evaluated_peer_tracks\":" << m.prediction_evaluated_peer_tracks
            << ",\"predicted_conflict_plans\":" << m.predicted_conflict_plans
            << ",\"interventions\":" << m.prediction_interventions
            << ",\"first_intervention_ms\":";
        if (m.has_prediction_intervention)
            out << m.first_prediction_intervention_ms;
        else
            out << "null";
        out << ",\"maximum_lead_time_ms\":" << m.maximum_prediction_lead_ms
            << '}';
    }
    if (p.formation_enabled) out << ",\"formation\":" << p.formation_observer.json(
        p.formation,p.formation_time,p.formation_fusion_results);
    out << '}';
    return out.str();
}
struct AlgorithmSimulationVehicle::Impl {
    StateFaultChannel communication;
    std::vector<AlgorithmVehicle> vehicles;
    core::UavId id;
    std::unique_ptr<SimulationUavNode> node;
    detection::UavStateCache cache;
    detection::ConflictDetectionService detector;
    ReportHolder report;
    application::CommunicationCollisionAlertSink sink;
    application::CollisionAlertApplication alerts;
    Impl(communication::ICommunication& comm, const AlgorithmSimulationConfig& config,
         core::UavId identity, core::TimestampMs now)
        : communication(comm, config.fault, identity), vehicles(makeAlgorithmScenario(config, now)), id(identity),
          cache(stateCacheConfig()), detector(detectionConfig()),
          sink(comm), alerts(application::CollisionAlertApplicationConfig(), report, sink) {
        SimulationUavNodeConfig node_config;
        node_config.max_speed_mps = 8.0;
        for (const auto& v : vehicles) if (v.initial_state.uav_id == id)
            node.reset(new SimulationUavNode(communication, v.initial_state, node_config));
        if (!node) throw std::invalid_argument("vehicle identity outside scenario");
    }
    bool tick(core::TimestampMs now) {
        if (!communication.advanceTo(now)) return false;
        const auto result = node->tick(now);
        if (!result.state_published) return false;
        // Preserve the communication layer's UAV_STATE self-message filter.
        cache.update(node->currentObservation());
        for (const auto& state : communication.takeReceivedStates()) {
            if (state.timestamp_ms > now || now-state.timestamp_ms > stateFreshness) continue;
            const bool known = std::any_of(vehicles.begin(), vehicles.end(), [&](const AlgorithmVehicle& v) {
                return v.initial_state.uav_id == state.uav_id && state.uav_id != id;
            });
            if (known) cache.update(state);
        }
        report.value = detector.detectAll(cache, id, now);
        application::CollisionAlertStepOptions options;
        options.allow_clear_updates = report.value.peer_evaluations.size()+1 == vehicles.size();
        return alerts.step(report.value, options).failed_count == 0;
    }
};
AlgorithmSimulationVehicle::AlgorithmSimulationVehicle(communication::ICommunication& comm,
    const AlgorithmSimulationConfig& config, core::UavId id, core::TimestampMs now)
    : impl_(new Impl(comm, config, id, now)) {}
AlgorithmSimulationVehicle::~AlgorithmSimulationVehicle() = default;
bool AlgorithmSimulationVehicle::tick(core::TimestampMs now) { return impl_->tick(now); }
core::UavState AlgorithmSimulationVehicle::currentObservation() const { return impl_->node->currentObservation(); }
}} // namespace multi_uav::simulation
