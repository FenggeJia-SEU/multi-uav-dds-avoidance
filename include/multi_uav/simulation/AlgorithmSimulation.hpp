#pragma once

#include <memory>
#include <string>
#include <vector>
#include "multi_uav/communication/ICommunication.hpp"

namespace multi_uav { namespace simulation {

// These identities/domains are reserved for software experiments, not aircraft.
constexpr core::UavId algorithmControllerId = 64000;
constexpr core::UavId algorithmObserverId = 64010;
constexpr std::uint32_t algorithmDemoDomain = 84;
constexpr std::uint32_t algorithmTestDomain = 85;

struct AlgorithmSimulationConfig {
    std::string scenario = "head-on";
    std::string planner = "orca";
    std::string fault = "none";
    core::TimestampMs duration_ms = 60000;
};

struct AlgorithmVehicle {
    core::UavState initial_state;
    core::Position3D goal;
    double cruise_speed_mps = 2.0;
};

// One shared, versioned geometry and guidance configuration for all planners.
// Does not start DDS, publish commands or change production planner defaults.
std::vector<AlgorithmVehicle> makeAlgorithmScenario(
    const AlgorithmSimulationConfig& config, core::TimestampMs initial_time);

struct AlgorithmSimulationMetrics {
    core::TimestampMs elapsed_ms = 0;
    std::uint64_t state_samples = 0;
    std::uint64_t complete_state_ticks = 0;
    std::uint64_t incomplete_state_ticks = 0;
    std::uint64_t commands_published = 0;
    std::uint64_t alerts_observed = 0;
    unsigned reached_uavs = 0;
    unsigned collision_pairs = 0;
    unsigned safety_violation_pairs = 0;
    bool has_separation = false;
    double minimum_separation_m = 0.0;
    double path_length_m = 0.0;
    double max_compute_time_ms = 0.0;
    std::uint64_t prediction_model_ready_plans = 0;
    std::uint64_t predicted_conflict_plans = 0;
    std::uint64_t prediction_evaluated_peer_tracks = 0;
    std::uint64_t prediction_interventions = 0;
    bool has_prediction_intervention = false;
    core::TimestampMs first_prediction_intervention_ms = 0;
    core::TimestampMs maximum_prediction_lead_ms = 0;
};

// Central C++ planner; each vehicle is a separate SimulationUavNode connected
// exclusively through ICommunication. DDS and Mock use exactly this controller.
// Missing/future/stale required states suppress planning and command refresh.
class AlgorithmSimulationController final {
public:
    AlgorithmSimulationController(communication::ICommunication& communication,
                                  const AlgorithmSimulationConfig& config);
    ~AlgorithmSimulationController();
    bool step(core::TimestampMs now_ms);
    const AlgorithmSimulationMetrics& metrics() const;
    const std::string& phase() const;
    // Only experiment metadata/metrics. UAV positions for the browser still
    // come from visualization_dds_feed's DDS Reader, never this JSON sideband.
    std::string metadataJson(core::TimestampMs now_ms) const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// COLLISION_ALERT self_id belongs to this vehicle's DDS Participant.
class AlgorithmSimulationVehicle final {
public:
    AlgorithmSimulationVehicle(communication::ICommunication& communication,
                               const AlgorithmSimulationConfig& config,
                               core::UavId id, core::TimestampMs initial_time);
    ~AlgorithmSimulationVehicle();
    bool tick(core::TimestampMs now_ms);
    core::UavState currentObservation() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}} // namespace multi_uav::simulation
