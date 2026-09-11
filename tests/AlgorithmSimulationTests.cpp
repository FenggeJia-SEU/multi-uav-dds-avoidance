#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/communication/IMonitoringEventSource.hpp"
#include "multi_uav/simulation/AlgorithmSimulation.hpp"
#include "multi_uav/simulation/SimulationUavNode.hpp"

#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {
namespace sim = multi_uav::simulation;
namespace comm = multi_uav::communication;
namespace core = multi_uav::core;
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
struct Experiment {
    comm::MockCommunication control;
    std::unique_ptr<sim::AlgorithmSimulationController> controller;
    std::vector<std::unique_ptr<comm::MockCommunication>> communications;
    std::vector<std::unique_ptr<sim::AlgorithmSimulationVehicle>> nodes;
    explicit Experiment(const sim::AlgorithmSimulationConfig& config) {
        require(control.start(sim::algorithmControllerId), "controller startup");
        controller.reset(new sim::AlgorithmSimulationController(control, config));
        for (const auto& v : sim::makeAlgorithmScenario(config, 100000)) {
            communications.emplace_back(new comm::MockCommunication());
            require(communications.back()->start(v.initial_state.uav_id), "UAV startup");
            nodes.emplace_back(new sim::AlgorithmSimulationVehicle(*communications.back(), config, v.initial_state.uav_id, 100000));
        }
    }
    void tick(core::TimestampMs now, bool second=true) {
        for (std::size_t i=0; i<nodes.size(); ++i)
            if (i != 1 || second) require(nodes[i]->tick(now), "UAV tick");
        if (!controller->step(now)) throw std::runtime_error("controller tick at " + std::to_string(now) + ": " + controller->metadataJson(now));
    }
};
sim::AlgorithmSimulationMetrics run(const std::string& scenario, const std::string& planner, std::string& phase) {
    sim::AlgorithmSimulationConfig config;
    config.scenario = scenario;
    config.planner = planner;
    Experiment e(config);
    for (core::TimestampMs now=100000; now<163000; now+=100) {
        e.tick(now);
        phase = e.controller->phase();
        if (phase == "COMPLETED" || phase == "TIMED_OUT") {
            const auto result = e.controller->metrics();
            // A completed run must not silently restart or accumulate metrics.
            for (int i=1; i<=5; ++i) e.tick(now+i*100);
            require(e.controller->metrics().elapsed_ms == result.elapsed_ms, "terminal timer changed");
            require(e.controller->metrics().commands_published == result.commands_published, "terminal command refresh");
            return result;
        }
    }
    throw std::runtime_error("experiment did not terminate");
}
}

int main() {
    try {
        for (const std::string scenario : {"head-on", "crossing", "overtaking", "convergence"}) {
            sim::AlgorithmSimulationConfig a, b;
            a.scenario = b.scenario = scenario;
            a.planner = "none"; b.planner = "orca";
            const auto av = sim::makeAlgorithmScenario(a, 1000), bv = sim::makeAlgorithmScenario(b, 1000);
            require(av.size() == bv.size(), "scenario count differs across planners");
            for (std::size_t i=0; i<av.size(); ++i) {
                require(av[i].initial_state.position.east_m == bv[i].initial_state.position.east_m &&
                        av[i].initial_state.position.north_m == bv[i].initial_state.position.north_m &&
                        av[i].initial_state.position.up_m == bv[i].initial_state.position.up_m &&
                        av[i].goal.east_m == bv[i].goal.east_m && av[i].goal.north_m == bv[i].goal.north_m &&
                        av[i].goal.up_m == bv[i].goal.up_m &&
                        av[i].cruise_speed_mps == bv[i].cruise_speed_mps, "unfair comparison geometry");
            }
            std::string phase;
            const auto baseline = run(scenario, "none", phase);
            require(phase == "COMPLETED", "no-avoidance baseline did not reach goals");
            require(baseline.collision_pairs > 0 && baseline.minimum_separation_m < 1.0, "baseline lacks geometric collision");
            require(baseline.alerts_observed > 0 && baseline.commands_published > 0, "baseline disabled detection or command path");
            std::cout << scenario << " baseline collision_pairs=" << baseline.collision_pairs << std::endl;
        }
        {
            sim::AlgorithmSimulationConfig overtaking;
            overtaking.scenario = "overtaking";
            const auto vehicles = sim::makeAlgorithmScenario(overtaking, 1000);
            require(vehicles.size() == 2, "overtaking vehicle count");
            require(vehicles[0].initial_state.position.east_m <
                    vehicles[1].initial_state.position.east_m,
                    "overtaking rear UAV does not start behind");
            require(vehicles[0].cruise_speed_mps > vehicles[1].cruise_speed_mps,
                    "overtaking rear UAV is not faster than lead UAV");
            require(std::abs(vehicles[0].cruise_speed_mps-2.4) < 1e-9 &&
                    std::abs(vehicles[1].cruise_speed_mps-0.8) < 1e-9,
                    "overtaking cruise speeds are not the reviewed fast/slow pair");
            require(vehicles[0].goal.east_m > vehicles[1].goal.east_m,
                    "overtaking rear UAV does not finish ahead");
            require(std::abs(vehicles[0].initial_state.velocity.east_mps) >
                    std::abs(vehicles[1].initial_state.velocity.east_mps)+0.5,
                    "overtaking initial speeds are not visibly different");
        }
        for (const std::string scenario : {"head-on", "crossing", "overtaking", "convergence"}) {
            sim::AlgorithmSimulationConfig planar;
            planar.scenario = scenario;
            planar.planner = "orca";
            Experiment experiment(planar);
            for (core::TimestampMs now_ms = 100000; now_ms <= 125000; now_ms += 100) {
                experiment.tick(now_ms);
                for (const auto& node : experiment.nodes) {
                    require(std::abs(node->currentObservation().position.up_m - 5.0) < 1e-9 &&
                            std::abs(node->currentObservation().velocity.up_mps) < 1e-9,
                        "planar scenario changed altitude during avoidance");
                }
            }
        }
        {
            sim::AlgorithmSimulationConfig diagonal;
            diagonal.scenario = "head-on";
            const auto vehicles = sim::makeAlgorithmScenario(diagonal, 1000);
            require(vehicles.size() == 2, "head-on vehicle count");
            require(std::abs(vehicles[0].initial_state.position.east_m -
                    vehicles[0].initial_state.position.north_m) < 1e-9 &&
                std::abs(vehicles[1].initial_state.position.east_m -
                    vehicles[1].initial_state.position.north_m) < 1e-9,
                "head-on is not aligned southwest to northeast");
            require(vehicles[0].initial_state.position.east_m < 0.0 &&
                vehicles[1].initial_state.position.east_m > 0.0,
                "head-on endpoints are not southwest and northeast");
        }
        std::string phase;
        const auto orca = run("head-on", "orca", phase);
        require(phase == "COMPLETED" && orca.reached_uavs == 2, "ORCA did not reach goals");
        require(orca.collision_pairs == 0 && orca.minimum_separation_m >= 1.0, "ORCA collision");
        require(orca.incomplete_state_ticks == 0, "unexpected missing states in deterministic run");
        std::string repeated_phase;
        const auto repeated = run("head-on", "orca", repeated_phase);
        require(repeated.elapsed_ms == orca.elapsed_ms && repeated.path_length_m == orca.path_length_m &&
                repeated.minimum_separation_m == orca.minimum_separation_m, "run is not reproducible");

        const auto predictive = run("head-on", "prediction-assisted-orca", phase);
        require(phase == "COMPLETED" && predictive.reached_uavs == 2,
            "prediction-assisted ORCA did not reach goals");
        require(predictive.collision_pairs == 0 &&
                predictive.minimum_separation_m >= 1.0,
            "prediction-assisted ORCA collision");
        require(predictive.prediction_model_ready_plans > 0 &&
                predictive.predicted_conflict_plans > 0 &&
                predictive.prediction_evaluated_peer_tracks > 0,
            "trajectory world model did not reach the decision path");
        require(predictive.prediction_interventions > 0 &&
                predictive.has_prediction_intervention &&
                predictive.maximum_prediction_lead_ms >= 500,
            "prediction assistance did not provide measurable early intervention");
        std::string predictive_phase;
        const auto predictive_repeat = run(
            "head-on", "prediction-assisted-orca", predictive_phase);
        require(predictive_phase == phase &&
                predictive_repeat.elapsed_ms == predictive.elapsed_ms &&
                predictive_repeat.path_length_m == predictive.path_length_m &&
                predictive_repeat.minimum_separation_m ==
                    predictive.minimum_separation_m &&
                predictive_repeat.prediction_interventions ==
                    predictive.prediction_interventions,
            "prediction-assisted run is not reproducible");

        // All existing planner implementations must be callable; do not assert
        // that every planner wins or completes (e.g. APF can reach a local minimum).
        for (const std::string planner : {"apf", "vo", "rvo", "delay-aware-orca"}) {
            const auto m = run("head-on", planner, phase);
            require(m.has_separation && std::isfinite(m.path_length_m) && m.commands_published > 0, "planner did not execute");
        }
        {
            sim::AlgorithmSimulationConfig c;
            Experiment e(c);
            for (core::TimestampMs now=100000; now<=102000; now+=100) e.tick(now);
            const auto before = e.controller->metrics().commands_published;
            e.tick(102100, false); e.tick(102200, false); e.tick(102300, false);
            const auto at_boundary = e.controller->metrics().commands_published;
            require(at_boundary > before, "300 ms boundary was rejected");
            for (core::TimestampMs now=102400; now<=103000; now+=100) e.tick(now, false);
            require(e.controller->metrics().commands_published == at_boundary, "stale peer refreshed a command");
            require(e.controller->metrics().incomplete_state_ticks > 0, "missing samples not recorded");
            require(std::abs(e.nodes[0]->currentObservation().velocity.east_mps) < 1e-12 &&
                    std::abs(e.nodes[0]->currentObservation().velocity.north_mps) < 1e-12, "watchdog did not stop vehicle");
            require(!e.controller->step(103000), "non-increasing clock accepted");
            e.tick(103100);
            require(e.controller->metrics().commands_published > at_boundary, "fresh state did not restore planning");
        }
        {
            sim::AlgorithmSimulationConfig c;
            Experiment e(c);
            // Startup with a missing participant must fail visibly.
            for (core::TimestampMs now=100000; now<=115000; now+=100) e.tick(now, false);
            require(e.controller->phase() == "FAILED", "missing participant startup silently succeeded");
            require(e.controller->metrics().commands_published == 0, "commands published before fleet discovery");
        }
        for (const std::string invalid : {"ORCA", "unknown", "none;shutdown"}) {
            sim::AlgorithmSimulationConfig c; c.planner = invalid;
            bool rejected = false;
            try { sim::makeAlgorithmScenario(c, 0); } catch (const std::invalid_argument&) { rejected = true; }
            require(rejected, "invalid planner accepted");
        }
        {
            sim::AlgorithmSimulationConfig invalid;
            invalid.scenario = "formation-switch";
            invalid.planner = "prediction-assisted-orca";
            bool rejected = false;
            try { sim::makeAlgorithmScenario(invalid, 0); }
            catch (const std::invalid_argument&) { rejected = true; }
            require(rejected,
                "prediction assistance was enabled for formation without review");
        }
        for (const std::string invalid : {"recovery", "vertical-crossing", "unknown", "vertical;shutdown"}) {
            sim::AlgorithmSimulationConfig c; c.scenario = invalid;
            bool rejected = false;
            try { sim::makeAlgorithmScenario(c, 0); } catch (const std::invalid_argument&) { rejected = true; }
            require(rejected, "removed or invalid scenario accepted");
        }
        std::cout << "Algorithm simulation contracts passed." << std::endl;
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "[FAIL] " << e.what() << std::endl;
        return 1;
    }
}
