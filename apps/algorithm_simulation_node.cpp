#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/simulation/AlgorithmSimulation.hpp"
#include "multi_uav/simulation/SimulationUavNode.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace {
namespace sim = multi_uav::simulation;
namespace core = multi_uav::core;
std::atomic<bool> running(true);
void onSignal(int) { running.store(false); }
core::TimestampMs clockMs() {
    return static_cast<core::TimestampMs>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
}
std::uint64_t number(const std::string& text) {
    if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos)
        throw std::invalid_argument("expected unsigned decimal integer");
    return std::stoull(text);
}
}

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--describe") {
            std::cout << "{\"protocol\":\"algorithm-simulation/1\",\"transport\":\"ZRDDS\",\"domains\":[84,85],\"formation_version\":2,\"fault_version\":1,\"prediction_assistance_version\":1}\n";
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--help") {
            std::cout << "C++ algorithm simulation. One DDS Participant per process.\n"
                << "--role controller|uav --uav-id 64001|64002|64003|64004\n"
                << "--scenario head-on|crossing|overtaking|convergence|formation-switch|formation-recovery\n"
                << "--planner none|apf|vo|rvo|orca|delay-aware-orca|prediction-assisted-orca\n"
                << "--fault none|state-delay|state-loss|state-outage (UAV 64002, 4..7 s)\n"
                << "--domain-id 84|85 (84 demonstration; 85 test)\n"
                << "--duration-ms 1000..120000 (default 60000)\n"
                << "--lifetime-ms 1000..300000 (default 180000)\n"
                << "--describe: machine-readable capabilities without starting DDS.\n";
            return 0;
        }
        sim::AlgorithmSimulationConfig config;
        std::string role = "controller";
        std::uint32_t domain = sim::algorithmDemoDomain;
        core::UavId id = 0;
        std::uint64_t lifetime_ms = 180000;
        for (int i=1; i<argc; ++i) {
            const std::string arg(argv[i]);
            if (++i >= argc) throw std::invalid_argument("missing value for " + arg);
            const std::string value(argv[i]);
            if (arg == "--role") role = value;
            else if (arg == "--scenario") config.scenario = value;
            else if (arg == "--planner") config.planner = value;
            else if (arg == "--fault") config.fault = value;
            else if (arg == "--duration-ms") config.duration_ms = number(value);
            else if (arg == "--lifetime-ms") lifetime_ms = number(value);
            else if (arg == "--domain-id") {
                const auto n = number(value);
                if (n != sim::algorithmDemoDomain && n != sim::algorithmTestDomain)
                    throw std::invalid_argument("simulation only permits domains 84 and 85");
                domain = static_cast<std::uint32_t>(n);
            } else if (arg == "--uav-id") {
                const auto n = number(value);
                if (n < 64001 || n > 64004) throw std::invalid_argument("invalid simulation UAV id");
                id = static_cast<core::UavId>(n);
            } else throw std::invalid_argument("unknown option " + arg);
        }
        if (role != "controller" && role != "uav") throw std::invalid_argument("invalid role");
        if (lifetime_ms < 1000 || lifetime_ms > 300000) throw std::invalid_argument("invalid process lifetime");
        const auto vehicles = sim::makeAlgorithmScenario(config, clockMs());
        core::UavState initial;
        if (role == "uav") {
            for (const auto& v : vehicles) if (v.initial_state.uav_id == id) initial = v.initial_state;
            if (initial.uav_id == 0) throw std::invalid_argument("UAV id is not part of this scenario");
        } else if (id != 0) throw std::invalid_argument("controller does not accept --uav-id");
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
        multi_uav::communication::ZrddsCommunication communication(domain);
        if (!communication.start(role == "controller" ? sim::algorithmControllerId : id))
            throw std::runtime_error("ZRDDS startup failed");
        std::unique_ptr<sim::AlgorithmSimulationController> controller;
        std::unique_ptr<sim::AlgorithmSimulationVehicle> vehicle;
        if (role == "controller") controller.reset(new sim::AlgorithmSimulationController(communication, config));
        else {
            vehicle.reset(new sim::AlgorithmSimulationVehicle(communication, config, id, initial.timestamp_ms));
        }
        const auto deadline = std::chrono::steady_clock::now()+std::chrono::milliseconds(lifetime_ms);
        int result = 0;
        while (running.load() && std::chrono::steady_clock::now() < deadline) {
            const auto began = std::chrono::steady_clock::now();
            const auto now = clockMs();
            if (controller) {
                const bool ok = controller->step(now);
                std::cout << controller->metadataJson(now) << std::endl;
                if (!ok) { result = 1; break; }
            } else if (!vehicle->tick(now)) { result = 1; break; }
            // No catch-up bursts after a slow DDS call: one 100 ms integration
            // per cycle. Wall-clock elapsed time and DDS state age stay honest.
            std::this_thread::sleep_until(began+std::chrono::milliseconds(100));
        }
        controller.reset();
        vehicle.reset();
        communication.stop();
        return result;
    } catch (const std::exception& e) {
        std::cerr << "[algorithm-simulation] " << e.what() << std::endl;
        return 2;
    }
}
