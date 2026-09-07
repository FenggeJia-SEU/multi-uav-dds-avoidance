#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/simulation/AlgorithmSimulation.hpp"
#include "multi_uav/simulation/SimulationUavNode.hpp"

#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
    namespace sim = multi_uav::simulation;
    namespace comm = multi_uav::communication;
    try {
        if (argc == 2 && std::string(argv[1]) == "--describe") {
            std::cout << "{\"protocol\":\"algorithm-simulation/1\",\"transport\":\"MOCK\"}\n";
            return 0;
        }
        sim::AlgorithmSimulationConfig config;
        if (argc > 1) config.scenario = argv[1];
        if (argc > 2) config.planner = argv[2];
        if (argc > 3) config.fault = argv[3];
        if (argc > 4) throw std::invalid_argument("usage: algorithm_simulation_benchmark [scenario] [planner] [fault]");
        comm::MockCommunication control;
        if (!control.start(sim::algorithmControllerId)) return 1;
        sim::AlgorithmSimulationController controller(control, config);
        std::vector<std::unique_ptr<comm::MockCommunication>> communications;
        std::vector<std::unique_ptr<sim::AlgorithmSimulationVehicle>> nodes;
        for (const auto& v : sim::makeAlgorithmScenario(config, 100000)) {
            communications.emplace_back(new comm::MockCommunication());
            if (!communications.back()->start(v.initial_state.uav_id)) return 1;
            nodes.emplace_back(new sim::AlgorithmSimulationVehicle(*communications.back(), config, v.initial_state.uav_id, 100000));
        }
        for (multi_uav::core::TimestampMs now=100000; now<=100000+config.duration_ms+2000; now+=100) {
            for (auto& node : nodes) if (!node->tick(now)) return 1;
            if (!controller.step(now)) return 1;
            if (controller.phase() == "COMPLETED" || controller.phase() == "TIMED_OUT" || controller.phase() == "FAILED") {
                std::cout << "{\"transport\":\"MOCK\",\"result\":" << controller.metadataJson(now) << "}\n";
                return controller.phase() == "FAILED" ? 1 : 0;
            }
        }
        return 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 2;
    }
}
