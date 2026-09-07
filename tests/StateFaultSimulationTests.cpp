#include "multi_uav/simulation/StateFaultChannel.hpp"
#include "multi_uav/simulation/AlgorithmSimulation.hpp"
#include "multi_uav/communication/MockCommunication.hpp"
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
namespace sim = multi_uav::simulation;
namespace comm = multi_uav::communication;
namespace core = multi_uav::core;
void require(bool ok, const char* reason) { if (!ok) throw std::runtime_error(reason); }
double speed(const core::UavState& s) {
    return std::sqrt(s.velocity.east_mps*s.velocity.east_mps+s.velocity.north_mps*s.velocity.north_mps+s.velocity.up_mps*s.velocity.up_mps);
}
int main() {
    try {
        for (const std::string fault : {"none", "state-loss", "state-delay", "state-outage"}) {
            comm::MockCommunication writer, reader;
            require(writer.start(64002) && reader.start(64010), "channel startup");
            sim::StateFaultChannel channel(writer, fault, 64002);
            core::MissionCommand mission; mission.mission_id=100000; mission.sequence_number=1;
            mission.timestamp_ms=100500; mission.valid_until_ms=101500; mission.command_type=core::MissionCommandType::START;
            require(reader.publishMissionCommand(mission), "mission publish");
            require(channel.takeLatestMissionCommand(100500, mission), "mission receive");
            // Delayed discovery must still anchor at mission_id, not receive time.
            unsigned active_samples=0;
            for (core::TimestampMs now=103900; now<=107100; now+=100) {
                require(channel.advanceTo(now), "clock advance");
                core::UavState state; state.uav_id=64002; state.timestamp_ms=now;
                require(channel.publishState(state), "state publish");
                const auto samples=reader.takeReceivedStates();
                if (now>=104000 && now<107000) {
                    active_samples+=static_cast<unsigned>(samples.size());
                    if (fault=="state-delay") for (const auto& s : samples)
                        require(now-s.timestamp_ms==500, "delay rewrote source timestamp");
                } else require(samples.size()==1 && samples[0].timestamp_ms==now, "recovery replayed old samples");
            }
            require(active_samples==(fault=="none" ? 30u : fault=="state-loss" ? 15u : fault=="state-delay" ? 25u : 0u), "wrong profile delivery count");
            require(!channel.advanceTo(100000), "clock rollback accepted");
        }
        for (const std::string fault : {"none", "state-loss", "state-delay", "state-outage"}) {
            sim::AlgorithmSimulationConfig config; config.fault=fault;
            comm::MockCommunication control, observer;
            require(control.start(64000) && observer.start(64010), "experiment startup");
            sim::AlgorithmSimulationController controller(control, config);
            std::vector<std::unique_ptr<comm::MockCommunication>> channels;
            std::vector<std::unique_ptr<sim::AlgorithmSimulationVehicle>> nodes;
            for (const auto& v : sim::makeAlgorithmScenario(config,100000)) {
                channels.emplace_back(new comm::MockCommunication());
                require(channels.back()->start(v.initial_state.uav_id), "node startup");
                nodes.emplace_back(new sim::AlgorithmSimulationVehicle(*channels.back(),config,v.initial_state.uav_id,100000));
            }
            bool stopped=false, recovered=false; unsigned healthy_during_fault=0;
            for (core::TimestampMs now=100000; now<162000; now+=100) {
                for (auto& n : nodes) require(n->tick(now), "node tick");
                require(controller.step(now), "controller tick");
                const auto m=controller.metrics();
                for (const auto& state : observer.takeReceivedStates())
                    if (m.elapsed_ms>=5000 && m.elapsed_ms<6500 && state.uav_id==64001 && state.timestamp_ms==now) ++healthy_during_fault;
                if (m.elapsed_ms>=5000 && m.elapsed_ms<6500 && speed(nodes[0]->currentObservation())<1e-8 && speed(nodes[1]->currentObservation())<1e-8) stopped=true;
                if (m.elapsed_ms>7500 && stopped && speed(nodes[0]->currentObservation())>0.2) recovered=true;
                if (controller.phase()=="COMPLETED") break;
            }
            require(healthy_during_fault>0, "fault affected non-target Writer");
            const bool severe=fault=="state-delay" || fault=="state-outage";
            require((controller.metrics().incomplete_state_ticks>0)==severe, "freshness evidence mismatch");
            if (severe) require(stopped && recovered, "watchdog stop/recovery missing");
            require(controller.phase()=="COMPLETED", "fault experiment did not complete");
            std::cout << controller.metadataJson(162000) << '\n';
        }
        sim::AlgorithmSimulationConfig invalid; invalid.fault="__proto__";
        bool rejected=false;
        try { sim::makeAlgorithmScenario(invalid,100000); } catch (const std::invalid_argument&) { rejected=true; }
        require(rejected, "unknown profile accepted");
        std::cout << "State fault simulation contracts passed.\n";
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
