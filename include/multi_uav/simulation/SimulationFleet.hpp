#pragma once

#include <functional>
#include <memory>
#include <vector>

#include "multi_uav/simulation/FaultInjectingCommunication.hpp"
#include "multi_uav/simulation/ScenarioFactory.hpp"
#include "multi_uav/simulation/SimulationUavNode.hpp"

namespace multi_uav
{
namespace simulation
{

enum class SimulationFleetScenario
{
    HeadOn,
    Crossing,
    Overtaking,
    ThreeUav,
    Recovery
};

struct SimulationFleetUavConfig
{
    core::UavId uav_id = 0;
    double max_speed_mps = 10.0;
    FaultInjectingCommunicationConfig communication_faults;
};

struct SimulationFleetConfig
{
    SimulationFleetScenario scenario = SimulationFleetScenario::HeadOn;
    std::vector<SimulationFleetUavConfig> uavs;
    ScenarioConfig scenario_config;
    RecoveryScenarioConfig recovery_config;
};

using SimulationCommunicationFactory =
    std::function<std::unique_ptr<communication::ICommunication>(core::UavId)>;

/**
 * @brief Stable composition entry for two or three deterministic UAV nodes.
 *
 * The factory returns one unstarted backend per UAV. The fleet owns each
 * backend, its fault decorator and its SimulationUavNode. A cycle is ordered as
 * advanceTo(now), controller publications, tickAll(now), then public state takes.
 */
class SimulationFleet final
{
public:
    SimulationFleet(
        const SimulationFleetConfig& config,
        const SimulationCommunicationFactory& communication_factory);
    ~SimulationFleet();

    SimulationFleet(const SimulationFleet&) = delete;
    SimulationFleet& operator=(const SimulationFleet&) = delete;

    bool start();
    void stop();
    bool advanceTo(core::TimestampMs now_ms);
    std::vector<SimulationUavNodeStepResult>
        tickAll(core::TimestampMs now_ms);

    std::vector<core::UavId> uavIds() const;
    std::vector<core::UavState> observations() const;
    core::Velocity3D preferredVelocityFor(core::UavId uav_id) const;
    communication::ICommunication* communicationFor(core::UavId uav_id);

private:
    struct Slot;
    std::vector<std::unique_ptr<Slot> > slots_;
    bool running_ = false;
    bool has_advanced_time_ = false;
    core::TimestampMs advanced_time_ms_ = 0;
};

} // namespace simulation
} // namespace multi_uav
