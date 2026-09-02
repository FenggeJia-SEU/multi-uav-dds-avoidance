#include "multi_uav/simulation/SimulationFleet.hpp"

#include <stdexcept>

namespace multi_uav
{
namespace simulation
{

struct SimulationFleet::Slot
{
    core::UavId uav_id = 0;
    core::Velocity3D preferred_velocity;
    std::unique_ptr<communication::ICommunication> backend;
    std::unique_ptr<FaultInjectingCommunication> communication;
    std::unique_ptr<SimulationUavNode> node;
};

namespace
{
    ScenarioType toScenarioType(SimulationFleetScenario scenario)
    {
        switch (scenario)
        {
        case SimulationFleetScenario::HeadOn:
            return ScenarioType::HeadOn;
        case SimulationFleetScenario::Crossing:
            return ScenarioType::Crossing;
        case SimulationFleetScenario::Overtaking:
            return ScenarioType::Overtaking;
        case SimulationFleetScenario::ThreeUav:
            return ScenarioType::ThreeUavConvergence;
        case SimulationFleetScenario::Recovery:
            break;
        }
        throw std::invalid_argument("recovery uses its dedicated scenario factory");
    }
}

SimulationFleet::SimulationFleet(
    const SimulationFleetConfig& config,
    const SimulationCommunicationFactory& communication_factory)
{
    if (!communication_factory)
    {
        throw std::invalid_argument("communication factory is required");
    }

    std::vector<core::UavId> ids;
    ids.reserve(config.uavs.size());
    for (const SimulationFleetUavConfig& uav : config.uavs)
    {
        if (uav.max_speed_mps <= 0.0)
        {
            throw std::invalid_argument("maximum speed must be positive");
        }
        ids.push_back(uav.uav_id);
    }

    std::vector<core::UavState> initial_states;
    std::vector<core::Velocity3D> preferred_velocities;
    if (config.scenario == SimulationFleetScenario::Recovery)
    {
        const RecoveryScenario recovery =
            ScenarioFactory::createPostAvoidanceRecovery(ids, config.recovery_config);
        for (const RecoveryScenarioUav& uav : recovery.uavs)
        {
            initial_states.push_back(uav.initial_state);
            preferred_velocities.push_back(uav.preferred_velocity);
        }
    }
    else
    {
        initial_states = ScenarioFactory::create(
            toScenarioType(config.scenario), ids, config.scenario_config);
        for (const core::UavState& state : initial_states)
        {
            preferred_velocities.push_back(state.velocity);
        }
    }

    for (std::size_t index = 0; index < initial_states.size(); ++index)
    {
        std::unique_ptr<Slot> slot(new Slot());
        slot->uav_id = initial_states[index].uav_id;
        slot->preferred_velocity = preferred_velocities[index];
        slot->backend = communication_factory(slot->uav_id);
        if (!slot->backend)
        {
            throw std::invalid_argument("communication factory returned null");
        }
        slot->communication.reset(new FaultInjectingCommunication(
            *slot->backend, config.uavs[index].communication_faults));
        SimulationUavNodeConfig node_config;
        node_config.max_speed_mps = config.uavs[index].max_speed_mps;
        slot->node.reset(new SimulationUavNode(
            *slot->communication, initial_states[index], node_config));
        slots_.push_back(std::move(slot));
    }
}

SimulationFleet::~SimulationFleet()
{
    stop();
}

bool SimulationFleet::start()
{
    if (running_) return false;
    std::size_t started = 0;
    for (; started < slots_.size(); ++started)
    {
        if (!slots_[started]->communication->start(slots_[started]->uav_id))
        {
            for (std::size_t rollback = 0; rollback < started; ++rollback)
                slots_[rollback]->communication->stop();
            return false;
        }
    }
    running_ = true;
    has_advanced_time_ = false;
    return true;
}

void SimulationFleet::stop()
{
    for (std::unique_ptr<Slot>& slot : slots_)
        slot->communication->stop();
    running_ = false;
    has_advanced_time_ = false;
}

bool SimulationFleet::advanceTo(core::TimestampMs now_ms)
{
    if (!running_) return false;
    bool success = true;
    for (std::unique_ptr<Slot>& slot : slots_)
        success = slot->communication->advanceTo(now_ms) && success;
    if (success)
    {
        has_advanced_time_ = true;
        advanced_time_ms_ = now_ms;
    }
    return success;
}

std::vector<SimulationUavNodeStepResult>
SimulationFleet::tickAll(core::TimestampMs now_ms)
{
    if (!running_ || !has_advanced_time_ || advanced_time_ms_ != now_ms)
        throw std::logic_error("advanceTo(now_ms) must precede tickAll(now_ms)");
    std::vector<SimulationUavNodeStepResult> results;
    results.reserve(slots_.size());
    for (std::unique_ptr<Slot>& slot : slots_)
        results.push_back(slot->node->tick(now_ms));
    return results;
}

std::vector<core::UavId> SimulationFleet::uavIds() const
{
    std::vector<core::UavId> result;
    for (const std::unique_ptr<Slot>& slot : slots_) result.push_back(slot->uav_id);
    return result;
}

std::vector<core::UavState> SimulationFleet::observations() const
{
    std::vector<core::UavState> result;
    for (const std::unique_ptr<Slot>& slot : slots_)
        result.push_back(slot->node->currentObservation());
    return result;
}

core::Velocity3D SimulationFleet::preferredVelocityFor(core::UavId uav_id) const
{
    for (const std::unique_ptr<Slot>& slot : slots_)
        if (slot->uav_id == uav_id) return slot->preferred_velocity;
    throw std::out_of_range("unknown UAV ID");
}

communication::ICommunication*
SimulationFleet::communicationFor(core::UavId uav_id)
{
    for (std::unique_ptr<Slot>& slot : slots_)
        if (slot->uav_id == uav_id) return slot->communication.get();
    return nullptr;
}

} // namespace simulation
} // namespace multi_uav
