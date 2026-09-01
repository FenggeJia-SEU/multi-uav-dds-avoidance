#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/simulation/SimulationFleet.hpp"
#include "multi_uav/simulation/SimulationTiming.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace
{
namespace app = multi_uav::application;
namespace core = multi_uav::core;
namespace sim = multi_uav::simulation;
using multi_uav::communication::MockCommunication;

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

bool near(double lhs, double rhs)
{
    return std::abs(lhs - rhs) < 1.0e-9;
}

sim::SimulationFleetConfig fleetConfig(
    sim::SimulationFleetScenario scenario,
    const std::vector<core::UavId>& ids,
    const sim::FaultInjectingCommunicationConfig& faults =
        sim::FaultInjectingCommunicationConfig())
{
    sim::SimulationFleetConfig config;
    config.scenario = scenario;
    config.scenario_config.speed_mps = 2.0;
    config.recovery_config.cruise_speed_mps = 2.0;
    for (core::UavId id : ids)
    {
        sim::SimulationFleetUavConfig uav;
        uav.uav_id = id;
        uav.max_speed_mps = 5.0;
        uav.communication_faults = faults;
        config.uavs.push_back(uav);
    }
    return config;
}

struct Harness
{
    sim::SimulationFleet fleet;
    MockCommunication commander;
    std::uint64_t mission_sequence = 0;

    explicit Harness(const sim::SimulationFleetConfig& config)
        : fleet(config,
            [](core::UavId)
            {
                return std::unique_ptr<multi_uav::communication::ICommunication>(
                    new MockCommunication());
            })
    {
        require(fleet.start() && commander.start(9000), "start fleet and commander");
    }

    void advance(core::TimestampMs now)
    {
        require(fleet.advanceTo(now), "advance fleet communication clock");
    }

    void mission(
        core::UavId target,
        core::MissionCommandType type,
        core::TimestampMs now,
        std::uint64_t mission_id = 1)
    {
        core::MissionCommand command;
        command.target_uav_id = target;
        command.mission_id = mission_id;
        command.sequence_number = ++mission_sequence;
        command.timestamp_ms = now;
        command.valid_until_ms = now + 5000;
        command.command_type = type;
        require(commander.publishMissionCommand(command), "publish mission command");
    }

    void avoidance(
        core::UavId target,
        core::TimestampMs timestamp,
        const core::Velocity3D& velocity)
    {
        core::AvoidanceCommand command;
        command.uav_id = target;
        command.timestamp_ms = timestamp;
        command.active = false;
        command.desired_velocity = velocity;
        require(commander.publishAvoidanceCommand(command),
            "publish avoidance command");
    }

    void preferredCommands(core::TimestampMs now)
    {
        for (core::UavId id : fleet.uavIds())
            avoidance(id, now, fleet.preferredVelocityFor(id));
    }
};

void twoNodesPublishAndReceiveAt100Ms()
{
    Harness h(fleetConfig(sim::SimulationFleetScenario::HeadOn, {11, 42}));
    h.advance(100);
    h.mission(0, core::MissionCommandType::START, 100);
    h.preferredCommands(100);
    const std::vector<sim::SimulationUavNodeStepResult> first = h.fleet.tickAll(100);
    require(first.size() == 2 && first[0].state_advanced && first[1].state_advanced,
        "both nodes advance on first 100 ms cycle");

    for (core::UavId id : h.fleet.uavIds())
    {
        multi_uav::communication::ICommunication* communication =
            h.fleet.communicationFor(id);
        require(communication != nullptr, "fleet exposes public communication");
        const std::vector<core::UavState> states =
            communication->takeReceivedStates();
        require(states.size() == 1 && states[0].uav_id != id &&
            states[0].timestamp_ms == 100,
            "each node receives its peer state through ICommunication");
    }

    h.advance(200);
    h.preferredCommands(200);
    h.fleet.tickAll(200);
    const std::vector<core::UavState> observations = h.fleet.observations();
    require(observations[0].timestamp_ms == 200 &&
        observations[1].timestamp_ms == 200 &&
        sim::SimulationTiming::stepPeriodMs() == 100,
        "business observations follow the shared 100 ms schedule");
}

void threeNodesKeepIndependentIds()
{
    Harness h(fleetConfig(sim::SimulationFleetScenario::ThreeUav, {5, 17, 99}));
    h.advance(100);
    h.mission(0, core::MissionCommandType::START, 100);
    h.preferredCommands(100);
    h.fleet.tickAll(100);
    const std::vector<core::UavState> observations = h.fleet.observations();
    require(observations.size() == 3 && observations[0].uav_id == 5 &&
        observations[1].uav_id == 17 && observations[2].uav_id == 99,
        "three observations preserve configured non-contiguous IDs");

    for (core::UavId self : h.fleet.uavIds())
    {
        const std::vector<core::UavState> peers =
            h.fleet.communicationFor(self)->takeReceivedStates();
        require(peers.size() == 2, "each three-UAV node receives two peer states");
        require(peers[0].uav_id != self && peers[1].uav_id != self &&
            peers[0].uav_id != peers[1].uav_id,
            "peer states never self-loop or alias IDs");
    }
}

void targetedAvoidanceOnlyMovesTarget()
{
    Harness h(fleetConfig(sim::SimulationFleetScenario::HeadOn, {11, 42}));
    h.advance(100);
    h.mission(0, core::MissionCommandType::START, 100);
    core::Velocity3D east;
    east.east_mps = 3.0;
    h.avoidance(11, 100, east);
    const std::vector<sim::SimulationUavNodeStepResult> results = h.fleet.tickAll(100);
    const std::vector<core::UavState> observations = h.fleet.observations();
    require(results[0].command_accepted && !results[0].conservative_stop &&
        !results[1].command_received && results[1].conservative_stop,
        "directed avoidance is consumed only by its target");
    require(near(observations[0].velocity.east_mps, 3.0) &&
        near(observations[1].velocity.east_mps, 0.0),
        "non-target node executes conservative hover");
}

void broadcastAndDirectedMissionRouting()
{
    Harness h(fleetConfig(sim::SimulationFleetScenario::HeadOn, {11, 42}));
    h.advance(100);
    h.mission(0, core::MissionCommandType::START, 100);
    h.preferredCommands(100);
    std::vector<sim::SimulationUavNodeStepResult> results = h.fleet.tickAll(100);
    require(results[0].mission_state == app::MissionExecutionState::Running &&
        results[1].mission_state == app::MissionExecutionState::Running,
        "broadcast START reaches both nodes");

    h.advance(200);
    h.mission(11, core::MissionCommandType::PAUSE, 200);
    h.preferredCommands(200);
    results = h.fleet.tickAll(200);
    require(results[0].mission_state == app::MissionExecutionState::Paused &&
        results[1].mission_state == app::MissionExecutionState::Running,
        "directed PAUSE affects only target node");

    h.advance(300);
    h.mission(11, core::MissionCommandType::RESUME, 300);
    h.preferredCommands(300);
    results = h.fleet.tickAll(300);
    require(results[0].mission_state == app::MissionExecutionState::Running &&
        results[0].command_accepted,
        "directed RESUME with fresh command restarts target");
}

void exact300And301Boundary()
{
    Harness h(fleetConfig(sim::SimulationFleetScenario::HeadOn, {11, 42}));
    h.advance(100);
    h.mission(0, core::MissionCommandType::START, 100);
    const core::Velocity3D velocity = h.fleet.preferredVelocityFor(11);
    h.avoidance(11, 100, velocity);
    h.fleet.tickAll(100);

    h.advance(400);
    std::vector<sim::SimulationUavNodeStepResult> results = h.fleet.tickAll(400);
    require(!results[0].conservative_stop,
        "command is still valid at exactly 300 ms age");
    const core::Position3D position_at_300 = h.fleet.observations()[0].position;

    h.advance(401);
    results = h.fleet.tickAll(401);
    require(results[0].conservative_stop &&
        near(h.fleet.observations()[0].position.east_m, position_at_300.east_m),
        "command expires at 301 ms and target hovers");
}

void delayedOldCommandCannotRenewCache()
{
    sim::FaultInjectingCommunicationConfig faults;
    faults.avoidance_downlink.fixed_delay_ms = 400;
    Harness h(fleetConfig(sim::SimulationFleetScenario::HeadOn, {11, 42}, faults));
    h.advance(100);
    h.mission(0, core::MissionCommandType::START, 100);
    h.avoidance(11, 100, h.fleet.preferredVelocityFor(11));
    h.fleet.tickAll(100);
    for (core::TimestampMs now = 200; now <= 400; now += 100)
    {
        h.advance(now);
        h.fleet.tickAll(now);
    }
    h.advance(500);
    const std::vector<sim::SimulationUavNodeStepResult> results = h.fleet.tickAll(500);
    require(results[0].command_received && !results[0].command_accepted &&
        results[0].conservative_stop,
        "400 ms delayed command keeps timestamp and cannot renew control");
}

void dropAndOutageCauseHoverThenFreshRecovery()
{
    sim::FaultInjectingCommunicationConfig dropped;
    dropped.avoidance_downlink.drop_every_nth = 1;
    {
        Harness h(fleetConfig(sim::SimulationFleetScenario::HeadOn, {11, 42}, dropped));
        h.advance(100);
        h.mission(0, core::MissionCommandType::START, 100);
        h.preferredCommands(100);
        const std::vector<sim::SimulationUavNodeStepResult> results = h.fleet.tickAll(100);
        require(results[0].conservative_stop && results[1].conservative_stop,
            "complete deterministic command drop causes conservative hover");
    }

    sim::FaultInjectingCommunicationConfig outage;
    outage.state_uplink.outage.enabled = true;
    outage.state_uplink.outage.start_ms = 500;
    outage.state_uplink.outage.end_ms = 1000;
    outage.avoidance_downlink.outage = outage.state_uplink.outage;
    Harness h(fleetConfig(sim::SimulationFleetScenario::Recovery, {11, 42}, outage));
    bool saw_hover = false;
    bool saw_recovery = false;
    for (core::TimestampMs now = 100; now <= 1100; now += 100)
    {
        h.advance(now);
        if (now == 100) h.mission(0, core::MissionCommandType::START, now);
        h.preferredCommands(now);
        const std::vector<sim::SimulationUavNodeStepResult> results = h.fleet.tickAll(now);
        if (now == 800) saw_hover = results[0].conservative_stop;
        if (now == 1000)
            saw_recovery = results[0].command_accepted &&
                !results[0].conservative_stop;
    }
    require(saw_hover, "outage exceeding freshness window causes hover");
    require(saw_recovery, "fresh post-outage command restores motion");
}

std::vector<double> deterministicTrajectory()
{
    sim::FaultInjectingCommunicationConfig faults;
    faults.avoidance_downlink.drop_every_nth = 3;
    Harness h(fleetConfig(sim::SimulationFleetScenario::HeadOn, {11, 42}, faults));
    std::vector<double> trajectory;
    for (core::TimestampMs now = 100; now <= 1000; now += 100)
    {
        h.advance(now);
        if (now == 100) h.mission(0, core::MissionCommandType::START, now);
        h.preferredCommands(now);
        h.fleet.tickAll(now);
        trajectory.push_back(h.fleet.observations()[0].position.east_m);
    }
    return trajectory;
}

void repeatedRunHasIdenticalTrajectory()
{
    const std::vector<double> first = deterministicTrajectory();
    const std::vector<double> second = deterministicTrajectory();
    require(first.size() == second.size(), "trajectory lengths match");
    for (std::size_t index = 0; index < first.size(); ++index)
        require(near(first[index], second[index]),
            "same configuration produces identical trajectory");
}
}

int main()
{
    struct Test { const char* name; void (*run)(); };
    const Test tests[] = {
        {"two nodes exchange state at 100 ms", twoNodesPublishAndReceiveAt100Ms},
        {"three nodes keep independent IDs", threeNodesKeepIndependentIds},
        {"directed avoidance targets one node", targetedAvoidanceOnlyMovesTarget},
        {"broadcast and directed mission routing", broadcastAndDirectedMissionRouting},
        {"300/301 ms command boundary", exact300And301Boundary},
        {"delayed old command cannot renew", delayedOldCommandCannotRenewCache},
        {"drop outage hover and recovery", dropAndOutageCauseHoverThenFreshRecovery},
        {"repeat run is deterministic", repeatedRunHasIdenticalTrajectory}
    };
    int failures = 0;
    for (const Test& test : tests)
    {
        try { test.run(); std::cout << "[PASS] " << test.name << '\n'; }
        catch (const std::exception& error)
        {
            ++failures;
            std::cerr << "[FAIL] " << test.name << ": " << error.what() << '\n';
        }
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
