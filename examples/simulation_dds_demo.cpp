#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/simulation/SimulationFleet.hpp"
#include "multi_uav/simulation/SimulationTiming.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
namespace core = multi_uav::core;
namespace sim = multi_uav::simulation;
using multi_uav::communication::MockCommunication;

struct Options
{
    sim::SimulationFleetScenario scenario = sim::SimulationFleetScenario::HeadOn;
    std::string scenario_name = "head_on";
    std::string fault_name = "none";
    int steps = 30;
    double max_speed_mps = 10.0;
    bool ids_set = false;
    std::vector<core::UavId> ids;
};

void usage(const char* program)
{
    std::cout
        << "Usage: " << program
        << " --scenario head_on|crossing|overtaking|three_uav|recovery"
        << " --fault none|delay|drop|outage --steps N"
        << " [--ids 11,42[,77]] [--max-speed MPS]\n";
}

bool parsePositiveInt(const std::string& text, int& output)
{
    char* end = nullptr;
    errno = 0;
    const long value = std::strtol(text.c_str(), &end, 10);
    if (errno != 0 || end == text.c_str() || *end != '\0' ||
        value <= 0 || value > std::numeric_limits<int>::max()) return false;
    output = static_cast<int>(value);
    return true;
}

bool parsePositiveDouble(const std::string& text, double& output)
{
    char* end = nullptr;
    errno = 0;
    const double value = std::strtod(text.c_str(), &end);
    if (errno != 0 || end == text.c_str() || *end != '\0' ||
        !std::isfinite(value) || value <= 0.0)
        return false;
    output = value;
    return true;
}

bool parseIds(const std::string& text, std::vector<core::UavId>& ids)
{
    ids.clear();
    std::stringstream stream(text);
    std::string token;
    while (std::getline(stream, token, ','))
    {
        char* end = nullptr;
        errno = 0;
        const unsigned long value = std::strtoul(token.c_str(), &end, 10);
        if (errno != 0 || end == token.c_str() || *end != '\0' || value == 0 ||
            value > std::numeric_limits<core::UavId>::max()) return false;
        const core::UavId id = static_cast<core::UavId>(value);
        if (std::find(ids.begin(), ids.end(), id) != ids.end()) return false;
        ids.push_back(id);
    }
    return !ids.empty();
}

bool parseScenario(const std::string& value, Options& options)
{
    options.scenario_name = value;
    if (value == "head_on") options.scenario = sim::SimulationFleetScenario::HeadOn;
    else if (value == "crossing") options.scenario = sim::SimulationFleetScenario::Crossing;
    else if (value == "overtaking") options.scenario = sim::SimulationFleetScenario::Overtaking;
    else if (value == "three_uav") options.scenario = sim::SimulationFleetScenario::ThreeUav;
    else if (value == "recovery") options.scenario = sim::SimulationFleetScenario::Recovery;
    else return false;
    return true;
}

bool parseOptions(int argc, char** argv, Options& options)
{
    for (int index = 1; index < argc; ++index)
    {
        const std::string name = argv[index];
        if (name == "--help") { usage(argv[0]); std::exit(EXIT_SUCCESS); }
        if (index + 1 >= argc) return false;
        const std::string value = argv[++index];
        if (name == "--scenario")
        {
            if (!parseScenario(value, options)) return false;
        }
        else if (name == "--fault")
        {
            if (value != "none" && value != "delay" &&
                value != "drop" && value != "outage") return false;
            options.fault_name = value;
        }
        else if (name == "--steps")
        {
            if (!parsePositiveInt(value, options.steps)) return false;
        }
        else if (name == "--ids")
        {
            if (!parseIds(value, options.ids)) return false;
            options.ids_set = true;
        }
        else if (name == "--max-speed")
        {
            if (!parsePositiveDouble(value, options.max_speed_mps)) return false;
        }
        else return false;
    }
    if (!options.ids_set)
        options.ids = options.scenario == sim::SimulationFleetScenario::ThreeUav
            ? std::vector<core::UavId>{11, 42, 77}
            : std::vector<core::UavId>{11, 42};
    const std::size_t expected =
        options.scenario == sim::SimulationFleetScenario::ThreeUav ? 3u : 2u;
    return options.ids.size() == expected;
}

sim::FaultInjectingCommunicationConfig faultConfig(const std::string& name)
{
    sim::FaultInjectingCommunicationConfig config;
    if (name == "delay")
    {
        config.state_uplink.fixed_delay_ms = 200;
        config.avoidance_downlink.fixed_delay_ms = 200;
        config.mission_downlink.fixed_delay_ms = 200;
    }
    else if (name == "drop")
    {
        config.state_uplink.drop_every_nth = 3;
        config.avoidance_downlink.drop_every_nth = 3;
        config.mission_downlink.drop_every_nth = 3;
    }
    else if (name == "outage")
    {
        sim::CommunicationOutageWindow outage;
        outage.enabled = true;
        outage.start_ms = 1200;
        outage.end_ms = 2000;
        config.state_uplink.outage = outage;
        config.avoidance_downlink.outage = outage;
        config.mission_downlink.outage = outage;
    }
    return config;
}

core::UavId unusedId(const std::vector<core::UavId>& ids, core::UavId start)
{
    core::UavId candidate = start;
    while (candidate != 0)
    {
        if (std::find(ids.begin(), ids.end(), candidate) == ids.end()) return candidate;
        ++candidate;
    }
    for (candidate = 1; candidate != 0; ++candidate)
        if (std::find(ids.begin(), ids.end(), candidate) == ids.end()) return candidate;
    throw std::runtime_error("no unused UAV ID is available");
}

void publishMission(
    MockCommunication& commander,
    core::UavId target,
    core::MissionCommandType type,
    core::TimestampMs now,
    std::uint64_t sequence)
{
    core::MissionCommand command;
    command.target_uav_id = target;
    command.mission_id = 1;
    command.sequence_number = sequence;
    command.timestamp_ms = now;
    command.valid_until_ms = now + 5000;
    command.command_type = type;
    if (!commander.publishMissionCommand(command))
        throw std::runtime_error("MISSION_COMMAND publication failed");
}

void publishAvoidance(
    MockCommunication& commander,
    core::UavId target,
    core::TimestampMs now,
    const core::Velocity3D& velocity)
{
    core::AvoidanceCommand command;
    command.uav_id = target;
    command.timestamp_ms = now;
    command.active = false;
    command.desired_velocity = velocity;
    if (!commander.publishAvoidanceCommand(command))
        throw std::runtime_error("AVOIDANCE_COMMAND publication failed");
}
}

int main(int argc, char** argv)
{
    try
    {
        Options options;
        if (!parseOptions(argc, argv, options))
        {
            usage(argv[0]);
            return EXIT_FAILURE;
        }

        sim::SimulationFleetConfig config;
        config.scenario = options.scenario;
        config.scenario_config.speed_mps = 2.0;
        config.recovery_config.cruise_speed_mps = 2.0;
        const sim::FaultInjectingCommunicationConfig faults =
            faultConfig(options.fault_name);
        for (core::UavId id : options.ids)
        {
            sim::SimulationFleetUavConfig uav;
            uav.uav_id = id;
            uav.max_speed_mps = options.max_speed_mps;
            uav.communication_faults = faults;
            config.uavs.push_back(uav);
        }

        sim::SimulationFleet fleet(config,
            [](core::UavId)
            {
                return std::unique_ptr<multi_uav::communication::ICommunication>(
                    new MockCommunication());
            });
        MockCommunication commander;
        const core::UavId commander_id = unusedId(options.ids, 9000);
        const core::UavId wrong_target = unusedId(options.ids, commander_id + 1);
        if (!fleet.start() || !commander.start(commander_id))
            throw std::runtime_error("failed to start Mock nodes");

        std::uint64_t mission_sequence = 0;
        std::size_t peer_state_count = 0;
        std::size_t hover_cycles = 0;
        std::size_t recovery_cycles = 0;
        std::cout << "scenario=" << options.scenario_name
            << " fault=" << options.fault_name
            << " period_ms=" << sim::SimulationTiming::stepPeriodMs()
            << " steps=" << options.steps << '\n';

        for (int step = 1; step <= options.steps; ++step)
        {
            const core::TimestampMs now =
                static_cast<core::TimestampMs>(step) *
                sim::SimulationTiming::stepPeriodMs();
            if (!fleet.advanceTo(now))
                throw std::runtime_error("communication business clock rejected");

            if (step == 1)
                publishMission(commander, 0, core::MissionCommandType::START,
                    now, ++mission_sequence);
            if (step == 3)
                publishMission(commander, options.ids.front(),
                    core::MissionCommandType::PAUSE, now, ++mission_sequence);
            if (step == 4)
                publishMission(commander, options.ids.front(),
                    core::MissionCommandType::RESUME, now, ++mission_sequence);

            const bool wrong_target_window =
                options.scenario == sim::SimulationFleetScenario::Recovery &&
                step >= 5 && step <= 8;
            if (wrong_target_window)
            {
                publishAvoidance(commander, wrong_target, now, core::Velocity3D());
            }
            else
            {
                for (core::UavId id : options.ids)
                    publishAvoidance(
                        commander, id, now, fleet.preferredVelocityFor(id));
            }

            const std::vector<sim::SimulationUavNodeStepResult> results =
                fleet.tickAll(now);
            const std::vector<core::UavState> observations = fleet.observations();
            for (std::size_t index = 0; index < options.ids.size(); ++index)
            {
                const std::vector<core::UavState> peers =
                    fleet.communicationFor(options.ids[index])->takeReceivedStates();
                peer_state_count += peers.size();
                if (results[index].conservative_stop) ++hover_cycles;
                if (results[index].command_accepted && now >= 900) ++recovery_cycles;

                std::cout << "step=" << step << " now_ms=" << now
                    << " uav=" << observations[index].uav_id
                    << " pos=(" << std::fixed << std::setprecision(2)
                    << observations[index].position.east_m << ','
                    << observations[index].position.north_m << ','
                    << observations[index].position.up_m << ')'
                    << " vel=(" << observations[index].velocity.east_mps << ','
                    << observations[index].velocity.north_mps << ','
                    << observations[index].velocity.up_mps << ')'
                    << " command_received=" << results[index].command_received
                    << " command_accepted=" << results[index].command_accepted
                    << " conservative_hover=" << results[index].conservative_stop
                    << " peer_states=" << peers.size();
                if (!peers.empty())
                {
                    std::cout << " peer_ids=";
                    for (std::size_t peer = 0; peer < peers.size(); ++peer)
                    {
                        if (peer != 0) std::cout << ',';
                        std::cout << peers[peer].uav_id;
                    }
                }
                std::cout << '\n';
            }
        }

        std::cout << "summary peer_states_received=" << peer_state_count
            << " conservative_hover_cycles=" << hover_cycles
            << " fresh_command_cycles_after_recovery=" << recovery_cycles << '\n';
        fleet.stop();
        commander.stop();
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << "simulation_dds_demo: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
