#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/simulation/FaultInjectingCommunication.hpp"

#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace
{
namespace core = multi_uav::core;
namespace sim = multi_uav::simulation;
using multi_uav::communication::MockCommunication;

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

core::UavState state(core::UavId id, core::TimestampMs time)
{
    core::UavState result;
    result.uav_id = id;
    result.timestamp_ms = time;
    result.position.east_m = static_cast<double>(time);
    return result;
}

core::AvoidanceCommand avoidance(core::UavId id, core::TimestampMs time)
{
    core::AvoidanceCommand result;
    result.uav_id = id;
    result.timestamp_ms = time;
    result.active = true;
    result.desired_velocity.east_mps = static_cast<double>(time) / 100.0;
    return result;
}

core::MissionCommand mission(
    core::UavId id, core::TimestampMs time, std::uint64_t sequence)
{
    core::MissionCommand result;
    result.target_uav_id = id;
    result.mission_id = 1;
    result.sequence_number = sequence;
    result.timestamp_ms = time;
    result.valid_until_ms = time + 2000;
    result.command_type = core::MissionCommandType::START;
    return result;
}

void disabledFaultsAreTransparent()
{
    MockCommunication sender_backend;
    MockCommunication receiver_backend;
    sim::FaultInjectingCommunication sender(sender_backend);
    sim::FaultInjectingCommunication receiver(receiver_backend);
    require(sender.start(11) && receiver.start(42), "start transparent wrappers");

    require(sender.publishState(state(11, 100)), "default state publish without clock");
    const std::vector<core::UavState> received = receiver.takeReceivedStates();
    require(received.size() == 1 && received[0].uav_id == 11,
        "default wrapper preserves state semantics");

    require(sender.publishAvoidanceCommand(avoidance(42, 100)),
        "default avoidance publish");
    core::AvoidanceCommand output;
    require(receiver.takeLatestAvoidanceCommand(output) && output.timestamp_ms == 100,
        "default wrapper preserves avoidance latest-take");

    require(sender.publishMissionCommand(mission(0, 100, 1)),
        "default broadcast mission publish");
    core::MissionCommand mission_output;
    require(receiver.takeLatestMissionCommand(100, mission_output) &&
        mission_output.target_uav_id == 0,
        "default wrapper preserves mission routing");
}

void stateDelayUsesBusinessTime()
{
    MockCommunication sender_backend;
    MockCommunication receiver;
    sim::FaultInjectingCommunicationConfig config;
    config.state_uplink.fixed_delay_ms = 200;
    sim::FaultInjectingCommunication sender(sender_backend, config);
    require(sender.start(11) && receiver.start(42), "start delayed state nodes");
    require(sender.advanceTo(100) && sender.publishState(state(11, 100)),
        "queue delayed state");
    require(receiver.takeReceivedStates().empty(), "state hidden before due time");
    require(sender.advanceTo(299) && receiver.takeReceivedStates().empty(),
        "state remains hidden at due minus one");
    require(sender.advanceTo(300), "advance to exact due time");
    const std::vector<core::UavState> received = receiver.takeReceivedStates();
    require(received.size() == 1 && received[0].timestamp_ms == 100,
        "delayed state keeps original timestamp");
    require(sender.advanceTo(300), "equal business time is allowed");
    require(!sender.advanceTo(299), "decreasing business time is rejected");
}

void commandChannelsDelayIndependently()
{
    MockCommunication commander;
    MockCommunication receiver_backend;
    sim::FaultInjectingCommunicationConfig config;
    config.avoidance_downlink.fixed_delay_ms = 200;
    config.mission_downlink.fixed_delay_ms = 100;
    sim::FaultInjectingCommunication receiver(receiver_backend, config);
    require(commander.start(99) && receiver.start(42), "start delayed command nodes");

    require(receiver.advanceTo(100), "set command clock");
    require(commander.publishAvoidanceCommand(avoidance(42, 100)) &&
        commander.publishMissionCommand(mission(42, 100, 1)),
        "publish delayed commands");
    core::AvoidanceCommand avoid_output;
    core::MissionCommand mission_output;
    require(!receiver.takeLatestAvoidanceCommand(avoid_output) &&
        !receiver.takeLatestMissionCommand(100, mission_output),
        "both commands hidden on capture cycle");

    require(receiver.advanceTo(200) &&
        receiver.takeLatestMissionCommand(200, mission_output) &&
        mission_output.timestamp_ms == 100,
        "mission uses its independent delay");
    require(!receiver.takeLatestAvoidanceCommand(avoid_output),
        "avoidance remains delayed");
    require(receiver.advanceTo(300) &&
        receiver.takeLatestAvoidanceCommand(avoid_output) &&
        avoid_output.timestamp_ms == 100,
        "avoidance arrives at its due time without retimestamping");
}

void deterministicNthDropResetsOnStart()
{
    MockCommunication sender_backend;
    MockCommunication receiver;
    sim::FaultInjectingCommunicationConfig config;
    config.state_uplink.drop_every_nth = 2;
    sim::FaultInjectingCommunication sender(sender_backend, config);
    require(sender.start(11) && receiver.start(42), "start drop nodes");

    for (core::TimestampMs time = 100; time <= 300; time += 100)
    {
        require(sender.advanceTo(time) && sender.publishState(state(11, time)),
            "publish state for nth-drop test");
    }
    const std::vector<core::UavState> first_run = receiver.takeReceivedStates();
    require(first_run.size() == 2 && first_run[0].timestamp_ms == 100 &&
        first_run[1].timestamp_ms == 300,
        "every second state is dropped deterministically");

    sender.stop();
    require(sender.start(11) && sender.advanceTo(400) &&
        sender.publishState(state(11, 400)), "restart resets drop counter");
    const std::vector<core::UavState> second_run = receiver.takeReceivedStates();
    require(second_run.size() == 1 && second_run[0].timestamp_ms == 400,
        "first sample after restart is delivered again");
}

void outageDropsBacklogAndRecovers()
{
    MockCommunication commander;
    MockCommunication receiver_backend;
    sim::FaultInjectingCommunicationConfig config;
    config.avoidance_downlink.outage.enabled = true;
    config.avoidance_downlink.outage.start_ms = 200;
    config.avoidance_downlink.outage.end_ms = 400;
    config.mission_downlink.outage = config.avoidance_downlink.outage;
    sim::FaultInjectingCommunication receiver(receiver_backend, config);
    require(commander.start(99) && receiver.start(42), "start outage nodes");

    require(receiver.advanceTo(100), "advance before outage");
    require(commander.publishAvoidanceCommand(avoidance(42, 100)),
        "publish pre-outage command");
    core::AvoidanceCommand output;
    require(receiver.takeLatestAvoidanceCommand(output) && output.timestamp_ms == 100,
        "pre-outage command arrives");

    require(receiver.advanceTo(200), "enter outage");
    require(commander.publishAvoidanceCommand(avoidance(42, 200)) &&
        commander.publishMissionCommand(mission(42, 200, 1)),
        "writes succeed during simulated outage");
    core::MissionCommand mission_output;
    require(!receiver.takeLatestAvoidanceCommand(output) &&
        !receiver.takeLatestMissionCommand(200, mission_output),
        "outage drains and drops both downlink channels");

    require(receiver.advanceTo(400), "outage end is connected");
    require(!receiver.takeLatestAvoidanceCommand(output) &&
        !receiver.takeLatestMissionCommand(400, mission_output),
        "outage backlog is not replayed");
    require(commander.publishAvoidanceCommand(avoidance(42, 400)) &&
        commander.publishMissionCommand(mission(42, 400, 2)),
        "publish fresh recovery commands");
    require(receiver.takeLatestAvoidanceCommand(output) &&
        receiver.takeLatestMissionCommand(400, mission_output) &&
        output.timestamp_ms == 400 && mission_output.sequence_number == 2,
        "fresh commands resume immediately after outage");
}

void delayedSampleDueDuringOutageIsDiscarded()
{
    MockCommunication sender_backend;
    MockCommunication receiver;
    sim::FaultInjectingCommunicationConfig config;
    config.state_uplink.fixed_delay_ms = 200;
    config.state_uplink.outage.enabled = true;
    config.state_uplink.outage.start_ms = 200;
    config.state_uplink.outage.end_ms = 400;
    sim::FaultInjectingCommunication sender(sender_backend, config);
    require(sender.start(11) && receiver.start(42), "start delayed outage nodes");
    require(sender.advanceTo(0) && sender.publishState(state(11, 0)),
        "queue state due inside outage");
    require(sender.advanceTo(400), "jump over outage deterministically");
    require(receiver.takeReceivedStates().empty(),
        "sample whose due time is in outage is never replayed");
    require(sender.publishState(state(11, 400)) && sender.advanceTo(600),
        "queue and release recovery state");
    const std::vector<core::UavState> received = receiver.takeReceivedStates();
    require(received.size() == 1 && received[0].timestamp_ms == 400,
        "fresh post-outage state is delivered");
}

void preOutageCommandsDueAfterOutageArePreserved()
{
    MockCommunication commander;
    MockCommunication receiver_backend;
    sim::FaultInjectingCommunicationConfig config;
    config.avoidance_downlink.fixed_delay_ms = 500;
    config.mission_downlink.fixed_delay_ms = 500;
    config.avoidance_downlink.outage.enabled = true;
    config.avoidance_downlink.outage.start_ms = 200;
    config.avoidance_downlink.outage.end_ms = 400;
    config.mission_downlink.outage = config.avoidance_downlink.outage;
    sim::FaultInjectingCommunication receiver(receiver_backend, config);
    require(commander.start(99) && receiver.start(42),
        "start delayed commands spanning outage");

    require(receiver.advanceTo(100), "advance before spanning outage");
    require(commander.publishAvoidanceCommand(avoidance(42, 100)) &&
        commander.publishMissionCommand(mission(42, 100, 1)),
        "publish commands before spanning outage");
    core::AvoidanceCommand avoid_output;
    core::MissionCommand mission_output;
    require(!receiver.takeLatestAvoidanceCommand(avoid_output) &&
        !receiver.takeLatestMissionCommand(100, mission_output),
        "pre-outage commands enter their delay queues");

    require(receiver.advanceTo(200) &&
        !receiver.takeLatestAvoidanceCommand(avoid_output) &&
        !receiver.takeLatestMissionCommand(200, mission_output),
        "outage does not release delayed commands");
    require(receiver.advanceTo(400) &&
        !receiver.takeLatestAvoidanceCommand(avoid_output) &&
        !receiver.takeLatestMissionCommand(400, mission_output),
        "commands remain delayed when the outage ends");
    require(receiver.advanceTo(600) &&
        receiver.takeLatestAvoidanceCommand(avoid_output) &&
        receiver.takeLatestMissionCommand(600, mission_output) &&
        avoid_output.timestamp_ms == 100 &&
        mission_output.sequence_number == 1,
        "pre-outage commands due after outage are delivered");
}

void separateDirectionsDoNotInterfere()
{
    MockCommunication commander;
    MockCommunication receiver_backend;
    MockCommunication peer;
    sim::FaultInjectingCommunicationConfig config;
    config.state_uplink.drop_every_nth = 1;
    sim::FaultInjectingCommunication receiver(receiver_backend, config);
    require(commander.start(99) && receiver.start(42) && peer.start(77),
        "start direction-isolation nodes");
    require(receiver.advanceTo(100) && receiver.publishState(state(42, 100)),
        "state write accepted while uplink drops");
    require(peer.takeReceivedStates().empty(), "uplink state is dropped");
    require(commander.publishAvoidanceCommand(avoidance(42, 100)),
        "publish unaffected downlink command");
    core::AvoidanceCommand output;
    require(receiver.takeLatestAvoidanceCommand(output),
        "downlink remains transparent when only uplink is faulted");
}
}

int main()
{
    struct Test { const char* name; void (*run)(); };
    const Test tests[] = {
        {"disabled faults are transparent", disabledFaultsAreTransparent},
        {"state delay uses business time", stateDelayUsesBusinessTime},
        {"command channels delay independently", commandChannelsDelayIndependently},
        {"deterministic drop resets", deterministicNthDropResetsOnStart},
        {"outage drops backlog and recovers", outageDropsBacklogAndRecovers},
        {"delayed due in outage is discarded", delayedSampleDueDuringOutageIsDiscarded},
        {"pre-outage delayed commands survive outage",
            preOutageCommandsDueAfterOutageArePreserved},
        {"uplink and downlink are independent", separateDirectionsDoNotInterfere}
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
