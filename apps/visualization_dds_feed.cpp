#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>

#include "multi_uav/communication/IMonitoringEventSource.hpp"
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/perception/PerceptionObstacleFusion.hpp"
#include "multi_uav/prediction/TrajectoryWorldModel.hpp"
#include "multi_uav/visualization/VisualizationSnapshot.hpp"

namespace
{

std::atomic<bool> running(true);

struct Options
{
    multi_uav::core::UavId monitor_id = 9001;
    std::uint32_t domain_id = 80;
    multi_uav::core::TimestampMs interval_ms = 100;
    multi_uav::core::TimestampMs stale_after_ms = 1000;
    bool once = false;
    bool has_horizontal_safety = false;
    bool has_vertical_safety = false;
    double horizontal_safety_m = 0.0;
    double vertical_safety_m = 0.0;
};

void onSignal(int)
{
    running.store(false);
}

void printUsage()
{
    std::cout
        << "Read-only ZRDDS feed for the visualization HTTP/WebSocket gateway.\n"
        << "\nUsage:\n"
        << "  visualization_dds_feed [options]\n\n"
        << "Options:\n"
        << "  --domain-id <0..230>           DDS domain (default: 80)\n"
        << "  --monitor-id <id>              DDS identity (default: 9001)\n"
        << "  --interval-ms <ms>             JSON interval (default: 100)\n"
        << "  --stale-after-ms <ms>          STALE threshold (default: 1000)\n"
        << "  --horizontal-safety-m <m>      Runtime horizontal envelope\n"
        << "  --vertical-safety-m <m>        Runtime vertical envelope\n"
        << "  --once                         Emit one snapshot and exit\n"
        << "  --help                         Show this help\n\n"
        << "The two safety-envelope options must be supplied together. The feed\n"
        << "only subscribes to DDS data and never publishes a control command.\n"
        << "A bounded C++ motion-history model is included in each snapshot.\n";
}

std::uint64_t parseUnsigned(const std::string& text, const char* option)
{
    std::size_t parsed = 0;
    unsigned long long value = 0;
    try
    {
        value = std::stoull(text, &parsed, 10);
    }
    catch (const std::exception&)
    {
        throw std::runtime_error(std::string("invalid value for ") + option);
    }
    if (parsed != text.size())
    {
        throw std::runtime_error(std::string("invalid value for ") + option);
    }
    return static_cast<std::uint64_t>(value);
}

double parsePositiveDouble(const std::string& text, const char* option)
{
    std::size_t parsed = 0;
    double value = 0.0;
    try
    {
        value = std::stod(text, &parsed);
    }
    catch (const std::exception&)
    {
        throw std::runtime_error(std::string("invalid value for ") + option);
    }
    if (parsed != text.size() || !(value > 0.0))
    {
        throw std::runtime_error(std::string("invalid value for ") + option);
    }
    return value;
}

Options parseOptions(int argc, char** argv)
{
    Options options;
    for (int index = 1; index < argc; ++index)
    {
        const std::string argument(argv[index]);
        if (argument == "--help")
        {
            printUsage();
            std::exit(0);
        }
        if (argument == "--once")
        {
            options.once = true;
            continue;
        }
        if (index + 1 >= argc)
        {
            throw std::runtime_error("missing value for " + argument);
        }
        const std::string value(argv[++index]);
        if (argument == "--monitor-id")
        {
            const std::uint64_t parsed = parseUnsigned(value, "--monitor-id");
            if (parsed == 0 ||
                parsed > std::numeric_limits<multi_uav::core::UavId>::max())
            {
                throw std::runtime_error("--monitor-id must be a non-zero uint32");
            }
            options.monitor_id = static_cast<multi_uav::core::UavId>(parsed);
        }
        else if (argument == "--domain-id")
        {
            const auto parsed = parseUnsigned(value, "--domain-id");
            if (parsed > 230) throw std::runtime_error("--domain-id must be in [0, 230]");
            options.domain_id = static_cast<std::uint32_t>(parsed);
        }
        else if (argument == "--interval-ms")
        {
            options.interval_ms = parseUnsigned(value, "--interval-ms");
            if (options.interval_ms < 20 || options.interval_ms > 10000)
            {
                throw std::runtime_error("--interval-ms must be in [20, 10000]");
            }
        }
        else if (argument == "--stale-after-ms")
        {
            options.stale_after_ms = parseUnsigned(value, "--stale-after-ms");
            if (options.stale_after_ms == 0)
            {
                throw std::runtime_error("--stale-after-ms must be positive");
            }
        }
        else if (argument == "--horizontal-safety-m")
        {
            options.horizontal_safety_m =
                parsePositiveDouble(value, "--horizontal-safety-m");
            options.has_horizontal_safety = true;
        }
        else if (argument == "--vertical-safety-m")
        {
            options.vertical_safety_m =
                parsePositiveDouble(value, "--vertical-safety-m");
            options.has_vertical_safety = true;
        }
        else
        {
            throw std::runtime_error("unknown option: " + argument);
        }
    }

    if (options.has_horizontal_safety != options.has_vertical_safety)
    {
        throw std::runtime_error(
            "horizontal and vertical safety options must be supplied together");
    }
    return options;
}

multi_uav::core::TimestampMs wallClockNowMs()
{
    return static_cast<multi_uav::core::TimestampMs>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
}

} // namespace

int main(int argc, char** argv)
{
    Options options;
    try
    {
        options = parseOptions(argc, argv);
    }
    catch (const std::exception& error)
    {
        std::cerr << "[visualization_dds_feed] " << error.what() << std::endl;
        printUsage();
        return 2;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    multi_uav::communication::ZrddsCommunication communication(options.domain_id);
    if (!communication.start(options.monitor_id))
    {
        std::cerr << "[visualization_dds_feed] failed to start ZRDDS" << std::endl;
        return 1;
    }

    multi_uav::communication::IMonitoringEventSource* event_source =
        dynamic_cast<multi_uav::communication::IMonitoringEventSource*>(
            &communication);
    if (event_source == nullptr)
    {
        std::cerr << "[visualization_dds_feed] monitoring interface unavailable"
                  << std::endl;
        communication.stop();
        return 1;
    }

    multi_uav::visualization::VisualizationSnapshotStore store;
    multi_uav::perception::PerceptionObstacleFusion perception_fusion;
    multi_uav::prediction::TrajectoryWorldModel trajectory_world_model;
    std::map<multi_uav::core::UavId, multi_uav::core::UavState>
        observer_states;
    if (options.has_horizontal_safety)
    {
        multi_uav::visualization::SafetyEnvelope envelope;
        envelope.configured = true;
        envelope.horizontal_m = options.horizontal_safety_m;
        envelope.vertical_m = options.vertical_safety_m;
        envelope.source = "visualization_dds_feed CLI";
        store.setSafetyEnvelope(envelope);
    }

    do
    {
        const multi_uav::core::TimestampMs now_ms = wallClockNowMs();
        const std::vector<multi_uav::core::UavState> received_states =
            communication.takeReceivedStates();
        trajectory_world_model.ingest(received_states);
        for (const auto& state : received_states)
        {
            const auto found = observer_states.find(state.uav_id);
            if (found == observer_states.end() ||
                state.timestamp_ms > found->second.timestamp_ms)
                observer_states[state.uav_id] = state;
        }
        store.updateStates(received_states);
        store.updateAlerts(event_source->takeObservedCollisionAlerts());
        store.updateCommands(event_source->takeObservedAvoidanceCommands());
        store.updateSystemStatuses(
            communication.takeReceivedSystemStatuses());
        store.updateEnvironmentMapFeatures(
            communication.takeEnvironmentMapFeatures());

        std::vector<multi_uav::core::UavState> observers;
        observers.reserve(observer_states.size());
        for (const auto& observer : observer_states)
            observers.push_back(observer.second);
        perception_fusion.ingest(
            communication.takeObjectDetections(), observers, now_ms);
        store.setPerceptionObstacles(
            perception_fusion.activeObstacles(now_ms));
        store.setTrajectoryWorldModel(
            trajectory_world_model.predict(now_ms));

        store.setCommunicationDiagnostics(communication.getCommunicationDiagnostics());

        std::cout << store.toJson(
            now_ms,
            multi_uav::visualization::VisualizationDataMode::LIVE,
            options.stale_after_ms) << std::endl;

        if (!options.once && running.load())
        {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(options.interval_ms));
        }
    }
    while (!options.once && running.load());

    communication.stop();
    return 0;
}
