#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "multi_uav/communication/CommunicationDiagnostics.hpp"
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/environment/SandTableRoadNetwork.hpp"

namespace
{

namespace communication = multi_uav::communication;
namespace core = multi_uav::core;
namespace environment = multi_uav::environment;

std::atomic<bool> running(true);

constexpr core::TimestampMs kPeerStateMaxAgeMs = 600;

struct Options
{
    std::uint32_t domain_id = 93;
    core::UavId uav_id = 7201;
    core::UavId map_source_id = 7001;
    std::uint32_t map_id = 1;
    std::uint32_t revision = environment::kSurveyedSandTableRevision;
    std::uint64_t duration_ms = 0;
    std::uint64_t start_at_ms = 0;
    std::uint32_t slot_index = 0;
    double altitude_m = 0.8;
    double speed_mps = 0.35;
    std::string stop_file;
};

void onSignal(int) { running.store(false); }

bool stopRequested(const Options& options)
{
    if (!running.load()) return true;
    if (options.stop_file.empty()) return false;
    std::ifstream marker(options.stop_file.c_str());
    return marker.good();
}

std::uint64_t parseUnsigned(const std::string& text, const char* option)
{
    std::size_t parsed = 0;
    unsigned long long value = 0;
    try { value = std::stoull(text, &parsed, 10); }
    catch (const std::exception&) { throw std::runtime_error(std::string("invalid ") + option); }
    if (parsed != text.size()) throw std::runtime_error(std::string("invalid ") + option);
    return static_cast<std::uint64_t>(value);
}

double parsePositiveDouble(const std::string& text, const char* option)
{
    std::size_t parsed = 0;
    double value = 0.0;
    try { value = std::stod(text, &parsed); }
    catch (const std::exception&) { throw std::runtime_error(std::string("invalid ") + option); }
    if (parsed != text.size() || !std::isfinite(value) || value <= 0.0)
        throw std::runtime_error(std::string(option) + " must be positive");
    return value;
}

void printUsage()
{
    std::cout
        << "Software-only road-patrol simulation for the surveyed sand table.\n"
        << "It consumes ENVIRONMENT_MAP and publishes UAV_STATE; it never emits flight commands.\n\n"
        << "Options:\n"
        << "  --domain-id <0..230>       DDS domain (default: 93)\n"
        << "  --uav-id <uint32>          simulated UAV identity (default: 7201)\n"
        << "  --map-source-id <uint32>   expected map publisher (default: 7001)\n"
        << "  --map-id <uint32>          expected map identity (default: 1)\n"
        << "  --revision <uint32>        expected surveyed revision (default: 2)\n"
        << "  --duration-ms <0|1000..3600000> runtime; 0 waits for Ctrl+C (default)\n"
        << "  --start-at-ms <unix-ms>     shared future start for synchronized nodes\n"
        << "  --slot-index <0..2>         cooperative route: west, south, east\n"
        << "  --altitude-m <0.1..10>     display altitude (default: 0.8)\n"
        << "  --speed-mps <0.05..2>      simulated cruise speed (default: 0.35)\n"
        << "  --stop-file <path>          optional managed graceful-stop marker\n"
        << "  --describe                 print capabilities without starting DDS\n"
        << "  --help                     show this help\n";
}

Options parseOptions(int argc, char** argv)
{
    Options options;
    for (int index = 1; index < argc; ++index)
    {
        const std::string argument(argv[index]);
        if (argument == "--help") { printUsage(); std::exit(0); }
        if (argument == "--describe")
        {
            std::cout << "{\"protocol\":\"sand-table-road-patrol/1\","
                         "\"transport\":\"ZRDDS\",\"map_revision\":2,"
                         "\"fleet_size\":3,\"one_shot\":true,"
                         "\"cooperative_avoidance\":\"DDS_PEER_CPA_PLANAR_PRIORITY\","
                         "\"fixed_altitude\":true,"
                         "\"command_output\":false}\n";
            std::exit(0);
        }
        if (index + 1 >= argc) throw std::runtime_error("missing value for " + argument);
        const std::string value(argv[++index]);
        if (argument == "--altitude-m")
        {
            options.altitude_m = parsePositiveDouble(value, argument.c_str());
            if (options.altitude_m < 0.1 || options.altitude_m > 10.0)
                throw std::runtime_error("--altitude-m must be in [0.1, 10]");
            continue;
        }
        if (argument == "--speed-mps")
        {
            options.speed_mps = parsePositiveDouble(value, argument.c_str());
            if (options.speed_mps < 0.05 || options.speed_mps > 2.0)
                throw std::runtime_error("--speed-mps must be in [0.05, 2]");
            continue;
        }
        if (argument == "--stop-file")
        {
            if (value.empty()) throw std::runtime_error("--stop-file must not be empty");
            options.stop_file = value;
            continue;
        }
        const std::uint64_t parsed = parseUnsigned(value, argument.c_str());
        if (argument == "--domain-id")
        {
            if (parsed > 230) throw std::runtime_error("--domain-id must be in [0, 230]");
            options.domain_id = static_cast<std::uint32_t>(parsed);
        }
        else if (argument == "--uav-id")
        {
            if (parsed == 0 || parsed > std::numeric_limits<std::uint32_t>::max())
                throw std::runtime_error("--uav-id must be a non-zero uint32");
            options.uav_id = static_cast<core::UavId>(parsed);
        }
        else if (argument == "--map-source-id")
        {
            if (parsed == 0 || parsed > std::numeric_limits<std::uint32_t>::max())
                throw std::runtime_error("--map-source-id must be a non-zero uint32");
            options.map_source_id = static_cast<core::UavId>(parsed);
        }
        else if (argument == "--map-id")
        {
            if (parsed == 0 || parsed > std::numeric_limits<std::uint32_t>::max())
                throw std::runtime_error("--map-id must be a non-zero uint32");
            options.map_id = static_cast<std::uint32_t>(parsed);
        }
        else if (argument == "--revision")
        {
            if (parsed < environment::kSurveyedSandTableRevision ||
                parsed > std::numeric_limits<std::uint32_t>::max())
                throw std::runtime_error("--revision must be R2 or newer");
            options.revision = static_cast<std::uint32_t>(parsed);
        }
        else if (argument == "--duration-ms")
        {
            if ((parsed != 0 && parsed < 1000) || parsed > 3600000)
                throw std::runtime_error("--duration-ms must be 0 or in [1000, 3600000]");
            options.duration_ms = parsed;
        }
        else if (argument == "--start-at-ms")
        {
            options.start_at_ms = parsed;
        }
        else if (argument == "--slot-index")
        {
            if (parsed > 2) throw std::runtime_error("--slot-index must be in [0, 2]");
            options.slot_index = static_cast<std::uint32_t>(parsed);
        }
        else throw std::runtime_error("unknown option: " + argument);
    }
    if (options.uav_id != 7201 + options.slot_index)
        throw std::runtime_error("--uav-id must equal 7201 + --slot-index");
    return options;
}

std::vector<core::EnvironmentMapFeature> orderedFeatures(
    const std::map<std::uint32_t, core::EnvironmentMapFeature>& received)
{
    std::vector<core::EnvironmentMapFeature> result;
    result.reserve(received.size());
    for (const auto& item : received) result.push_back(item.second);
    return result;
}

bool finiteState(const core::UavState& state)
{
    return std::isfinite(state.position.east_m) &&
        std::isfinite(state.position.north_m) &&
        std::isfinite(state.position.up_m) &&
        std::isfinite(state.velocity.east_mps) &&
        std::isfinite(state.velocity.north_mps) &&
        std::isfinite(state.velocity.up_mps);
}

void updatePeerStates(
    communication::ZrddsCommunication& endpoint,
    core::UavId own_id,
    core::TimestampMs now,
    std::map<core::UavId, core::UavState>& peers)
{
    for (const auto& candidate : endpoint.takeReceivedStates())
    {
        if (candidate.uav_id == own_id || candidate.uav_id < 7201 ||
            candidate.uav_id > 7203 || candidate.timestamp_ms > now ||
            now - candidate.timestamp_ms > kPeerStateMaxAgeMs || !finiteState(candidate))
            continue;
        const auto found = peers.find(candidate.uav_id);
        if (found == peers.end() || candidate.timestamp_ms > found->second.timestamp_ms)
            peers[candidate.uav_id] = candidate;
    }
    for (auto found = peers.begin(); found != peers.end();)
    {
        if (found->second.timestamp_ms > now ||
            now - found->second.timestamp_ms > kPeerStateMaxAgeMs)
            found = peers.erase(found);
        else
            ++found;
    }
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        const Options options = parseOptions(argc, argv);
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);

        communication::ZrddsCommunication endpoint(options.domain_id);
        if (!endpoint.start(options.uav_id))
            throw std::runtime_error("failed to start ZRDDS");

        std::cout << "[SAND-TABLE-PATROL] SOFTWARE ONLY; no flight-command output"
                  << " domain=" << options.domain_id
                  << " uav=" << options.uav_id
                  << " slot=" << options.slot_index
                  << " waiting for map source=" << options.map_source_id
                  << " map=" << options.map_id
                  << " revision=" << options.revision << std::endl;

        std::map<std::uint32_t, core::EnvironmentMapFeature> received;
        std::uint32_t expected_count = 0;
        bool map_ready = false;
        const auto wait_deadline = std::chrono::steady_clock::now() +
            std::chrono::seconds(20);
        while (!stopRequested(options) && std::chrono::steady_clock::now() < wait_deadline)
        {
            for (const auto& feature : endpoint.takeEnvironmentMapFeatures())
            {
                if (feature.source_id != options.map_source_id ||
                    feature.map_id != options.map_id ||
                    feature.revision != options.revision || !feature.active)
                    continue;
                if (expected_count != 0 && expected_count != feature.feature_count)
                    throw std::runtime_error("received inconsistent map feature_count");
                expected_count = feature.feature_count;
                received[feature.feature_id] = feature;
            }
            if (expected_count != 0 && received.size() == expected_count)
            {
                const auto features = orderedFeatures(received);
                std::string reason;
                if (!environment::supportsSurveyedSandTablePatrol(features, &reason))
                    throw std::runtime_error("map cannot drive patrol: " + reason);
                map_ready = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (!map_ready)
            throw std::runtime_error("timed out waiting for a complete surveyed map revision");

        auto network = environment::makeSurveyedSandTableCooperativeRoadNetwork(
            options.slot_index, options.altitude_m);
        environment::RoadPatrolPlanner planner(network, options.speed_mps, 0.05);
        environment::CooperativePatrolAvoidance cooperative_avoidance(
            options.slot_index);
        core::UavState state;
        state.uav_id = options.uav_id;
        state.position = network.patrol_waypoints.front();
        state.timestamp_ms = communication::diagnosticsWallClockMs();
        std::cout << "[SAND-TABLE-PATROL] map complete; one-shot route ready"
                  << " waypoints=" << network.patrol_waypoints.size()
                  << " speed_mps=" << options.speed_mps
                  << " altitude_m=" << options.altitude_m
                  << " start_at_ms=" << options.start_at_ms << std::endl;

        while (!stopRequested(options) && options.start_at_ms != 0 &&
            communication::diagnosticsWallClockMs() < options.start_at_ms)
        {
            state.timestamp_ms = communication::diagnosticsWallClockMs();
            if (!endpoint.publishState(state))
                throw std::runtime_error("initial UAV_STATE publication failed");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        const auto started = std::chrono::steady_clock::now();
        auto previous = started;
        std::size_t logged_waypoint = planner.nextWaypointIndex();
        std::uint64_t logged_laps = 0;
        bool logged_complete = false;
        bool avoidance_logged = false;
        std::map<core::UavId, core::UavState> peers;
        core::TimestampMs last_position_log_ms = 0;
        bool publish_failed = false;
        while (!stopRequested(options))
        {
            const auto began = std::chrono::steady_clock::now();
            if (options.duration_ms != 0 &&
                std::chrono::duration_cast<std::chrono::milliseconds>(began - started).count() >=
                    static_cast<long long>(options.duration_ms))
                break;
            const double elapsed_s = std::max(0.001, std::min(0.25,
                std::chrono::duration<double>(began - previous).count()));
            previous = began;
            const auto guidance = planner.update(state.position);
            state.velocity = guidance.desired_velocity;
            const core::TimestampMs now = communication::diagnosticsWallClockMs();
            updatePeerStates(endpoint, options.uav_id, now, peers);
            std::vector<core::UavState> peer_states;
            peer_states.reserve(peers.size());
            for (const auto& peer : peers) peer_states.push_back(peer.second);
            const auto avoidance = cooperative_avoidance.update(
                state, peer_states, now);
            state.velocity.east_mps *= avoidance.speed_scale;
            state.velocity.north_mps *= avoidance.speed_scale;
            state.velocity.up_mps = 0.0;
            state.position.east_m += state.velocity.east_mps * elapsed_s;
            state.position.north_m += state.velocity.north_mps * elapsed_s;
            state.position.up_m = options.altitude_m;
            state.timestamp_ms = now;
            if (!endpoint.publishState(state))
            {
                publish_failed = true;
                break;
            }
            if (last_position_log_ms == 0 ||
                state.timestamp_ms >= last_position_log_ms + 1000)
            {
                last_position_log_ms = state.timestamp_ms;
                std::cout << "[SAND-TABLE-PATROL] x_north_m="
                          << state.position.north_m
                          << " y_east_m=" << state.position.east_m
                          << " speed_mps=" << std::hypot(
                              state.velocity.east_mps,
                              state.velocity.north_mps)
                          << " altitude_m=" << state.position.up_m
                          << " peer_count=" << peers.size()
                          << " avoiding=" << (avoidance.active ? 1 : 0) << std::endl;
            }
            if (avoidance.active && !avoidance_logged)
            {
                avoidance_logged = true;
                std::cout << "[SAND-TABLE-PATROL] DDS peer conflict; planar right-of-way yield"
                          << " priority_uav=" << avoidance.priority_peer_id << std::endl;
            }
            else if (!avoidance.active && avoidance_logged)
            {
                avoidance_logged = false;
                std::cout << "[SAND-TABLE-PATROL] planar route resumed" << std::endl;
            }
            if (guidance.waypoint_index != logged_waypoint ||
                guidance.completed_laps != logged_laps)
            {
                logged_waypoint = guidance.waypoint_index;
                logged_laps = guidance.completed_laps;
                std::cout << "[SAND-TABLE-PATROL] next_waypoint=" << logged_waypoint
                          << " completed_laps=" << logged_laps << std::endl;
            }
            if (guidance.mission_complete && !logged_complete)
            {
                logged_complete = true;
                std::cout << "[SAND-TABLE-PATROL] destination reached; holding"
                          << " uav=" << options.uav_id
                          << " slot=" << options.slot_index << std::endl;
            }
            std::this_thread::sleep_until(began + std::chrono::milliseconds(100));
        }

        endpoint.stop();
        if (publish_failed) throw std::runtime_error("UAV_STATE publication failed");
        std::cout << "[SAND-TABLE-PATROL] stopped mission_complete="
                  << (planner.missionComplete() ? 1 : 0) << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[SAND-TABLE-PATROL] " << error.what() << std::endl;
        printUsage();
        return 2;
    }
}
