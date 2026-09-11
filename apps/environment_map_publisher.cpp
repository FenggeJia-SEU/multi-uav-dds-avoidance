#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>

#include "multi_uav/communication/CommunicationDiagnostics.hpp"
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/environment/EnvironmentMapCatalog.hpp"
#include "multi_uav/environment/SandTableRoadNetwork.hpp"

namespace
{

std::atomic<bool> running(true);

struct Options
{
    std::uint32_t domain_id = 80;
    multi_uav::core::UavId source_id = 7001;
    std::uint32_t map_id = 1;
    std::uint32_t revision = multi_uav::environment::kSurveyedSandTableRevision;
    std::uint64_t interval_ms = 2000;
    std::uint64_t incident_seed = 0;
    bool once = false;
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

void waitUntilNextPublish(const Options& options)
{
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(options.interval_ms);
    while (!stopRequested(options) && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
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

void printUsage()
{
    std::cout
        << "Publish the surveyed sand-table map on DDS ENVIRONMENT_MAP.\n\n"
        << "Options:\n"
        << "  --domain-id <0..230>       DDS domain (default: 80)\n"
        << "  --source-id <uint32>       map publisher identity (default: 7001)\n"
        << "  --map-id <uint32>          map identity (default: 1)\n"
        << "  --revision <uint32>        immutable revision (default: 2)\n"
        << "  --interval-ms <500..60000> full-map repeat interval (default: 2000)\n"
        << "  --incident-seed <uint64>   add observer-only seeded fire ground truth\n"
        << "  --once                     publish one full revision and exit\n"
        << "  --stop-file <path>          optional managed graceful-stop marker\n"
        << "  --help                     show this help\n";
}

Options parseOptions(int argc, char** argv)
{
    Options options;
    for (int index = 1; index < argc; ++index)
    {
        const std::string argument(argv[index]);
        if (argument == "--help") { printUsage(); std::exit(0); }
        if (argument == "--once") { options.once = true; continue; }
        if (index + 1 >= argc) throw std::runtime_error("missing value for " + argument);
        const std::string value(argv[++index]);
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
        else if (argument == "--source-id")
        {
            if (parsed == 0 || parsed > std::numeric_limits<std::uint32_t>::max())
                throw std::runtime_error("--source-id must be a non-zero uint32");
            options.source_id = static_cast<multi_uav::core::UavId>(parsed);
        }
        else if (argument == "--map-id")
        {
            if (parsed == 0 || parsed > std::numeric_limits<std::uint32_t>::max())
                throw std::runtime_error("--map-id must be a non-zero uint32");
            options.map_id = static_cast<std::uint32_t>(parsed);
        }
        else if (argument == "--revision")
        {
            if (parsed < multi_uav::environment::kSurveyedSandTableRevision ||
                parsed > std::numeric_limits<std::uint32_t>::max())
                throw std::runtime_error("--revision must be an R2-or-newer uint32");
            options.revision = static_cast<std::uint32_t>(parsed);
        }
        else if (argument == "--interval-ms")
        {
            if (parsed < 500 || parsed > 60000)
                throw std::runtime_error("--interval-ms must be in [500, 60000]");
            options.interval_ms = parsed;
        }
        else if (argument == "--incident-seed")
        {
            if (parsed == 0) throw std::runtime_error("--incident-seed must be non-zero");
            options.incident_seed = parsed;
        }
        else throw std::runtime_error("unknown option: " + argument);
    }
    return options;
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        const Options options = parseOptions(argc, argv);
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);

        multi_uav::communication::ZrddsCommunication communication(options.domain_id);
        if (!communication.start(options.source_id))
        {
            std::cerr << "[ENVIRONMENT-MAP] failed to start ZRDDS" << std::endl;
            return 1;
        }

        // Give discovery a bounded warm-up. Repetition still handles late join.
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        const auto timestamp =
            multi_uav::communication::diagnosticsWallClockMs();
        const auto features = options.incident_seed == 0
            ? multi_uav::environment::makeSurveyedSandTableMap(
                options.source_id, options.map_id, options.revision, timestamp)
            : multi_uav::environment::makeSurveyedSandTableMapWithFireIncident(
                options.source_id, options.map_id, options.revision, timestamp,
                options.incident_seed);

        do
        {
            for (const auto& feature : features)
            {
                if (!communication.publishEnvironmentMapFeature(feature))
                {
                    std::cerr << "[ENVIRONMENT-MAP] publish failed for feature "
                              << feature.feature_id << std::endl;
                    communication.stop();
                    return 1;
                }
            }
            std::cout << "[ENVIRONMENT-MAP] source=" << options.source_id
                      << " map=" << options.map_id
                      << " revision=" << options.revision
                      << " features=" << features.size()
                      << " incident_seed=" << options.incident_seed << std::endl;
            if (!options.once && !stopRequested(options))
                waitUntilNextPublish(options);
        }
        while (!options.once && !stopRequested(options));

        communication.stop();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[ENVIRONMENT-MAP] " << error.what() << std::endl;
        printUsage();
        return 2;
    }
}
