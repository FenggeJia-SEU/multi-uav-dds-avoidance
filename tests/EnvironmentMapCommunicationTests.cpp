#include "multi_uav/environment/EnvironmentMapCatalog.hpp"
#include "multi_uav/communication/CommunicationDiagnostics.hpp"
#ifdef ENVIRONMENT_MAP_USE_ZRDDS
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "FormationProcessCommunication.hpp"
#else
#include "multi_uav/communication/MockCommunication.hpp"
#endif

#include <chrono>
#include <cmath>
#include <iostream>
#include <map>
#include <stdexcept>
#include <thread>

namespace core = multi_uav::core;
namespace communication = multi_uav::communication;
namespace environment = multi_uav::environment;

namespace
{

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

core::TimestampMs nowMs()
{
    return communication::diagnosticsWallClockMs();
}

void deliveryPause()
{
#ifdef ENVIRONMENT_MAP_USE_ZRDDS
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
#endif
}

bool sameFeature(const core::EnvironmentMapFeature& lhs,
                 const core::EnvironmentMapFeature& rhs)
{
    return lhs.source_id == rhs.source_id && lhs.map_id == rhs.map_id &&
        lhs.feature_id == rhs.feature_id && lhs.revision == rhs.revision &&
        lhs.feature_count == rhs.feature_count && lhs.type == rhs.type &&
        lhs.timestamp_ms == rhs.timestamp_ms && lhs.active == rhs.active &&
        lhs.center_east_m == rhs.center_east_m &&
        lhs.center_north_m == rhs.center_north_m &&
        lhs.base_up_m == rhs.base_up_m && lhs.heading_rad == rhs.heading_rad &&
        lhs.length_m == rhs.length_m && lhs.width_m == rhs.width_m &&
        lhs.height_m == rhs.height_m;
}

std::map<std::uint32_t, core::EnvironmentMapFeature> receiveRevision(
    communication::ICommunication& publisher,
    communication::ICommunication& receiver,
    const std::vector<core::EnvironmentMapFeature>& expected)
{
    std::map<std::uint32_t, core::EnvironmentMapFeature> received;
    for (int attempt = 0; attempt < 120 && received.size() < expected.size(); ++attempt)
    {
        for (const auto& feature : expected)
        {
            require(publisher.publishEnvironmentMapFeature(feature),
                "valid environment-map publication failed");
        }
        deliveryPause();
        for (const auto& feature : receiver.takeEnvironmentMapFeatures())
        {
            received[feature.feature_id] = feature;
        }
    }
    return received;
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
#ifdef ENVIRONMENT_MAP_USE_ZRDDS
        if (formation_test::workerMode(argc, argv))
        {
            communication::ZrddsCommunication endpoint(
                formation_test::workerDomain(argv));
            return formation_test::serveWorker(endpoint, argv);
        }
        formation_test::ProcessCommunication publisher(argv[0], 91);
        formation_test::ProcessCommunication receiver(argv[0], 91);
        formation_test::ProcessCommunication isolated(argv[0], 92);
#else
        (void)argc;
        (void)argv;
        communication::MockCommunication publisher;
        communication::MockCommunication receiver;
#endif

        require(publisher.start(7101), "environment-map publisher startup failed");
        require(receiver.start(7102), "environment-map receiver startup failed");
#ifdef ENVIRONMENT_MAP_USE_ZRDDS
        require(isolated.start(7103), "isolated environment-map receiver startup failed");
#endif

        const core::TimestampMs timestamp = nowMs();
        const auto revision1 = environment::makeSurveyedSandTableMap(7101, 1, 2, timestamp);
        require(revision1.size() == 16, "unexpected surveyed map feature count");

        auto invalid = revision1.front();
        invalid.source_id = 9999;
        require(!publisher.publishEnvironmentMapFeature(invalid),
            "publisher impersonated another map source");
        invalid = revision1.front();
        invalid.length_m = std::nan("");
        require(!publisher.publishEnvironmentMapFeature(invalid),
            "non-finite map geometry was accepted");

        const auto received1 = receiveRevision(publisher, receiver, revision1);
        require(received1.size() == revision1.size(),
            "complete environment-map revision was not delivered");
        for (const auto& expected : revision1)
        {
            const auto found = received1.find(expected.feature_id);
            require(found != received1.end() && sameFeature(found->second, expected),
                "environment-map wire fields differ");
        }

        // Repeated publication enables volatile late join but must not surface
        // duplicate business updates to an already synchronized receiver.
        for (const auto& feature : revision1)
        {
            require(publisher.publishEnvironmentMapFeature(feature),
                "duplicate map sample could not be written");
        }
        deliveryPause();
        require(receiver.takeEnvironmentMapFeatures().empty(),
            "duplicate immutable map revision reached the application");

        auto inconsistent = revision1.front();
        inconsistent.feature_id = 99;
        inconsistent.feature_count = 11;
        require(publisher.publishEnvironmentMapFeature(inconsistent),
            "valid wire sample with inconsistent revision metadata could not be written");
        deliveryPause();
        require(receiver.takeEnvironmentMapFeatures().empty(),
            "inconsistent metadata entered an immutable map revision");

        const auto revision2 = environment::makeSurveyedSandTableMap(
            7101, 1, 3, timestamp + 1);
        const auto received2 = receiveRevision(publisher, receiver, revision2);
        require(received2.size() == revision2.size(),
            "new environment-map revision was not delivered");

        require(publisher.publishEnvironmentMapFeature(revision1.front()),
            "old revision should remain a legal DDS write");
        deliveryPause();
        require(receiver.takeEnvironmentMapFeatures().empty(),
            "out-of-order map revision replaced the latest revision");

#ifdef ENVIRONMENT_MAP_USE_ZRDDS
        require(isolated.takeEnvironmentMapFeatures().empty(),
            "environment map crossed DDS domain boundary");
        const auto diagnostic = receiver.environmentMapDiagnostics();
        require(diagnostic.found && diagnostic.samples_total >= revision1.size() &&
            diagnostic.qos_configured && diagnostic.reliable &&
            diagnostic.volatile_durability && diagnostic.history_depth == 1 &&
            diagnostic.lifespan_ms == -1 && !diagnostic.qos_events_supported,
            "ENVIRONMENT_MAP diagnostics or QoS contract mismatch");

        publisher.requestProcessBoundaryExit();
        receiver.requestProcessBoundaryExit();
        isolated.requestProcessBoundaryExit();
        publisher.finishProcessBoundaryExit();
        receiver.finishProcessBoundaryExit();
        isolated.finishProcessBoundaryExit();
#else
        receiver.stop();
        require(receiver.start(7102), "map receiver restart failed");
        require(publisher.publishEnvironmentMapFeature(revision1.front()),
            "baseline revision republish after receiver restart failed");
        require(receiver.takeEnvironmentMapFeatures().size() == 1,
            "receiver restart did not reset map revision baseline");
        publisher.stop();
        receiver.stop();
#endif

        std::cout << "Environment map catalog, validation, revision filtering and transport passed"
#ifdef ENVIRONMENT_MAP_USE_ZRDDS
                  << " (native ZRDDS, domains 91/92)"
#else
                  << " (Mock)"
#endif
                  << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[ENVIRONMENT-MAP-FAIL] " << error.what() << std::endl;
        return 1;
    }
}
