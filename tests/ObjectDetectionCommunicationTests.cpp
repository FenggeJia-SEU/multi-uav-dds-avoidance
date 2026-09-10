#include "multi_uav/communication/CommunicationDiagnostics.hpp"
#ifdef OBJECT_DETECTION_USE_ZRDDS
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "FormationProcessCommunication.hpp"
#else
#include "multi_uav/communication/MockCommunication.hpp"
#endif

#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace communication = multi_uav::communication;
namespace core = multi_uav::core;

namespace
{

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

core::ObjectDetection detection(std::uint64_t frame_id,
                                std::uint32_t index,
                                std::uint32_t count)
{
    core::ObjectDetection value;
    value.source_id = 7301;
    value.detection_index = index;
    value.frame_id = frame_id;
    value.detection_count = count;
    value.capture_timestamp_ms = 10000 + frame_id;
    value.valid_until_ms = value.capture_timestamp_ms + 750;
    if (count != 0)
    {
        value.class_id = 7 + index;
        value.confidence = 0.8 + index * 0.05;
        value.center_x_norm = 0.3 + index * 0.3;
        value.center_y_norm = 0.5;
        value.width_norm = 0.2;
        value.height_norm = 0.3;
        value.range_m = index == 0 ? 2.5 : -1.0;
    }
    return value;
}

void deliveryPause()
{
#ifdef OBJECT_DETECTION_USE_ZRDDS
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
#endif
}

std::vector<core::ObjectDetection> receiveFrame(
    communication::ICommunication& publisher,
    communication::ICommunication& receiver,
    const std::vector<core::ObjectDetection>& expected)
{
    for (int attempt = 0; attempt < 120; ++attempt)
    {
        for (const auto& value : expected)
            require(publisher.publishObjectDetection(value),
                "valid object-detection publication failed");
        deliveryPause();
        const auto received = receiver.takeObjectDetections();
        if (!received.empty()) return received;
    }
    return {};
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
#ifdef OBJECT_DETECTION_USE_ZRDDS
        if (formation_test::workerMode(argc, argv))
        {
            communication::ZrddsCommunication endpoint(
                formation_test::workerDomain(argv));
            return formation_test::serveWorker(endpoint, argv);
        }
        formation_test::ProcessCommunication publisher(argv[0], 94);
        formation_test::ProcessCommunication receiver(argv[0], 94);
        formation_test::ProcessCommunication isolated(argv[0], 95);
#else
        (void)argc;
        (void)argv;
        communication::MockCommunication publisher;
        communication::MockCommunication receiver;
#endif
        require(publisher.start(7301), "publisher start failed");
        require(receiver.start(7302), "receiver start failed");
#ifdef OBJECT_DETECTION_USE_ZRDDS
        require(isolated.start(7303), "isolated receiver start failed");
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
#endif

        auto invalid = detection(1, 0, 1);
        invalid.source_id = 9999;
        require(!publisher.publishObjectDetection(invalid),
            "publisher impersonated another vision source");
        invalid = detection(1, 0, 1);
        invalid.confidence = std::nan("");
        require(!publisher.publishObjectDetection(invalid),
            "non-finite confidence was accepted");

        const auto first = detection(10, 0, 2);
        const auto second = detection(10, 1, 2);
        require(publisher.publishObjectDetection(first), "first frame sample publish failed");
        deliveryPause();
        require(receiver.takeObjectDetections().empty(),
            "incomplete detection frame reached application");
        const auto frame = receiveFrame(publisher, receiver, {first, second});
        require(frame.size() == 2 && frame[0].detection_index == 0 &&
            frame[1].detection_index == 1 && frame[0].frame_id == 10,
            "complete frame was not atomically delivered");

        require(publisher.publishObjectDetection(first),
            "duplicate legal wire sample could not be published");
        deliveryPause();
        require(receiver.takeObjectDetections().empty(),
            "duplicate frame reached application");

        require(publisher.publishObjectDetection(detection(11, 0, 2)),
            "new partial frame publish failed");
        deliveryPause();
        const auto replacement = receiveFrame(
            publisher, receiver, {detection(12, 0, 1)});
        require(replacement.size() == 1 && replacement[0].frame_id == 12,
            "newer complete frame did not replace incomplete frame");
        require(publisher.publishObjectDetection(detection(11, 1, 2)),
            "old frame remained a legal transport write");
        deliveryPause();
        require(receiver.takeObjectDetections().empty(),
            "out-of-order frame replaced latest source frame");

        const auto empty = detection(13, 0, 0);
        require(core::validObjectDetection(empty),
            "empty frame marker publish failed");
        const auto empty_received = receiveFrame(publisher, receiver, {empty});
        require(empty_received.size() == 1 &&
            core::isEmptyObjectDetectionFrame(empty_received[0]),
            "empty frame marker was lost");
        require(core::freshObjectDetection(empty, empty.capture_timestamp_ms) &&
            !core::freshObjectDetection(empty, empty.valid_until_ms),
            "detection expiration boundary is not exclusive");

#ifdef OBJECT_DETECTION_USE_ZRDDS
        require(isolated.takeObjectDetections().empty(),
            "object detection crossed DDS domain boundary");
        const auto diagnostic = receiver.objectDetectionDiagnostics();
        require(diagnostic.found && diagnostic.samples_total >= 4 &&
            diagnostic.qos_configured && diagnostic.reliable &&
            diagnostic.volatile_durability && diagnostic.history_depth == 4 &&
            diagnostic.lifespan_ms == 5000 && !diagnostic.qos_events_supported,
            "OBJECT_DETECTION diagnostics or QoS contract mismatch");

        publisher.requestProcessBoundaryExit();
        receiver.requestProcessBoundaryExit();
        isolated.requestProcessBoundaryExit();
        publisher.finishProcessBoundaryExit();
        receiver.finishProcessBoundaryExit();
        isolated.finishProcessBoundaryExit();
#else
        receiver.stop();
        require(receiver.start(7302), "receiver restart failed");
        require(publisher.publishObjectDetection(detection(1, 0, 1)),
            "low frame id publish after restart failed");
        require(receiver.takeObjectDetections().size() == 1,
            "receiver restart did not reset frame baseline");

        publisher.stop();
        receiver.stop();
#endif
        std::cout << "OBJECT_DETECTION validation and atomic frame assembly passed"
#ifdef OBJECT_DETECTION_USE_ZRDDS
                  << " (native ZRDDS, domains 94/95)"
#else
                  << " (Mock)"
#endif
                  << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[OBJECT-DETECTION-FAIL] " << error.what() << std::endl;
        return 1;
    }
}
