#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/vision/VisionNode.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace communication = multi_uav::communication;
namespace core = multi_uav::core;
namespace vision = multi_uav::vision;

namespace
{

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

class FakeDetector final : public vision::IObjectDetector
{
public:
    bool succeed = true;
    std::vector<vision::DetectionCandidate> candidates;

    bool detect(const vision::VisionFrame&,
                std::vector<vision::DetectionCandidate>& output) override
    {
        output = candidates;
        return succeed;
    }
};

vision::VisionFrame frame(std::uint64_t id, core::TimestampMs timestamp)
{
    vision::VisionFrame value;
    value.frame_id = id;
    value.capture_timestamp_ms = timestamp;
    value.width = 2;
    value.height = 2;
    value.channels = 3;
    value.pixels.assign(12, 42);
    return value;
}

vision::DetectionCandidate candidate(std::uint32_t class_id, double center)
{
    vision::DetectionCandidate value;
    value.class_id = class_id;
    value.confidence = 0.9;
    value.center_x_norm = center;
    value.center_y_norm = 0.5;
    value.width_norm = 0.2;
    value.height_norm = 0.4;
    value.range_m = class_id == 7 ? 2.5 : -1.0;
    return value;
}

} // namespace

int main()
{
    try
    {
        communication::MockCommunication publisher;
        communication::MockCommunication receiver;
        require(publisher.start(7301), "publisher start failed");
        require(receiver.start(7302), "receiver start failed");

        FakeDetector detector;
        detector.candidates = {candidate(7, 0.25), candidate(11, 0.7)};
        vision::VisionNodeConfig config;
        config.source_id = 7301;
        config.detection_lifetime_ms = 750;
        vision::VisionNode node(config, detector, publisher);

        const auto first = node.processFrame(frame(10, 10000));
        require(first.published() && first.detection_count == 2 &&
            first.published_samples == 2, "two-object frame was not published");
        const auto received = receiver.takeObjectDetections();
        require(received.size() == 2 && received[0].detection_index == 0 &&
            received[1].detection_index == 1 && received[0].class_id == 7 &&
            received[1].class_id == 11 && received[0].range_m == 2.5 &&
            received[0].valid_until_ms == 10750,
            "published detection fields differ");

        require(node.processFrame(frame(10, 10001)).status ==
            vision::VisionNodeStatus::OUT_OF_ORDER_FRAME,
            "duplicate frame id was accepted");
        require(receiver.takeObjectDetections().empty(),
            "duplicate frame reached receiver");

        detector.candidates.clear();
        const auto empty = node.processFrame(frame(11, 10100));
        const auto empty_received = receiver.takeObjectDetections();
        require(empty.published() && empty.detection_count == 0 &&
            empty.published_samples == 1 && empty_received.size() == 1 &&
            core::isEmptyObjectDetectionFrame(empty_received.front()),
            "empty frame marker was not delivered");

        detector.candidates = {candidate(7, 0.02)};
        require(node.processFrame(frame(12, 10200)).status ==
            vision::VisionNodeStatus::INVALID_DETECTION,
            "out-of-image bounding box was accepted");
        require(receiver.takeObjectDetections().empty(),
            "invalid detection was partially published");

        detector.succeed = false;
        require(node.processFrame(frame(12, 10200)).status ==
            vision::VisionNodeStatus::INFERENCE_FAILED,
            "inference failure was hidden");
        detector.succeed = true;

        auto invalid_frame = frame(12, 10200);
        invalid_frame.pixels.pop_back();
        require(node.processFrame(invalid_frame).status ==
            vision::VisionNodeStatus::INVALID_FRAME,
            "truncated pixel frame was accepted");

        auto overflowing_frame = frame(12, 10200);
        overflowing_frame.width = (std::numeric_limits<std::uint32_t>::max)();
        overflowing_frame.height = (std::numeric_limits<std::uint32_t>::max)();
        overflowing_frame.channels = 4;
        overflowing_frame.pixels.clear();
        require(node.processFrame(overflowing_frame).status ==
            vision::VisionNodeStatus::INVALID_FRAME,
            "overflowing frame dimensions were accepted");

        auto overflowing_timestamp = frame(
            12, (std::numeric_limits<core::TimestampMs>::max)());
        require(node.processFrame(overflowing_timestamp).status ==
            vision::VisionNodeStatus::INVALID_FRAME,
            "overflowing detection expiration was accepted");

        node.reset();
        detector.candidates = {candidate(3, 0.5)};
        require(node.processFrame(frame(1, 11000)).published(),
            "reset did not clear frame-id baseline");

        bool rejected_config = false;
        try
        {
            vision::VisionNodeConfig invalid_config;
            invalid_config.source_id = 0;
            vision::VisionNode invalid(invalid_config, detector, publisher);
            (void)invalid;
        }
        catch (const std::invalid_argument&)
        {
            rejected_config = true;
        }
        require(rejected_config, "invalid VisionNode configuration was accepted");

        publisher.stop();
        receiver.stop();
        std::cout << "VisionNode validation, inference boundary and DDS publication passed"
                  << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[VISION-NODE-FAIL] " << error.what() << std::endl;
        return 1;
    }
}
