#include "multi_uav/platform/RealUavUdpObjectDetectionIngress.hpp"

#include <cstdlib>
#include <iostream>
#include <string>

#include "multi_uav/communication/MockCommunication.hpp"

namespace
{
using multi_uav::communication::MockCommunication;
using multi_uav::platform::RealUavUdpObjectDetectionIngress;
using multi_uav::platform::RealUavUdpObjectDetectionIngressConfig;
using multi_uav::platform::RealUavUdpObjectDetectionIngressStatus;

void require(bool value, const char* message)
{
    if (!value) { std::cerr << "[FAIL] " << message << std::endl; std::exit(1); }
}

RealUavUdpObjectDetectionIngressStatus process(
    RealUavUdpObjectDetectionIngress& ingress,
    const std::string& packet,
    multi_uav::core::TimestampMs now)
{
    return ingress.processDatagram(packet.data(), packet.size(), now);
}
}

int main()
{
    MockCommunication publisher;
    MockCommunication receiver;
    require(publisher.start(3) && receiver.start(99), "start mock endpoints");
    RealUavUdpObjectDetectionIngressConfig config;
    config.expected_source_id = 3;
    config.max_detection_age_ms = 1000;
    config.max_future_skew_ms = 100;
    RealUavUdpObjectDetectionIngress ingress(config, publisher);

    const std::string first =
        "OBJECT_DETECTION_V1,3,7,1700000000000,0,2,1,0.92,0.4,0.5,0.2,0.3,-1";
    const std::string second =
        "OBJECT_DETECTION_V1,3,7,1700000000000,1,2,2,0.88,0.6,0.5,0.1,0.2,2.5";
    require(process(ingress, first, 1700000000100) ==
        RealUavUdpObjectDetectionIngressStatus::Accepted, "first box accepted");
    require(process(ingress, second, 1700000000100) ==
        RealUavUdpObjectDetectionIngressStatus::Accepted, "second box accepted");
    const auto detections = receiver.takeObjectDetections();
    require(detections.size() == 2 && detections[0].source_id == 3 &&
        detections[1].detection_index == 1 &&
        detections[0].valid_until_ms == 1700000000600ULL,
        "exact frame published");
    require(process(ingress, second, 1700000000100) ==
        RealUavUdpObjectDetectionIngressStatus::OutOfOrderFrame,
        "duplicate box rejected");
    require(process(ingress,
        "OBJECT_DETECTION_V1,4,8,1700000000200,0,0,0,0,0,0,0,0,-1",
        1700000000200) == RealUavUdpObjectDetectionIngressStatus::UnexpectedSourceId,
        "wrong source rejected");
    require(process(ingress,
        "OBJECT_DETECTION_V1,3,8,1699999998999,0,0,0,0,0,0,0,0,-1",
        1700000000000) == RealUavUdpObjectDetectionIngressStatus::StaleTimestamp,
        "stale frame rejected");
    require(process(ingress,
        "OBJECT_DETECTION_V1,3,8,1700000000201,0,0,0,0,0,0,0,0,-1",
        1700000000100) == RealUavUdpObjectDetectionIngressStatus::FutureTimestamp,
        "future frame rejected");
    require(process(ingress,
        "OBJECT_DETECTION_V1,3,8,1700000000100,0,0,0,0,0,0,0,0,-1",
        1700000000100) == RealUavUdpObjectDetectionIngressStatus::Accepted,
        "empty frame accepted");
    require(process(ingress,
        "OBJECT_DETECTION_V1,3,9,1700000000100,1,2,2,0.88,0.6,0.5,0.1,0.2,2.5",
        1700000000100) == RealUavUdpObjectDetectionIngressStatus::Accepted,
        "reordered second box accepted first");
    require(process(ingress,
        "OBJECT_DETECTION_V1,3,9,1700000000100,0,2,1,0.92,0.4,0.5,0.2,0.3,-1",
        1700000000100) == RealUavUdpObjectDetectionIngressStatus::Accepted,
        "reordered first box accepted second");
    require(process(ingress,
        "OBJECT_DETECTION_V1,3,9,1700000000100,0,2,1,0.92,0.4,0.5,0.2,0.3,-1",
        1700000000100) == RealUavUdpObjectDetectionIngressStatus::OutOfOrderFrame,
        "reordered duplicate rejected");
    std::cout << "[PASS] real UAV UDP object-detection ingress tests" << std::endl;
    return 0;
}
