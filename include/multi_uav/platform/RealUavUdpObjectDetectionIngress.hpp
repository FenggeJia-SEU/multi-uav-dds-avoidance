#pragma once

#include <cstddef>
#include <cstdint>
#include <set>

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/core/ObjectDetection.hpp"

namespace multi_uav
{
namespace platform
{

constexpr std::size_t kRealUavUdpObjectDetectionMaxPacketBytes = 768;

enum class RealUavUdpObjectDetectionIngressStatus : std::uint8_t
{
    Accepted = 0,
    EmptyPacket,
    PacketTooLarge,
    EmbeddedNull,
    UnsupportedVersion,
    InvalidFieldCount,
    InvalidValue,
    UnexpectedSourceId,
    StaleTimestamp,
    FutureTimestamp,
    OutOfOrderFrame,
    PublishFailed
};

const char* toString(RealUavUdpObjectDetectionIngressStatus status);

struct RealUavUdpObjectDetectionIngressConfig
{
    core::UavId expected_source_id = 0;
    core::TimestampMs detection_lifetime_ms = 600;
    core::TimestampMs max_detection_age_ms = 1000;
    core::TimestampMs max_future_skew_ms = 250;
};

/**
 * Validates Raspberry-Pi YOLO output before publishing OBJECT_DETECTION.
 *
 * Wire format (ASCII CSV, one datagram per box):
 * OBJECT_DETECTION_V1,source_id,frame_id,capture_timestamp_ms,
 * detection_index,detection_count,class_id,confidence,
 * center_x_norm,center_y_norm,width_norm,height_norm,range_m
 *
 * A zero-count frame uses one marker with zero box/class/confidence fields and
 * range_m=-1. UDP boxes may arrive in any order; duplicate indices, older
 * frames and inconsistent detection counts are rejected.
 */
class RealUavUdpObjectDetectionIngress
{
public:
    RealUavUdpObjectDetectionIngress(
        const RealUavUdpObjectDetectionIngressConfig& config,
        communication::ICommunication& communication);

    RealUavUdpObjectDetectionIngressStatus processDatagram(
        const char* data,
        std::size_t size,
        core::TimestampMs now_ms);

    void reset();

private:
    RealUavUdpObjectDetectionIngressConfig config_;
    communication::ICommunication& communication_;
    std::uint64_t current_frame_id_ = 0;
    std::uint32_t current_detection_count_ = 0;
    std::set<std::uint32_t> received_detection_indices_;
};

} // namespace platform
} // namespace multi_uav
