#pragma once

#include <cstddef>
#include <cstdint>

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/vision/IObjectDetector.hpp"

namespace multi_uav
{
namespace vision
{

struct VisionNodeConfig
{
    core::UavId source_id = 0;
    core::TimestampMs detection_lifetime_ms = 750;
    std::uint32_t max_detections_per_frame = 64;
    std::size_t max_frame_bytes = 32u * 1024u * 1024u;
};

enum class VisionNodeStatus
{
    PUBLISHED,
    INVALID_FRAME,
    OUT_OF_ORDER_FRAME,
    INFERENCE_FAILED,
    INVALID_DETECTION,
    TOO_MANY_DETECTIONS,
    PUBLISH_FAILED
};

struct VisionNodeResult
{
    VisionNodeStatus status = VisionNodeStatus::INVALID_FRAME;
    std::uint64_t frame_id = 0;
    std::uint32_t detection_count = 0;
    std::uint32_t published_samples = 0;

    bool published() const { return status == VisionNodeStatus::PUBLISHED; }
};

/** Runs one injected inference backend and publishes an atomic DDS frame. */
class VisionNode
{
public:
    VisionNode(VisionNodeConfig config,
               IObjectDetector& detector,
               communication::ICommunication& communication);

    VisionNodeResult processFrame(const VisionFrame& frame);
    void reset();
    const VisionNodeConfig& config() const { return config_; }

private:
    bool validFrame(const VisionFrame& frame) const;
    bool validCandidate(const DetectionCandidate& candidate) const;

    VisionNodeConfig config_;
    IObjectDetector& detector_;
    communication::ICommunication& communication_;
    std::uint64_t last_published_frame_id_ = 0;
};

} // namespace vision
} // namespace multi_uav
