#include "multi_uav/vision/VisionNode.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace multi_uav
{
namespace vision
{

VisionNode::VisionNode(VisionNodeConfig config,
                       IObjectDetector& detector,
                       communication::ICommunication& communication)
    : config_(config), detector_(detector), communication_(communication)
{
    if (config_.source_id == 0 || config_.detection_lifetime_ms == 0 ||
        config_.detection_lifetime_ms > core::kMaxObjectDetectionLifetimeMs ||
        config_.max_detections_per_frame == 0 ||
        config_.max_detections_per_frame > core::kMaxObjectDetectionsPerFrame ||
        config_.max_frame_bytes == 0)
    {
        throw std::invalid_argument("invalid VisionNode configuration");
    }
}

bool VisionNode::validFrame(const VisionFrame& frame) const
{
    if (frame.frame_id == 0 || frame.capture_timestamp_ms == 0 ||
        frame.width == 0 || frame.height == 0 ||
        frame.channels == 0 || frame.channels > 4)
    {
        return false;
    }

    if (frame.capture_timestamp_ms >
        (std::numeric_limits<core::TimestampMs>::max)() -
            config_.detection_lifetime_ms)
    {
        return false;
    }

    const std::uint64_t maximum =
        (std::numeric_limits<std::uint64_t>::max)();
    std::uint64_t pixels = frame.width;
    if (frame.height > maximum / pixels) return false;
    pixels *= frame.height;
    if (frame.channels > maximum / pixels) return false;
    pixels *= frame.channels;
    return pixels <= config_.max_frame_bytes &&
        pixels == frame.pixels.size();
}

bool VisionNode::validCandidate(const DetectionCandidate& candidate) const
{
    core::ObjectDetection detection;
    detection.source_id = config_.source_id;
    detection.detection_index = 0;
    detection.frame_id = 1;
    detection.detection_count = 1;
    detection.capture_timestamp_ms = 1;
    detection.valid_until_ms = 2;
    detection.class_id = candidate.class_id;
    detection.confidence = candidate.confidence;
    detection.center_x_norm = candidate.center_x_norm;
    detection.center_y_norm = candidate.center_y_norm;
    detection.width_norm = candidate.width_norm;
    detection.height_norm = candidate.height_norm;
    detection.range_m = candidate.range_m;
    return core::validObjectDetection(detection);
}

VisionNodeResult VisionNode::processFrame(const VisionFrame& frame)
{
    VisionNodeResult result;
    result.frame_id = frame.frame_id;
    if (!validFrame(frame))
    {
        result.status = VisionNodeStatus::INVALID_FRAME;
        return result;
    }
    if (frame.frame_id <= last_published_frame_id_)
    {
        result.status = VisionNodeStatus::OUT_OF_ORDER_FRAME;
        return result;
    }

    std::vector<DetectionCandidate> candidates;
    if (!detector_.detect(frame, candidates))
    {
        result.status = VisionNodeStatus::INFERENCE_FAILED;
        return result;
    }
    if (candidates.size() > config_.max_detections_per_frame)
    {
        result.status = VisionNodeStatus::TOO_MANY_DETECTIONS;
        return result;
    }
    for (const auto& candidate : candidates)
    {
        if (!validCandidate(candidate))
        {
            result.status = VisionNodeStatus::INVALID_DETECTION;
            return result;
        }
    }

    result.detection_count = static_cast<std::uint32_t>(candidates.size());
    const core::TimestampMs valid_until = frame.capture_timestamp_ms +
        config_.detection_lifetime_ms;
    const std::size_t sample_count = candidates.empty() ? 1u : candidates.size();
    for (std::size_t index = 0; index < sample_count; ++index)
    {
        core::ObjectDetection detection;
        detection.source_id = config_.source_id;
        detection.detection_index = static_cast<std::uint32_t>(index);
        detection.frame_id = frame.frame_id;
        detection.detection_count = result.detection_count;
        detection.capture_timestamp_ms = frame.capture_timestamp_ms;
        detection.valid_until_ms = valid_until;
        if (!candidates.empty())
        {
            const DetectionCandidate& candidate = candidates[index];
            detection.class_id = candidate.class_id;
            detection.confidence = candidate.confidence;
            detection.center_x_norm = candidate.center_x_norm;
            detection.center_y_norm = candidate.center_y_norm;
            detection.width_norm = candidate.width_norm;
            detection.height_norm = candidate.height_norm;
            detection.range_m = candidate.range_m;
        }
        if (!communication_.publishObjectDetection(detection))
        {
            result.status = VisionNodeStatus::PUBLISH_FAILED;
            return result;
        }
        ++result.published_samples;
    }

    last_published_frame_id_ = frame.frame_id;
    result.status = VisionNodeStatus::PUBLISHED;
    return result;
}

void VisionNode::reset()
{
    last_published_frame_id_ = 0;
}

} // namespace vision
} // namespace multi_uav
