#pragma once

#include <cstdint>
#include <vector>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace vision
{

struct VisionFrame
{
    std::uint64_t frame_id = 0;
    core::TimestampMs capture_timestamp_ms = 0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::uint32_t channels = 0;
    std::vector<std::uint8_t> pixels;
};

struct DetectionCandidate
{
    std::uint32_t class_id = 0;
    double confidence = 0.0;
    double center_x_norm = 0.0;
    double center_y_norm = 0.0;
    double width_norm = 0.0;
    double height_norm = 0.0;
    double range_m = -1.0;
};

/** Adapter boundary for YOLO, segmentation or deterministic test backends. */
class IObjectDetector
{
public:
    virtual ~IObjectDetector() = default;
    virtual bool detect(const VisionFrame& frame,
                        std::vector<DetectionCandidate>& output) = 0;
};

} // namespace vision
} // namespace multi_uav
