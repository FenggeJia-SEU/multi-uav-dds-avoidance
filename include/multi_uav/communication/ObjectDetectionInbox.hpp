#pragma once

#include <map>
#include <utility>
#include <vector>

#include "multi_uav/core/ObjectDetection.hpp"

namespace multi_uav
{
namespace communication
{

/** Reassembles flat DDS samples into complete latest-per-source frames. */
class ObjectDetectionInbox
{
public:
    bool enqueue(const core::ObjectDetection& detection)
    {
        if (!core::validObjectDetection(detection))
        {
            return false;
        }

        auto found = sources_.find(detection.source_id);
        if (found == sources_.end())
        {
            if (sources_.size() >= core::kMaxObjectDetectionSources)
                return false;
            found = sources_.emplace(
                detection.source_id, SourceState()).first;
        }
        SourceState& state = found->second;
        if (detection.frame_id < state.frame_id)
        {
            return false;
        }
        if (detection.frame_id > state.frame_id)
        {
            state = SourceState();
            state.frame_id = detection.frame_id;
            state.detection_count = detection.detection_count;
            state.capture_timestamp_ms = detection.capture_timestamp_ms;
            state.valid_until_ms = detection.valid_until_ms;
        }
        else if (detection.detection_count != state.detection_count ||
                 detection.capture_timestamp_ms != state.capture_timestamp_ms ||
                 detection.valid_until_ms != state.valid_until_ms)
        {
            return false;
        }

        if (!state.samples.emplace(detection.detection_index, detection).second)
        {
            return false;
        }

        const std::size_t expected = state.detection_count == 0
            ? 1u : static_cast<std::size_t>(state.detection_count);
        if (state.samples.size() == expected)
        {
            std::vector<core::ObjectDetection> frame;
            frame.reserve(expected);
            for (const auto& sample : state.samples)
            {
                frame.push_back(sample.second);
            }
            pending_[detection.source_id] = std::move(frame);
        }
        return true;
    }

    std::vector<core::ObjectDetection> take()
    {
        std::vector<core::ObjectDetection> result;
        for (const auto& source : pending_)
        {
            result.insert(result.end(), source.second.begin(), source.second.end());
        }
        pending_.clear();
        return result;
    }

    void reset()
    {
        sources_.clear();
        pending_.clear();
    }

private:
    struct SourceState
    {
        std::uint64_t frame_id = 0;
        std::uint32_t detection_count = 0;
        core::TimestampMs capture_timestamp_ms = 0;
        core::TimestampMs valid_until_ms = 0;
        std::map<std::uint32_t, core::ObjectDetection> samples;
    };

    std::map<core::UavId, SourceState> sources_;
    std::map<core::UavId, std::vector<core::ObjectDetection>> pending_;
};

} // namespace communication
} // namespace multi_uav
