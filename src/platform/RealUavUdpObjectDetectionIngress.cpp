#include "multi_uav/platform/RealUavUdpObjectDetectionIngress.hpp"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace multi_uav
{
namespace platform
{
namespace
{

std::string trim(const std::string& value)
{
    const char* whitespace = " \t\r\n";
    const std::size_t begin = value.find_first_not_of(whitespace);
    if (begin == std::string::npos) return std::string();
    const std::size_t end = value.find_last_not_of(whitespace);
    return value.substr(begin, end - begin + 1);
}

std::vector<std::string> split(const std::string& packet)
{
    std::vector<std::string> fields;
    std::size_t begin = 0;
    for (std::size_t index = 0; index <= packet.size(); ++index)
    {
        if (index == packet.size() || packet[index] == ',')
        {
            fields.push_back(trim(packet.substr(begin, index - begin)));
            begin = index + 1;
        }
    }
    return fields;
}

bool unsigned64(const std::string& text, std::uint64_t& output)
{
    if (text.empty() || text[0] == '-' || text[0] == '+') return false;
    errno = 0;
    char* end = nullptr;
    const unsigned long long value = std::strtoull(text.c_str(), &end, 10);
    if (errno == ERANGE || end == text.c_str() || end == nullptr || *end != '\0')
        return false;
    output = static_cast<std::uint64_t>(value);
    return true;
}

bool finiteDouble(const std::string& text, double& output)
{
    if (text.empty()) return false;
    errno = 0;
    char* end = nullptr;
    output = std::strtod(text.c_str(), &end);
    return errno != ERANGE && end != text.c_str() && end != nullptr &&
        *end == '\0' && std::isfinite(output);
}

bool uint32(const std::string& text, std::uint32_t& output)
{
    std::uint64_t parsed = 0;
    if (!unsigned64(text, parsed) ||
        parsed > (std::numeric_limits<std::uint32_t>::max)()) return false;
    output = static_cast<std::uint32_t>(parsed);
    return true;
}

RealUavUdpObjectDetectionIngressStatus parse(
    const char* data,
    std::size_t size,
    core::TimestampMs lifetime_ms,
    core::ObjectDetection& output)
{
    if (data == nullptr || size == 0)
        return RealUavUdpObjectDetectionIngressStatus::EmptyPacket;
    if (size > kRealUavUdpObjectDetectionMaxPacketBytes)
        return RealUavUdpObjectDetectionIngressStatus::PacketTooLarge;
    const std::string packet = trim(std::string(data, size));
    if (packet.empty()) return RealUavUdpObjectDetectionIngressStatus::EmptyPacket;
    if (packet.find('\0') != std::string::npos)
        return RealUavUdpObjectDetectionIngressStatus::EmbeddedNull;
    const std::vector<std::string> fields = split(packet);
    if (fields.empty() || fields[0] != "OBJECT_DETECTION_V1")
        return RealUavUdpObjectDetectionIngressStatus::UnsupportedVersion;
    if (fields.size() != 13)
        return RealUavUdpObjectDetectionIngressStatus::InvalidFieldCount;

    std::uint64_t source_id = 0;
    std::uint64_t frame_id = 0;
    std::uint64_t capture_ms = 0;
    core::ObjectDetection value;
    if (!unsigned64(fields[1], source_id) || source_id == 0 ||
        source_id > (std::numeric_limits<core::UavId>::max)() ||
        !unsigned64(fields[2], frame_id) || frame_id == 0 ||
        !unsigned64(fields[3], capture_ms) || capture_ms == 0 ||
        capture_ms > (std::numeric_limits<core::TimestampMs>::max)() - lifetime_ms ||
        !uint32(fields[4], value.detection_index) ||
        !uint32(fields[5], value.detection_count) ||
        !uint32(fields[6], value.class_id) ||
        !finiteDouble(fields[7], value.confidence) ||
        !finiteDouble(fields[8], value.center_x_norm) ||
        !finiteDouble(fields[9], value.center_y_norm) ||
        !finiteDouble(fields[10], value.width_norm) ||
        !finiteDouble(fields[11], value.height_norm) ||
        !finiteDouble(fields[12], value.range_m))
        return RealUavUdpObjectDetectionIngressStatus::InvalidValue;
    value.source_id = static_cast<core::UavId>(source_id);
    value.frame_id = frame_id;
    value.capture_timestamp_ms = capture_ms;
    value.valid_until_ms = capture_ms + lifetime_ms;
    if (!core::validObjectDetection(value))
        return RealUavUdpObjectDetectionIngressStatus::InvalidValue;
    output = value;
    return RealUavUdpObjectDetectionIngressStatus::Accepted;
}

} // namespace

const char* toString(RealUavUdpObjectDetectionIngressStatus status)
{
    switch (status)
    {
    case RealUavUdpObjectDetectionIngressStatus::Accepted: return "accepted";
    case RealUavUdpObjectDetectionIngressStatus::EmptyPacket: return "empty_packet";
    case RealUavUdpObjectDetectionIngressStatus::PacketTooLarge: return "packet_too_large";
    case RealUavUdpObjectDetectionIngressStatus::EmbeddedNull: return "embedded_null";
    case RealUavUdpObjectDetectionIngressStatus::UnsupportedVersion: return "unsupported_version";
    case RealUavUdpObjectDetectionIngressStatus::InvalidFieldCount: return "invalid_field_count";
    case RealUavUdpObjectDetectionIngressStatus::InvalidValue: return "invalid_value";
    case RealUavUdpObjectDetectionIngressStatus::UnexpectedSourceId: return "unexpected_source_id";
    case RealUavUdpObjectDetectionIngressStatus::StaleTimestamp: return "stale_timestamp";
    case RealUavUdpObjectDetectionIngressStatus::FutureTimestamp: return "future_timestamp";
    case RealUavUdpObjectDetectionIngressStatus::OutOfOrderFrame: return "out_of_order_frame";
    case RealUavUdpObjectDetectionIngressStatus::PublishFailed: return "publish_failed";
    default: return "unknown";
    }
}

RealUavUdpObjectDetectionIngress::RealUavUdpObjectDetectionIngress(
    const RealUavUdpObjectDetectionIngressConfig& config,
    communication::ICommunication& communication)
    : config_(config), communication_(communication)
{
    if (config_.expected_source_id == 0 ||
        config_.detection_lifetime_ms == 0 ||
        config_.detection_lifetime_ms > core::kMaxObjectDetectionLifetimeMs)
        throw std::invalid_argument("invalid real-UAV detection ingress configuration");
}

RealUavUdpObjectDetectionIngressStatus
RealUavUdpObjectDetectionIngress::processDatagram(
    const char* data,
    std::size_t size,
    core::TimestampMs now_ms)
{
    core::ObjectDetection detection;
    const RealUavUdpObjectDetectionIngressStatus status = parse(
        data, size, config_.detection_lifetime_ms, detection);
    if (status != RealUavUdpObjectDetectionIngressStatus::Accepted) return status;
    if (detection.source_id != config_.expected_source_id)
        return RealUavUdpObjectDetectionIngressStatus::UnexpectedSourceId;
    if (detection.capture_timestamp_ms <= now_ms)
    {
        if (now_ms - detection.capture_timestamp_ms > config_.max_detection_age_ms)
            return RealUavUdpObjectDetectionIngressStatus::StaleTimestamp;
    }
    else if (detection.capture_timestamp_ms - now_ms > config_.max_future_skew_ms)
        return RealUavUdpObjectDetectionIngressStatus::FutureTimestamp;

    if (detection.frame_id < current_frame_id_ ||
        (detection.frame_id == current_frame_id_ &&
            (detection.detection_count != current_detection_count_ ||
             received_detection_indices_.count(detection.detection_index) != 0)))
        return RealUavUdpObjectDetectionIngressStatus::OutOfOrderFrame;

    if (!communication_.publishObjectDetection(detection))
        return RealUavUdpObjectDetectionIngressStatus::PublishFailed;

    if (detection.frame_id > current_frame_id_)
    {
        current_frame_id_ = detection.frame_id;
        current_detection_count_ = detection.detection_count;
        received_detection_indices_.clear();
    }
    received_detection_indices_.insert(detection.detection_index);
    return RealUavUdpObjectDetectionIngressStatus::Accepted;
}

void RealUavUdpObjectDetectionIngress::reset()
{
    current_frame_id_ = 0;
    current_detection_count_ = 0;
    received_detection_indices_.clear();
}

} // namespace platform
} // namespace multi_uav
