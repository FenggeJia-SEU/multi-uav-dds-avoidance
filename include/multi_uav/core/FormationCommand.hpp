#pragma once
#include <cmath>
#include "multi_uav/core/Types.hpp"

namespace multi_uav { namespace core {
// One lease per follower. Offsets are in fixed ENU metres, not body/yaw axes.
// The leader publishes/renews this command; active=false explicitly stops following.
struct FormationCommand {
    UavId target_uav_id = 0;
    UavId leader_uav_id = 0;
    std::uint64_t sequence_number = 0;
    TimestampMs timestamp_ms = 0;
    TimestampMs valid_until_ms = 0;
    bool active = false;
    Position3D offset;
    double max_speed_mps = 2.0;
};
inline bool validFormationCommand(const FormationCommand& c) {
    return c.target_uav_id != 0 && c.leader_uav_id != 0 && c.target_uav_id != c.leader_uav_id
        && c.sequence_number != 0 && c.valid_until_ms > c.timestamp_ms
        && c.valid_until_ms - c.timestamp_ms <= 5000
        && std::isfinite(c.offset.east_m) && std::abs(c.offset.east_m) <= 10000
        && std::isfinite(c.offset.north_m) && std::abs(c.offset.north_m) <= 10000
        && std::isfinite(c.offset.up_m) && std::abs(c.offset.up_m) <= 10000
        && std::isfinite(c.max_speed_mps) && c.max_speed_mps > 0 && c.max_speed_mps <= 100;
}
inline bool freshFormationCommand(const FormationCommand& c, TimestampMs now) {
    // Half-open lease [timestamp, valid_until). Expiration cannot be renewed by replay.
    return validFormationCommand(c) && c.timestamp_ms <= now && now < c.valid_until_ms;
}
}} // namespace multi_uav::core
