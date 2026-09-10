#pragma once

#include <cstdint>
#include <vector>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace communication
{

enum class CommunicationTopic
{
        UAV_STATE,
        COLLISION_ALERT,
        AVOIDANCE_COMMAND,
        MISSION_COMMAND,
        SYSTEM_STATUS,
        FORMATION_COMMAND,
        ENVIRONMENT_MAP,
        OBJECT_DETECTION
};


struct DeadlineStatus
{
        CommunicationTopic topic =
                CommunicationTopic::UAV_STATE;

        std::uint64_t missed_count = 0;

        core::TimestampMs last_missed_timestamp = 0;
};


struct LivelinessStatus
{
        CommunicationTopic topic =
                CommunicationTopic::UAV_STATE;

        bool alive = true;

        std::uint64_t change_count = 0;

        core::TimestampMs last_change_timestamp = 0;
};


struct CommunicationHealthSnapshot
{
        std::vector<DeadlineStatus> deadline_status;

        std::vector<LivelinessStatus> liveliness_status;
};


} // namespace communication
} // namespace multi_uav
