#include "multi_uav/environment/SandTableRoadNetwork.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace multi_uav
{
namespace environment
{
namespace
{

core::Position3D point(double east, double north, double up)
{
    core::Position3D result;
    result.east_m = east;
    result.north_m = north;
    result.up_m = up;
    return result;
}

RoadCenterlineSegment segment(
    std::uint32_t feature_id,
    double start_east,
    double start_north,
    double end_east,
    double end_north,
    double altitude_m,
    double width_m,
    bool traversable)
{
    RoadCenterlineSegment result;
    result.feature_id = feature_id;
    result.start = point(start_east, start_north, altitude_m);
    result.end = point(end_east, end_north, altitude_m);
    result.width_m = width_m;
    result.traversable = traversable;
    return result;
}

double horizontalDistance(const core::Position3D& lhs, const core::Position3D& rhs)
{
    return std::hypot(lhs.east_m - rhs.east_m, lhs.north_m - rhs.north_m);
}

double distanceToSegment(const core::Position3D& position,
                         const RoadCenterlineSegment& road)
{
    const double east = road.end.east_m - road.start.east_m;
    const double north = road.end.north_m - road.start.north_m;
    const double length_squared = east * east + north * north;
    if (length_squared <= 0.0) return horizontalDistance(position, road.start);
    const double projection = std::max(0.0, std::min(1.0,
        ((position.east_m - road.start.east_m) * east +
         (position.north_m - road.start.north_m) * north) / length_squared));
    return std::hypot(
        position.east_m - (road.start.east_m + projection * east),
        position.north_m - (road.start.north_m + projection * north));
}

bool almostEqual(double lhs, double rhs)
{
    return std::abs(lhs - rhs) <= 1e-9;
}

void setReason(std::string* reason, const std::string& text)
{
    if (reason) *reason = text;
}

} // namespace

SandTableRoadNetwork makeSurveyedSandTableRoadNetwork(double altitude_m)
{
    if (!std::isfinite(altitude_m) || altitude_m <= 0.0 || altitude_m > 100.0)
    {
        throw std::invalid_argument("sand-table patrol altitude must be in (0, 100]");
    }

    const double half_east = kSandTableEastWestSpanM / 2.0;
    const double half_north = kSandTableNorthSouthSpanM / 2.0;
    const double half_internal_east = kInternalEastWestRoadLengthM / 2.0;
    const double half_internal_north = kInternalNorthSouthRoadLengthM / 2.0;

    SandTableRoadNetwork result;
    result.segments.reserve(6);
    result.segments.push_back(segment(kSouthMainRoadFeatureId,
        -half_east, -half_north, half_east, -half_north, altitude_m,
        kSandTableEastWestRoadWidthM, true));
    result.segments.push_back(segment(kEastMainRoadFeatureId,
        half_east, -half_north, half_east, half_north, altitude_m,
        kSandTableNorthSouthRoadWidthM, true));
    result.segments.push_back(segment(kNorthMainRoadFeatureId,
        half_east, half_north, -half_east, half_north, altitude_m,
        kSandTableEastWestRoadWidthM, true));
    result.segments.push_back(segment(kWestMainRoadFeatureId,
        -half_east, half_north, -half_east, -half_north, altitude_m,
        kSandTableNorthSouthRoadWidthM, true));
    result.segments.push_back(segment(kInternalEastWestRoadFeatureId,
        -half_internal_east, 0.0, half_internal_east, 0.0, altitude_m,
        kSandTableInternalRoadWidthM, true));
    result.segments.push_back(segment(kInternalNorthSouthRoadFeatureId,
        0.0, -half_internal_north, 0.0, half_internal_north, altitude_m,
        kSandTableInternalRoadWidthM, true));

    // Start at the south-west junction, cross the tank area east-to-west,
    // inspect both reachable halves of the N-S internal road, then finish at
    // the north-east junction. This is a one-shot mission rather than an
    // endless loop. The turnarounds remain clear of the two tree closures.
    const double internal_turnaround =
        half_internal_north - kInternalRoadClosureClearanceM;
    result.patrol_waypoints.push_back(point(-half_east, -half_north, altitude_m));
    result.patrol_waypoints.push_back(point(half_east, -half_north, altitude_m));
    result.patrol_waypoints.push_back(point(half_east, 0.0, altitude_m));
    result.patrol_waypoints.push_back(point(0.0, 0.0, altitude_m));
    result.patrol_waypoints.push_back(point(0.0, internal_turnaround, altitude_m));
    result.patrol_waypoints.push_back(point(0.0, 0.0, altitude_m));
    result.patrol_waypoints.push_back(point(0.0, -internal_turnaround, altitude_m));
    result.patrol_waypoints.push_back(point(0.0, 0.0, altitude_m));
    result.patrol_waypoints.push_back(point(-half_east, 0.0, altitude_m));
    result.patrol_waypoints.push_back(point(-half_east, half_north, altitude_m));
    result.patrol_waypoints.push_back(point(half_east, half_north, altitude_m));
    return result;
}

SandTableRoadNetwork makeSurveyedSandTableCooperativeRoadNetwork(
    std::size_t slot_index,
    double altitude_m)
{
    if (slot_index >= kSandTableCooperativeFleetSize)
        throw std::invalid_argument("sand-table cooperative slot must be in [0, 2]");

    auto result = makeSurveyedSandTableRoadNetwork(altitude_m);
    result.patrol_waypoints.clear();
    const double half_east = kSandTableEastWestSpanM / 2.0;
    const double half_north = kSandTableNorthSouthSpanM / 2.0;
    const double approach_distance =
        kInternalRoadClosureNorthM - kInternalRoadClosureClearanceM;
    if (slot_index == 0)
    {
        // West approach -> central crossing -> east and north perimeter.
        result.patrol_waypoints.push_back(point(-approach_distance, 0.0, altitude_m));
        result.patrol_waypoints.push_back(point(0.0, 0.0, altitude_m));
        result.patrol_waypoints.push_back(point(half_east, 0.0, altitude_m));
        result.patrol_waypoints.push_back(point(half_east, half_north, altitude_m));
        result.patrol_waypoints.push_back(point(-half_east, half_north, altitude_m));
    }
    else if (slot_index == 1)
    {
        // South approach inspects the usable internal N-S road, then exits east.
        result.patrol_waypoints.push_back(point(0.0, -approach_distance, altitude_m));
        result.patrol_waypoints.push_back(point(0.0, 0.0, altitude_m));
        result.patrol_waypoints.push_back(point(0.0, approach_distance, altitude_m));
        result.patrol_waypoints.push_back(point(0.0, 0.0, altitude_m));
        result.patrol_waypoints.push_back(point(half_east, 0.0, altitude_m));
        result.patrol_waypoints.push_back(point(half_east, -half_north, altitude_m));
        result.patrol_waypoints.push_back(point(-half_east, -half_north, altitude_m));
    }
    else
    {
        // East approach -> central crossing -> west and north perimeter.
        result.patrol_waypoints.push_back(point(approach_distance, 0.0, altitude_m));
        result.patrol_waypoints.push_back(point(0.0, 0.0, altitude_m));
        result.patrol_waypoints.push_back(point(-half_east, 0.0, altitude_m));
        result.patrol_waypoints.push_back(point(-half_east, half_north, altitude_m));
        result.patrol_waypoints.push_back(point(half_east, half_north, altitude_m));
    }
    return result;
}

CooperativePatrolAvoidance::CooperativePatrolAvoidance(std::size_t slot_index)
{
    if (slot_index >= kSandTableCooperativeFleetSize)
        throw std::invalid_argument("invalid cooperative patrol avoidance configuration");
}

CooperativePatrolAvoidanceGuidance CooperativePatrolAvoidance::update(
    const core::UavState& self,
    const std::vector<core::UavState>& peers,
    core::TimestampMs now)
{
    core::UavId priority_peer_id = 0;
    for (const auto& peer : peers)
    {
        // A lower UAV identity owns right-of-way. Every process therefore
        // reaches the same decision from the same DDS observations, without
        // a central coordinator or a symmetric stop/stop deadlock.
        if (peer.uav_id >= self.uav_id) continue;
        const double relative_east = self.position.east_m - peer.position.east_m;
        const double relative_north = self.position.north_m - peer.position.north_m;
        const double velocity_east = self.velocity.east_mps - peer.velocity.east_mps;
        const double velocity_north = self.velocity.north_mps - peer.velocity.north_mps;
        const double speed_squared = velocity_east * velocity_east +
            velocity_north * velocity_north;
        double closest_time_s = 0.0;
        if (speed_squared > 1e-9)
        {
            closest_time_s = -(relative_east * velocity_east +
                relative_north * velocity_north) / speed_squared;
            closest_time_s = std::max(0.0,
                std::min(kSandTableCooperativePredictionHorizonS, closest_time_s));
        }
        const double closest_east = relative_east + velocity_east * closest_time_s;
        const double closest_north = relative_north + velocity_north * closest_time_s;
        if (std::hypot(closest_east, closest_north) <=
                kSandTableCooperativeHorizontalConflictM)
        {
            priority_peer_id = peer.uav_id;
            break;
        }
    }
    if (priority_peer_id != 0)
    {
        active_until_ = now + kSandTableCooperativeYieldHoldMs;
        priority_peer_id_ = priority_peer_id;
    }
    else if (now >= active_until_)
    {
        priority_peer_id_ = 0;
    }

    CooperativePatrolAvoidanceGuidance result;
    result.active = now < active_until_;
    result.speed_scale = result.active ? 0.0 : 1.0;
    result.priority_peer_id = priority_peer_id_;
    return result;
}

double distanceToTraversableRoad(
    const SandTableRoadNetwork& network,
    const core::Position3D& position)
{
    double distance = std::numeric_limits<double>::infinity();
    for (const auto& road : network.segments)
    {
        if (road.traversable)
        {
            distance = std::min(distance, distanceToSegment(position, road));
        }
    }
    return distance;
}

bool supportsSurveyedSandTablePatrol(
    const std::vector<core::EnvironmentMapFeature>& features,
    std::string* reason)
{
    if (features.empty())
    {
        setReason(reason, "map is empty");
        return false;
    }
    const auto& first = features.front();
    if (first.revision < kSurveyedSandTableRevision ||
        first.feature_count != features.size())
    {
        setReason(reason, "map is not a complete surveyed revision");
        return false;
    }

    std::map<std::uint32_t, core::EnvironmentMapFeature> by_id;
    for (const auto& feature : features)
    {
        if (!core::validEnvironmentMapFeature(feature) || !feature.active ||
            feature.source_id != first.source_id || feature.map_id != first.map_id ||
            feature.revision != first.revision ||
            feature.feature_count != first.feature_count ||
            !by_id.emplace(feature.feature_id, feature).second)
        {
            setReason(reason, "map identity, validity or feature IDs are inconsistent");
            return false;
        }
    }

    const double half_east = kSandTableEastWestSpanM / 2.0;
    const double half_north = kSandTableNorthSouthSpanM / 2.0;
    struct Expected
    {
        std::uint32_t id;
        double east;
        double north;
        double heading;
        double length;
        double width;
    };
    const double half_pi = 1.5707963267948966;
    const Expected expected[] = {
        {kSouthMainRoadFeatureId, 0.0, -half_north, 0.0,
            kSandTableEastWestSpanM, kSandTableEastWestRoadWidthM},
        {kEastMainRoadFeatureId, half_east, 0.0, half_pi,
            kSandTableNorthSouthSpanM, kSandTableNorthSouthRoadWidthM},
        {kNorthMainRoadFeatureId, 0.0, half_north, 0.0,
            kSandTableEastWestSpanM, kSandTableEastWestRoadWidthM},
        {kWestMainRoadFeatureId, -half_east, 0.0, half_pi,
            kSandTableNorthSouthSpanM, kSandTableNorthSouthRoadWidthM},
        {kInternalEastWestRoadFeatureId, 0.0, 0.0, 0.0,
            kInternalEastWestRoadLengthM, kSandTableInternalRoadWidthM},
        {kInternalNorthSouthRoadFeatureId, 0.0, 0.0, half_pi,
            kInternalNorthSouthRoadLengthM, kSandTableInternalRoadWidthM},
    };
    for (const auto& item : expected)
    {
        const auto found = by_id.find(item.id);
        if (found == by_id.end())
        {
            setReason(reason, "a required measured road feature is missing");
            return false;
        }
        const auto& road = found->second;
        if (road.type != core::EnvironmentFeatureType::ROAD_SEGMENT ||
            !almostEqual(road.center_east_m, item.east) ||
            !almostEqual(road.center_north_m, item.north) ||
            !almostEqual(road.heading_rad, item.heading) ||
            !almostEqual(road.length_m, item.length) ||
            !almostEqual(road.width_m, item.width))
        {
            setReason(reason, "measured road geometry differs from the surveyed contract");
            return false;
        }
    }
    const auto north_closure = by_id.find(kNorthInternalRoadClosureFeatureId);
    const auto south_closure = by_id.find(kSouthInternalRoadClosureFeatureId);
    if (north_closure == by_id.end() || south_closure == by_id.end() ||
        north_closure->second.type != core::EnvironmentFeatureType::OBSTACLE ||
        south_closure->second.type != core::EnvironmentFeatureType::OBSTACLE ||
        !almostEqual(north_closure->second.center_east_m, 0.0) ||
        !almostEqual(south_closure->second.center_east_m, 0.0) ||
        !almostEqual(north_closure->second.center_north_m,
            kInternalRoadClosureNorthM) ||
        !almostEqual(south_closure->second.center_north_m,
            -kInternalRoadClosureNorthM) ||
        !almostEqual(north_closure->second.length_m, 0.34) ||
        !almostEqual(south_closure->second.length_m, 0.34) ||
        !almostEqual(north_closure->second.width_m, 0.08) ||
        !almostEqual(south_closure->second.width_m, 0.08))
    {
        setReason(reason, "the north-south road must have two endpoint closures");
        return false;
    }
    const double tank_centres[][2] = {
        {-kTankCompoundCenterEastM, kTankCompoundCenterNorthM},
        {kTankCompoundCenterEastM, kTankCompoundCenterNorthM},
        {-kTankCompoundCenterEastM, -kTankCompoundCenterNorthM},
        {kTankCompoundCenterEastM, -kTankCompoundCenterNorthM},
    };
    for (std::uint32_t index = 0; index < 4; ++index)
    {
        const auto tank = by_id.find(9 + index);
        if (tank == by_id.end() ||
            tank->second.type != core::EnvironmentFeatureType::OBSTACLE ||
            !almostEqual(tank->second.center_east_m, tank_centres[index][0]) ||
            !almostEqual(tank->second.center_north_m, tank_centres[index][1]) ||
            !almostEqual(tank->second.length_m, kTankCompoundEastWestLengthM) ||
            !almostEqual(tank->second.width_m, kTankCompoundNorthSouthLengthM))
        {
            setReason(reason, "an oil-tank compound differs from the measured footprint");
            return false;
        }
    }
    setReason(reason, "");
    return true;
}

RoadPatrolPlanner::RoadPatrolPlanner(
    SandTableRoadNetwork network,
    double cruise_speed_mps,
    double waypoint_tolerance_m)
    : network_(std::move(network)),
      cruise_speed_mps_(cruise_speed_mps),
      waypoint_tolerance_m_(waypoint_tolerance_m)
{
    if (network_.patrol_waypoints.size() < 2)
        throw std::invalid_argument("road patrol requires at least two waypoints");
    if (!std::isfinite(cruise_speed_mps_) || cruise_speed_mps_ <= 0.0 ||
        !std::isfinite(waypoint_tolerance_m_) || waypoint_tolerance_m_ <= 0.0)
        throw std::invalid_argument("road patrol speed and tolerance must be positive");
    reset();
}

void RoadPatrolPlanner::reset()
{
    next_waypoint_index_ = 1;
    completed_laps_ = 0;
    mission_complete_ = false;
}

RoadPatrolGuidance RoadPatrolPlanner::update(const core::Position3D& position)
{
    if (!mission_complete_ &&
        horizontalDistance(position, network_.patrol_waypoints[next_waypoint_index_]) <=
            waypoint_tolerance_m_)
    {
        if (next_waypoint_index_ + 1 == network_.patrol_waypoints.size())
        {
            mission_complete_ = true;
            completed_laps_ = 1;
        }
        else
        {
            ++next_waypoint_index_;
        }
    }

    RoadPatrolGuidance result;
    result.target = network_.patrol_waypoints[next_waypoint_index_];
    result.waypoint_index = next_waypoint_index_;
    result.completed_laps = completed_laps_;
    result.mission_complete = mission_complete_;
    if (mission_complete_) return result;
    const double east = result.target.east_m - position.east_m;
    const double north = result.target.north_m - position.north_m;
    const double distance = std::hypot(east, north);
    if (distance > 0.0)
    {
        result.desired_velocity.east_mps = cruise_speed_mps_ * east / distance;
        result.desired_velocity.north_mps = cruise_speed_mps_ * north / distance;
    }
    return result;
}

} // namespace environment
} // namespace multi_uav
