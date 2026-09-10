#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "multi_uav/core/EnvironmentMap.hpp"
#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace environment
{

// Surveyed spans are measured between the orange-arrow endpoints in the
// supplied photographs. They deliberately exclude the unmeasured outermost
// building clusters.
constexpr double kSandTableEastWestSpanM = 3.65;
constexpr double kSandTableNorthSouthSpanM = 3.14;
constexpr double kSandTableEastWestRoadWidthM = 0.505;
constexpr double kSandTableNorthSouthRoadWidthM = 0.555;
// The 1.11 m x 0.97 m annotations describe each oil-tank compound, not the
// two roads between the four compounds.
constexpr double kTankCompoundEastWestLengthM = 1.11;
constexpr double kTankCompoundNorthSouthLengthM = 0.97;
constexpr double kSandTableInternalRoadWidthM = 0.26;
constexpr double kInternalEastWestRoadLengthM = kSandTableEastWestSpanM;
constexpr double kInternalNorthSouthRoadLengthM =
    2.0 * kTankCompoundNorthSouthLengthM + kSandTableInternalRoadWidthM;
constexpr double kInternalRoadClosureNorthM =
    kInternalNorthSouthRoadLengthM / 2.0;
constexpr double kInternalRoadClosureClearanceM = 0.12;
constexpr double kTankCompoundCenterEastM =
    (kTankCompoundEastWestLengthM + kSandTableInternalRoadWidthM) / 2.0;
constexpr double kTankCompoundCenterNorthM =
    (kTankCompoundNorthSouthLengthM + kSandTableInternalRoadWidthM) / 2.0;
constexpr std::size_t kSandTableCooperativeFleetSize = 3;
constexpr double kSandTableCooperativeHorizontalConflictM = 0.32;
constexpr double kSandTableCooperativePredictionHorizonS = 3.0;
constexpr core::TimestampMs kSandTableCooperativeYieldHoldMs = 400;
constexpr std::uint32_t kSurveyedSandTableRevision = 2;

constexpr std::uint32_t kSouthMainRoadFeatureId = 1;
constexpr std::uint32_t kEastMainRoadFeatureId = 2;
constexpr std::uint32_t kNorthMainRoadFeatureId = 3;
constexpr std::uint32_t kWestMainRoadFeatureId = 4;
constexpr std::uint32_t kInternalEastWestRoadFeatureId = 5;
constexpr std::uint32_t kInternalNorthSouthRoadFeatureId = 6;
constexpr std::uint32_t kNorthInternalRoadClosureFeatureId = 7;
constexpr std::uint32_t kSouthInternalRoadClosureFeatureId = 8;

struct RoadCenterlineSegment
{
    std::uint32_t feature_id = 0;
    core::Position3D start;
    core::Position3D end;
    double width_m = 0.0;
    bool traversable = false;
};

struct SandTableRoadNetwork
{
    std::vector<RoadCenterlineSegment> segments;
    std::vector<core::Position3D> patrol_waypoints;
};

/**
 * Builds the explicit road topology used by the surveyed sand-table map.
 *
 * The east-west road between the four tank compounds connects the west/east
 * main roads. The north-south internal road is traversable between its two
 * tree closures but has no connection to the north/south main roads.
 */
SandTableRoadNetwork makeSurveyedSandTableRoadNetwork(double altitude_m = 0.8);

/**
 * Returns one member's assigned route for the three-aircraft cooperative
 * patrol. The west, south and east approaches intentionally meet at the tank
 * area's central junction so peer-state collision avoidance is observable.
 */
SandTableRoadNetwork makeSurveyedSandTableCooperativeRoadNetwork(
    std::size_t slot_index,
    double altitude_m = 0.8);

struct CooperativePatrolAvoidanceGuidance
{
    double speed_scale = 1.0;
    core::UavId priority_peer_id = 0;
    bool active = false;
};

/** Stateful planar CPA right-of-way driven only by received peer UAV_STATE data. */
class CooperativePatrolAvoidance
{
public:
    explicit CooperativePatrolAvoidance(std::size_t slot_index);

    CooperativePatrolAvoidanceGuidance update(
        const core::UavState& self,
        const std::vector<core::UavState>& peers,
        core::TimestampMs now);

private:
    core::TimestampMs active_until_ = 0;
    core::UavId priority_peer_id_ = 0;
};

/** Returns horizontal centre-line distance to the nearest traversable road. */
double distanceToTraversableRoad(
    const SandTableRoadNetwork& network,
    const core::Position3D& position);

/** Verifies that a complete received map has the surveyed R2 road geometry. */
bool supportsSurveyedSandTablePatrol(
    const std::vector<core::EnvironmentMapFeature>& features,
    std::string* reason = nullptr);

struct RoadPatrolGuidance
{
    core::Position3D target;
    core::Velocity3D desired_velocity;
    std::size_t waypoint_index = 0;
    std::uint64_t completed_laps = 0;
    bool mission_complete = false;
};

/**
 * Deterministic one-shot waypoint follower for the measured inspection route.
 * It holds the final waypoint after one complete patrol instead of circling
 * forever, so a demonstration has an observable start and destination.
 */
class RoadPatrolPlanner
{
public:
    RoadPatrolPlanner(
        SandTableRoadNetwork network,
        double cruise_speed_mps = 0.35,
        double waypoint_tolerance_m = 0.05);

    void reset();
    RoadPatrolGuidance update(const core::Position3D& position);

    const SandTableRoadNetwork& network() const { return network_; }
    std::size_t nextWaypointIndex() const { return next_waypoint_index_; }
    std::uint64_t completedLaps() const { return completed_laps_; }
    bool missionComplete() const { return mission_complete_; }

private:
    SandTableRoadNetwork network_;
    double cruise_speed_mps_ = 0.35;
    double waypoint_tolerance_m_ = 0.05;
    std::size_t next_waypoint_index_ = 1;
    std::uint64_t completed_laps_ = 0;
    bool mission_complete_ = false;
};

} // namespace environment
} // namespace multi_uav
