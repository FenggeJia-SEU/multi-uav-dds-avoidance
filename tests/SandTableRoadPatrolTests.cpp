#include "multi_uav/environment/EnvironmentMapCatalog.hpp"
#include "multi_uav/environment/SandTableRoadNetwork.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace core = multi_uav::core;
namespace environment = multi_uav::environment;

namespace
{

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

bool close(double lhs, double rhs, double tolerance = 1e-9)
{
    return std::abs(lhs - rhs) <= tolerance;
}

const core::EnvironmentMapFeature& findFeature(
    const std::vector<core::EnvironmentMapFeature>& features,
    std::uint32_t feature_id)
{
    for (const auto& feature : features)
        if (feature.feature_id == feature_id) return feature;
    throw std::runtime_error("expected feature is missing");
}

} // namespace

int main()
{
    try
    {
        const auto map = environment::makeSurveyedSandTableMap(7001, 1, 2, 1);
        require(map.size() == 16, "surveyed map must contain sixteen features");
        std::string reason;
        require(environment::supportsSurveyedSandTablePatrol(map, &reason),
            "surveyed map was rejected by the road topology");

        const auto& south = findFeature(map, environment::kSouthMainRoadFeatureId);
        const auto& east = findFeature(map, environment::kEastMainRoadFeatureId);
        const auto& internal_east_west = findFeature(
            map, environment::kInternalEastWestRoadFeatureId);
        const auto& internal_north_south = findFeature(
            map, environment::kInternalNorthSouthRoadFeatureId);
        const auto& first_tank = findFeature(map, 9);
        require(close(south.length_m, 3.65) && close(south.width_m, 0.505),
            "east-west main-road measurements changed");
        require(close(east.length_m, 3.14) && close(east.width_m, 0.555),
            "north-south main-road measurements changed");
        require(close(internal_east_west.length_m, 3.65) &&
            close(internal_east_west.width_m, 0.26),
            "east-west factory-road measurements changed");
        require(close(internal_north_south.length_m, 2.20) &&
            close(internal_north_south.width_m, 0.26),
            "north-south factory-road measurements changed");
        require(close(first_tank.length_m, 1.11) &&
            close(first_tank.width_m, 0.97),
            "oil-tank compound measurements changed");

        auto network = environment::makeSurveyedSandTableRoadNetwork(0.8);
        require(network.segments.size() == 6 && network.patrol_waypoints.size() == 11,
            "unexpected surveyed topology size");
        bool internal_north_south_traversable = false;
        for (const auto& road : network.segments)
        {
            if (road.feature_id == environment::kInternalNorthSouthRoadFeatureId)
                internal_north_south_traversable = road.traversable;
        }
        require(internal_north_south_traversable,
            "oil-tank north-south road is not traversable between its closures");

        core::Position3D east_west_factory;
        east_west_factory.east_m = 0.4;
        require(close(environment::distanceToTraversableRoad(
            network, east_west_factory), 0.0),
            "traversable factory road is absent from topology");
        core::Position3D internal_factory;
        internal_factory.north_m = 0.4;
        require(close(environment::distanceToTraversableRoad(
            network, internal_factory), 0.0),
            "north-south road is not traversable inside the tank area");
        core::Position3D beyond_north_closure;
        beyond_north_closure.north_m = 1.32;
        require(environment::distanceToTraversableRoad(
            network, beyond_north_closure) > 0.20,
            "north-south road incorrectly connects through its tree closure");

        // Simulate the same one-shot mission used by the native demonstration
        // node. Every state must remain on a road and the final state must hold.
        environment::RoadPatrolPlanner planner(network, 0.35, 0.05);
        core::Position3D position = network.patrol_waypoints.front();
        bool completed = false;
        for (int step = 0; step < 1200 && !completed; ++step)
        {
            const auto guidance = planner.update(position);
            position.east_m += guidance.desired_velocity.east_mps * 0.1;
            position.north_m += guidance.desired_velocity.north_mps * 0.1;
            position.up_m = 0.8;
            require(environment::distanceToTraversableRoad(network, position) <= 0.24,
                "patrol guidance left the measured road corridor");
            completed = guidance.mission_complete;
        }
        require(completed && planner.missionComplete() && planner.completedLaps() == 1,
            "patrol planner did not reach the final destination");
        const auto held = planner.update(position);
        require(held.mission_complete &&
            close(std::hypot(held.desired_velocity.east_mps,
                held.desired_velocity.north_mps), 0.0),
            "completed patrol did not hold its destination");

        const auto west = environment::makeSurveyedSandTableCooperativeRoadNetwork(0, 0.8);
        const auto south_route = environment::makeSurveyedSandTableCooperativeRoadNetwork(1, 0.8);
        const auto east_route = environment::makeSurveyedSandTableCooperativeRoadNetwork(2, 0.8);
        const environment::SandTableRoadNetwork cooperative[] = {west, south_route, east_route};
        require(west.patrol_waypoints.front().east_m < 0.0 &&
            close(west.patrol_waypoints.front().north_m, 0.0) &&
            south_route.patrol_waypoints.front().north_m < 0.0 &&
            close(south_route.patrol_waypoints.front().east_m, 0.0) &&
            east_route.patrol_waypoints.front().east_m > 0.0 &&
            close(east_route.patrol_waypoints.front().north_m, 0.0),
            "cooperative routes do not approach the central junction from west, south and east");
        for (const auto& assigned : cooperative)
        {
            require(close(assigned.patrol_waypoints[1].east_m, 0.0) &&
                close(assigned.patrol_waypoints[1].north_m, 0.0),
                "cooperative routes no longer share the observable conflict point");
            for (const auto& waypoint : assigned.patrol_waypoints)
                require(environment::distanceToTraversableRoad(assigned, waypoint) <= 1e-9,
                    "cooperative route contains an off-road waypoint");
        }
        require(!close(west.patrol_waypoints.back().east_m,
                south_route.patrol_waypoints.back().east_m) ||
            !close(west.patrol_waypoints.back().north_m,
                south_route.patrol_waypoints.back().north_m),
            "cooperative routes collapse onto one destination");
        core::UavState lower_priority;
        lower_priority.uav_id = 7202;
        lower_priority.position = south_route.patrol_waypoints.front();
        lower_priority.velocity.north_mps = 0.35;
        core::UavState right_of_way;
        right_of_way.uav_id = 7201;
        right_of_way.position = west.patrol_waypoints.front();
        right_of_way.velocity.east_mps = 0.35;
        environment::CooperativePatrolAvoidance yielding(1);
        auto coordination = yielding.update(
            lower_priority, std::vector<core::UavState>(1, right_of_way), 1000);
        require(coordination.active && close(coordination.speed_scale, 0.0) &&
            coordination.priority_peer_id == 7201,
            "DDS peer CPA did not yield to the lower-ID aircraft");
        coordination = yielding.update(
            lower_priority, std::vector<core::UavState>(),
            1000 + environment::kSandTableCooperativeYieldHoldMs);
        require(!coordination.active && close(coordination.speed_scale, 1.0),
            "cooperative right-of-way hold did not release");
        environment::CooperativePatrolAvoidance proceeding(0);
        coordination = proceeding.update(
            right_of_way, std::vector<core::UavState>(1, lower_priority), 1000);
        require(!coordination.active && close(coordination.speed_scale, 1.0),
            "right-of-way aircraft yielded and could deadlock the junction");
        bool rejected_invalid_slot = false;
        try
        {
            environment::makeSurveyedSandTableCooperativeRoadNetwork(3, 0.8);
        }
        catch (const std::invalid_argument&)
        {
            rejected_invalid_slot = true;
        }
        require(rejected_invalid_slot, "invalid cooperative route slot was accepted");

        auto malformed = map;
        malformed[0].length_m += 0.01;
        require(!environment::supportsSurveyedSandTablePatrol(malformed, &reason) &&
            !reason.empty(), "changed survey geometry was accepted");

        std::cout << "Surveyed sand-table geometry, cooperative routes and one-shot patrol passed"
                  << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[SAND-TABLE-PATROL-FAIL] " << error.what() << std::endl;
        return 1;
    }
}
