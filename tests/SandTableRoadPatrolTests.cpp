#include "multi_uav/environment/EnvironmentMapCatalog.hpp"
#include "multi_uav/environment/SandTableRoadNetwork.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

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

double pointSegmentDistance(const core::Position3D& point,
    const core::Position3D& start, const core::Position3D& end)
{
    const double east = end.east_m - start.east_m;
    const double north = end.north_m - start.north_m;
    const double length_squared = east * east + north * north;
    if (length_squared <= 1e-12)
        return std::hypot(point.east_m - start.east_m,
            point.north_m - start.north_m);
    const double fraction = std::max(0.0, std::min(1.0,
        ((point.east_m - start.east_m) * east +
         (point.north_m - start.north_m) * north) / length_squared));
    return std::hypot(point.east_m - (start.east_m + fraction * east),
        point.north_m - (start.north_m + fraction * north));
}

double distanceToCoverageRoutes(const core::Position3D& point,
    const environment::SandTableRoadNetwork routes[3])
{
    double distance = 1000.0;
    for (std::size_t slot = 0; slot < 3; ++slot)
        for (std::size_t index = 1;
             index < routes[slot].patrol_waypoints.size(); ++index)
            distance = std::min(distance, pointSegmentDistance(point,
                routes[slot].patrol_waypoints[index - 1],
                routes[slot].patrol_waypoints[index]));
    return distance;
}
}

int main()
{
    try
    {
        const auto map = environment::makeSurveyedSandTableMap(7001, 1, 2, 1);
        std::string reason;
        require(map.size() == 16 &&
            environment::supportsSurveyedSandTablePatrol(map, &reason),
            "surveyed R2 map contract changed");
        const auto fire_map =
            environment::makeSurveyedSandTableMapWithFireIncident(
                7001, 1, 2, 1, 2);
        require(fire_map.size() == 17 &&
            fire_map.back().feature_id ==
                environment::kSandTableFireIncidentFeatureId &&
            fire_map.back().type == core::EnvironmentFeatureType::INSPECTION_REGION &&
            close(fire_map.back().center_east_m, -0.85) &&
            close(fire_map.back().center_north_m, -1.95) &&
            environment::supportsSurveyedSandTablePatrol(fire_map, &reason),
            "seeded observer fire ground truth is missing or invalid");
        for (const auto& feature : fire_map)
            require(feature.feature_count == fire_map.size(),
                "fire map feature_count is inconsistent");

        const environment::SandTableRoadNetwork routes[3] = {
            environment::makeSurveyedSandTableCooperativeRoadNetwork(0, 0.8),
            environment::makeSurveyedSandTableCooperativeRoadNetwork(1, 0.8),
            environment::makeSurveyedSandTableCooperativeRoadNetwork(2, 0.8),
        };
        require(routes[0].patrol_waypoints.size() == 18 &&
            routes[1].patrol_waypoints.size() == 18 &&
            routes[2].patrol_waypoints.size() == 21,
            "whole-table coverage route sizes changed");
        core::Position3D centre;
        centre.up_m = 0.8;
        for (std::size_t slot = 0; slot < 3; ++slot)
            require(pointSegmentDistance(centre,
                    routes[slot].patrol_waypoints[0],
                    routes[slot].patrol_waypoints[1]) <= 1e-9,
                "an opening scan no longer crosses the centre rendezvous");
        require(close(routes[0].patrol_waypoints[0].north_m,
                routes[0].patrol_waypoints[1].north_m) &&
            close(routes[1].patrol_waypoints[0].east_m,
                routes[1].patrol_waypoints[1].east_m) &&
            !close(routes[2].patrol_waypoints[0].east_m,
                routes[2].patrol_waypoints[1].east_m) &&
            !close(routes[2].patrol_waypoints[0].north_m,
                routes[2].patrol_waypoints[1].north_m),
            "E-W, S-N and NE-SW scan orientations changed");
        const double rendezvous_time_0 =
            environment::kSandTableCoverageHalfEastM /
            environment::cooperativePatrolSpeedMps(0, 0.35);
        const double rendezvous_time_1 = 2.05 /
            environment::cooperativePatrolSpeedMps(1, 0.35);
        const double rendezvous_time_2 = std::hypot(
                environment::kSandTableCoverageHalfEastM,
                environment::kSandTableCoverageHalfNorthM) /
            environment::cooperativePatrolSpeedMps(2, 0.35);
        require(close(rendezvous_time_0, rendezvous_time_1, 1e-9) &&
            close(rendezvous_time_0, rendezvous_time_2, 1e-9),
            "three opening scans no longer rendezvous simultaneously");
        for (std::size_t lhs = 0; lhs < 3; ++lhs)
            for (std::size_t rhs = lhs + 1; rhs < 3; ++rhs)
            {
                require(!close(routes[lhs].patrol_waypoints.front().east_m,
                        routes[rhs].patrol_waypoints.front().east_m) ||
                    !close(routes[lhs].patrol_waypoints.front().north_m,
                        routes[rhs].patrol_waypoints.front().north_m),
                    "coverage assignments share a start");
                require(!close(routes[lhs].patrol_waypoints.back().east_m,
                        routes[rhs].patrol_waypoints.back().east_m) ||
                    !close(routes[lhs].patrol_waypoints.back().north_m,
                        routes[rhs].patrol_waypoints.back().north_m),
                    "coverage assignments share a destination");
            }

        // At 0.8 m and a 45-degree vertical FOV the half-footprint is about
        // 0.33 m. Every sample in the photographed table rectangle must fall
        // within that footprint of at least one assigned sweep segment.
        for (int east_index = 0; east_index <= 20; ++east_index)
            for (int north_index = 0; north_index <= 18; ++north_index)
            {
                core::Position3D sample;
                sample.east_m = -environment::kSandTablePhysicalBaseEastWestM * 0.5 +
                    environment::kSandTablePhysicalBaseEastWestM *
                        static_cast<double>(east_index) / 20.0;
                sample.north_m = -environment::kSandTablePhysicalBaseNorthSouthM * 0.5 +
                    environment::kSandTablePhysicalBaseNorthSouthM *
                        static_cast<double>(north_index) / 18.0;
                require(distanceToCoverageRoutes(sample, routes) <= 0.33,
                    "three coverage routes leave an uninspected gap");
            }

        const auto targets =
            environment::makeSurveyedSandTableInspectionTargets();
        std::set<std::uint32_t> classes;
        std::set<std::uint32_t> fire_targets;
        std::set<std::pair<int, int>> oil_tank_centres;
        for (const auto& target : targets)
        {
            classes.insert(target.class_id);
            if (target.fire_candidate) fire_targets.insert(target.target_id);
            if (target.class_id == core::kObjectDetectionClassOilTank)
                oil_tank_centres.insert(std::make_pair(
                    static_cast<int>(std::round(target.center.east_m * 1000.0)),
                    static_cast<int>(std::round(target.center.north_m * 1000.0))));
            require(distanceToCoverageRoutes(target.center, routes) <= 0.34,
                "an inspection target lies outside all camera sweeps");
        }
        require(oil_tank_centres.size() == 8,
            "the eight photographed oil tanks are not distinct camera targets");
        const std::set<std::pair<int, int>> expected_oil_tanks = {
            {-915, 575}, {-455, 575}, {455, 575}, {915, 575},
            {-915, -575}, {-455, -575}, {455, -575}, {915, -575},
        };
        require(oil_tank_centres == expected_oil_tanks,
            "oil-tank recognition centres do not match the eight rendered vessels");
        require(classes.count(core::kObjectDetectionClassOilTank) == 1 &&
            classes.count(core::kObjectDetectionClassTree) == 1 &&
            classes.count(core::kObjectDetectionClassBuilding) == 1,
            "oil-tank/tree/building recognition catalog is incomplete");
        require(fire_targets.size() == 3,
            "fire must have one candidate in each inspection class");
        std::set<std::uint32_t> seeded_fires;
        seeded_fires.insert(environment::selectSurveyedSandTableFireTarget(1));
        seeded_fires.insert(environment::selectSurveyedSandTableFireTarget(2));
        seeded_fires.insert(environment::selectSurveyedSandTableFireTarget(3));
        require(seeded_fires == fire_targets,
            "seeded fire selection is not reproducible across all candidates");
        require(!core::isAvoidanceObjectDetectionClass(
                    core::kObjectDetectionClassOilTank) &&
            !core::isAvoidanceObjectDetectionClass(
                    core::kObjectDetectionClassTree) &&
            !core::isAvoidanceObjectDetectionClass(
                    core::kObjectDetectionClassBuilding) &&
            core::isAvoidanceObjectDetectionClass(
                    core::kObjectDetectionClassObstacle),
            "inspection landmarks incorrectly became flight obstacles");

        environment::RoadPatrolPlanner planners[] = {
            environment::RoadPatrolPlanner(routes[0],
                environment::cooperativePatrolSpeedMps(0, 0.35), 0.05),
            environment::RoadPatrolPlanner(routes[1],
                environment::cooperativePatrolSpeedMps(1, 0.35), 0.05),
            environment::RoadPatrolPlanner(routes[2],
                environment::cooperativePatrolSpeedMps(2, 0.35), 0.05),
        };
        environment::CooperativePatrolAvoidance avoiders[] = {
            environment::CooperativePatrolAvoidance(0),
            environment::CooperativePatrolAvoidance(1),
            environment::CooperativePatrolAvoidance(2),
        };
        core::UavState fleet[3];
        for (std::size_t index = 0; index < 3; ++index)
        {
            fleet[index].uav_id = 7201 + static_cast<core::UavId>(index);
            fleet[index].position = routes[index].patrol_waypoints.front();
        }
        bool saw_peer_avoidance = false;
        std::size_t first_avoidance_step = 4000;
        bool complete = false;
        double minimum_separation = 1000.0;
        std::size_t minimum_step = 0;
        std::size_t minimum_lhs = 0;
        std::size_t minimum_rhs = 0;
        for (std::size_t step = 0; step < 4000 && !complete; ++step)
        {
            for (std::size_t index = 0; index < 3; ++index)
            {
                fleet[index].velocity =
                    planners[index].update(fleet[index].position).desired_velocity;
                fleet[index].timestamp_ms = 1000 + step * 100;
            }
            core::Velocity3D adjusted[3];
            for (std::size_t index = 0; index < 3; ++index)
            {
                std::vector<core::UavState> peers;
                for (std::size_t peer = 0; peer < 3; ++peer)
                    if (peer != index) peers.push_back(fleet[peer]);
                const auto decision = avoiders[index].update(
                    fleet[index], peers, fleet[index].timestamp_ms);
                saw_peer_avoidance = saw_peer_avoidance || decision.active;
                if (decision.active)
                    first_avoidance_step = std::min(first_avoidance_step, step);
                adjusted[index] = fleet[index].velocity;
                adjusted[index].east_mps *= decision.speed_scale;
                adjusted[index].north_mps *= decision.speed_scale;
            }
            for (std::size_t index = 0; index < 3; ++index)
            {
                fleet[index].position.east_m += adjusted[index].east_mps * 0.1;
                fleet[index].position.north_m += adjusted[index].north_mps * 0.1;
            }
            for (std::size_t lhs = 0; lhs < 3; ++lhs)
                for (std::size_t rhs = lhs + 1; rhs < 3; ++rhs)
                {
                    const double separation = std::hypot(
                        fleet[lhs].position.east_m -
                                fleet[rhs].position.east_m,
                            fleet[lhs].position.north_m -
                                fleet[rhs].position.north_m);
                    if (separation < minimum_separation)
                    {
                        minimum_separation = separation;
                        minimum_step = step;
                        minimum_lhs = lhs;
                        minimum_rhs = rhs;
                    }
                }
            complete = planners[0].missionComplete() &&
                planners[1].missionComplete() && planners[2].missionComplete();
        }
        require(complete, "three whole-table coverage assignments did not finish");
        require(saw_peer_avoidance,
            "area coverage did not exercise DDS peer conflict avoidance");
        require(first_avoidance_step < 100,
            "three opening scans did not trigger the centre encounter");
        std::cout << "minimum fleet separation=" << minimum_separation
                  << " m at step=" << minimum_step
                  << " pair=" << 7201 + minimum_lhs << "/"
                  << 7201 + minimum_rhs << std::endl;
        require(minimum_separation >=
                environment::kSandTableCooperativeHorizontalConflictM - 0.02,
            "cooperative coverage violated aircraft separation");

        std::cout << "Sand-table whole-area inspection tests passed."
                  << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[FAIL] " << error.what() << std::endl;
        return 1;
    }
}
