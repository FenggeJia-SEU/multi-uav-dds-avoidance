#include "multi_uav/perception/PerceptionObstacleAvoidance.hpp"
#include "multi_uav/perception/PerceptionObstacleFusion.hpp"
#include "multi_uav/communication/MockCommunication.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace core = multi_uav::core;
namespace perception = multi_uav::perception;

namespace
{

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

core::ObjectDetection detection(
    std::uint64_t frame_id,
    core::TimestampMs timestamp,
    double center_x,
    double center_y)
{
    core::ObjectDetection value;
    value.source_id = 7201;
    value.frame_id = frame_id;
    value.detection_count = 1;
    value.capture_timestamp_ms = timestamp;
    value.valid_until_ms = timestamp + 600;
    value.class_id = 1;
    value.confidence = 0.9;
    value.center_x_norm = center_x;
    value.center_y_norm = center_y;
    value.width_norm = 0.1;
    value.height_norm = 0.12;
    return value;
}

core::ObjectDetection emptyFrame(
    std::uint64_t frame_id,
    core::TimestampMs timestamp)
{
    core::ObjectDetection value;
    value.source_id = 7201;
    value.frame_id = frame_id;
    value.capture_timestamp_ms = timestamp;
    value.valid_until_ms = timestamp + 600;
    return value;
}

core::UavState observer(core::TimestampMs timestamp)
{
    core::UavState value;
    value.uav_id = 7201;
    value.timestamp_ms = timestamp;
    value.position.east_m = 10.0;
    value.position.north_m = 20.0;
    value.position.up_m = 2.0;
    return value;
}

} // namespace

int main()
{
    try
    {
        perception::PerceptionObstacleFusion fusion;
        const auto accepted = fusion.ingest(
            {detection(1, 1000, 0.75, 0.25)}, {observer(1000)}, 1000);
        require(accepted.size() == 1 &&
            accepted[0].status == perception::PerceptionFusionStatus::ACCEPTED &&
            accepted[0].obstacle_count == 1,
            "fresh complete detection frame was not fused");
        const auto obstacles = fusion.activeObstacles(1000);
        require(obstacles.size() == 1 &&
            obstacles[0].center_enu_m.east_m > 10.0 &&
            obstacles[0].center_enu_m.north_m > 20.0 &&
            obstacles[0].center_enu_m.up_m == 0.0,
            "image right/top did not map to physical East/North on the ground");
        require(fusion.activeObstacles(1600).empty(),
            "expired obstacle remained active at the exclusive lease boundary");

        perception::NadirCameraProjectionConfig rotated_config;
        rotated_config.camera_yaw_rad = 1.5707963267948966;
        perception::PerceptionObstacleFusion rotated_fusion(rotated_config);
        rotated_fusion.ingest(
            {detection(1, 1000, 0.5, 0.25)}, {observer(1000)}, 1000);
        const auto rotated = rotated_fusion.activeObstacles(1000);
        require(rotated.size() == 1 &&
            rotated[0].center_enu_m.east_m > 10.0 &&
            std::abs(rotated[0].center_enu_m.north_m - 20.0) < 1e-9,
            "clockwise camera yaw did not rotate North into East");

        const auto cleared = fusion.ingest(
            {emptyFrame(2, 1700)}, {observer(1700)}, 1700);
        require(cleared[0].status == perception::PerceptionFusionStatus::EMPTY_FRAME &&
            fusion.activeObstacles(1700).empty(),
            "empty frame did not clear the source obstacle set");
        require(fusion.ingest({detection(1, 1800, 0.5, 0.5)},
            {observer(1800)}, 1800)[0].status ==
                perception::PerceptionFusionStatus::OUT_OF_ORDER_FRAME,
            "old frame replaced the per-source high-water mark");

        fusion.reset();
        require(fusion.ingest({detection(3, 2000, 0.5, 0.5)}, {}, 2000)[0].status ==
                perception::PerceptionFusionStatus::MISSING_OBSERVER_POSE,
            "metric obstacle was invented without an observer pose");
        require(fusion.ingest({detection(4, 2100, 0.5, 0.5)},
            {observer(1000)}, 2100)[0].status ==
                perception::PerceptionFusionStatus::STALE_OBSERVER_POSE,
            "stale observer pose was used for projection");

        perception::PerceptionObstacle obstacle;
        obstacle.source_id = 7201;
        obstacle.frame_id = 10;
        obstacle.capture_timestamp_ms = 3000;
        obstacle.valid_until_ms = 10000;
        obstacle.center_enu_m.east_m = 0.0;
        obstacle.center_enu_m.north_m = 0.0;
        obstacle.radius_m = 0.08;
        core::UavState self;
        self.uav_id = 7201;
        self.position.east_m = -0.7;
        self.position.north_m = 0.0;
        self.position.up_m = 0.8;
        core::Velocity3D preferred;
        preferred.east_mps = 0.35;
        preferred.up_mps = 0.03;
        perception::PerceptionObstacleAvoidance avoidance;
        const auto diverted = avoidance.adjust(self, preferred, {obstacle}, 3000);
        require(diverted.active && !diverted.stopped &&
            std::abs(diverted.desired_velocity.north_mps) > 0.01 &&
            std::abs(diverted.desired_velocity.up_mps - preferred.up_mps) < 1e-12,
            "recognized obstacle did not produce planar avoidance");

        const auto unchanged = avoidance.adjust(self, preferred, {obstacle}, 10000);
        require(!unchanged.active && unchanged.desired_velocity.east_mps ==
            preferred.east_mps && unchanged.desired_velocity.north_mps == 0.0,
            "expired obstacle changed the preferred velocity");

        double minimum_distance = 100.0;
        core::Position3D goal;
        goal.east_m = 0.8;
        goal.up_m = 0.8;
        for (int step = 0; step < 160; ++step)
        {
            const double east = goal.east_m - self.position.east_m;
            const double north = goal.north_m - self.position.north_m;
            const double distance = std::hypot(east, north);
            core::Velocity3D route;
            if (distance > 0.03)
            {
                route.east_mps = 0.35 * east / distance;
                route.north_mps = 0.35 * north / distance;
            }
            const auto adjusted = avoidance.adjust(self, route, {obstacle}, 3500);
            self.position.east_m += adjusted.desired_velocity.east_mps * 0.1;
            self.position.north_m += adjusted.desired_velocity.north_mps * 0.1;
            minimum_distance = std::min(minimum_distance,
                std::hypot(self.position.east_m, self.position.north_m));
        }
        require(minimum_distance >= obstacle.radius_m +
                avoidance.config().clearance_m - 0.025 &&
            std::hypot(self.position.east_m - goal.east_m,
                self.position.north_m - goal.north_m) < 0.12,
            "avoidance did not clear the obstacle and recover the route");

        // Exercise the actual transport-neutral OBJECT_DETECTION handoff. The
        // consumer must receive both pose and complete frame before it can
        // create a metric obstacle or alter a command.
        multi_uav::communication::MockCommunication camera_endpoint;
        multi_uav::communication::MockCommunication fusion_endpoint;
        require(camera_endpoint.start(7201) && fusion_endpoint.start(7400),
            "Mock perception endpoints failed to start");
        core::UavState transport_observer;
        transport_observer.uav_id = 7201;
        transport_observer.timestamp_ms = 5000;
        transport_observer.position.up_m = 0.8;
        require(camera_endpoint.publishState(transport_observer),
            "observer pose publication failed");
        core::ObjectDetection transported = detection(20, 5000, 0.8, 0.5);
        require(camera_endpoint.publishObjectDetection(transported),
            "OBJECT_DETECTION publication failed");
        perception::PerceptionObstacleFusion transport_fusion;
        const auto transport_updates = transport_fusion.ingest(
            fusion_endpoint.takeObjectDetections(),
            fusion_endpoint.takeReceivedStates(), 5000);
        require(transport_updates.size() == 1 &&
            transport_updates[0].status ==
                perception::PerceptionFusionStatus::ACCEPTED &&
            transport_fusion.activeObstacles(5000).size() == 1,
            "DDS-style detection and pose did not reach fusion atomically");
        transport_observer.velocity.east_mps = 0.35;
        const auto transport_avoidance = avoidance.adjust(
            transport_observer, transport_observer.velocity,
            transport_fusion.activeObstacles(5000), 5000);
        require(transport_avoidance.active,
            "transported detection did not constrain avoidance output");
        camera_endpoint.stop();
        fusion_endpoint.stop();

        std::cout << "OBJECT_DETECTION transport, projection, expiry and route recovery passed"
                  << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[PERCEPTION-FUSION-FAIL] " << error.what() << std::endl;
        return 1;
    }
}
