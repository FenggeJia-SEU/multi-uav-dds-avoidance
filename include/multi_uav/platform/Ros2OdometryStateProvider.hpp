#pragma once

#include <cstddef>
#include <mutex>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "multi_uav/platform/VendorMissionAdapter.hpp"

namespace multi_uav
{
namespace platform
{

double quaternionToYaw(double x, double y, double z, double w);

CurrentVehicleState odometryToCurrentVehicleState(
	const nav_msgs::msg::Odometry& message);

struct Ros2OdometryStateProviderConfig
{
	std::string odometry_topic;
	std::size_t qos_depth = 10;
	double max_horizontal_position_m = 0.0;
	double min_up_m = 0.0;
	double max_up_m = 0.0;
	double max_horizontal_speed_mps = 0.0;
	double max_vertical_speed_mps = 0.0;
};

bool isWithinOdometryStateEnvelope(
	const CurrentVehicleState& state,
	const Ros2OdometryStateProviderConfig& config);

/** ROS2 state source with freshness and explicit physical-envelope checks. */
class Ros2OdometryStateProvider final : public IVendorVehicleStateProvider
{
public:
	Ros2OdometryStateProvider(
		rclcpp::Node& node,
		const Ros2OdometryStateProviderConfig& config);

	VendorVehicleStateStatus currentState(
		core::TimestampMs now_ms,
		core::TimestampMs max_state_age_ms,
		CurrentVehicleState& output) const override;

	bool isConfigurationValid() const;
	const std::string& odometryTopic() const;

private:
	void callback(const nav_msgs::msg::Odometry::SharedPtr message);

	Ros2OdometryStateProviderConfig config_;
	mutable std::mutex mutex_;
	CurrentVehicleState latest_state_;
	bool has_state_ = false;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};

} // namespace platform
} // namespace multi_uav
