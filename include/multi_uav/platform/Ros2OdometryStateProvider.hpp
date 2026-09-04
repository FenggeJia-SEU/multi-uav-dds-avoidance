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
};

/** Optional ROS2 state source; it only caches Odometry and reports freshness. */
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
