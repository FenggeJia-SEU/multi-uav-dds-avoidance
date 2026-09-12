#include "multi_uav/platform/Ros2OdometryStateProvider.hpp"

#include <cmath>

namespace multi_uav
{
namespace platform
{
namespace
{

bool hasValidPhysicalEnvelope(
	const Ros2OdometryStateProviderConfig& config)
{
	return std::isfinite(config.max_horizontal_position_m) &&
		config.max_horizontal_position_m > 0.0 &&
		std::isfinite(config.min_up_m) && std::isfinite(config.max_up_m) &&
		config.max_up_m > config.min_up_m &&
		std::isfinite(config.max_horizontal_speed_mps) &&
		config.max_horizontal_speed_mps > 0.0 &&
		std::isfinite(config.max_vertical_speed_mps) &&
		config.max_vertical_speed_mps > 0.0;
}

} // namespace

double quaternionToYaw(double x, double y, double z, double w)
{
	return std::atan2(2.0 * (w * z + x * y),
		1.0 - 2.0 * (y * y + z * z));
}

CurrentVehicleState odometryToCurrentVehicleState(
	const nav_msgs::msg::Odometry& message)
{
	CurrentVehicleState state;
	const auto& stamp = message.header.stamp;
	if (stamp.sec < 0 || stamp.nanosec >= 1000000000U)
	{
		return state;
	}
	const auto& orientation = message.pose.pose.orientation;
	const double orientation_norm_squared =
		orientation.x * orientation.x + orientation.y * orientation.y +
		orientation.z * orientation.z + orientation.w * orientation.w;
	if (!std::isfinite(orientation_norm_squared) ||
		orientation_norm_squared <= 1e-12)
	{
		return state;
	}
	const double inverse_orientation_norm =
		1.0 / std::sqrt(orientation_norm_squared);

	state.timestamp_ms = static_cast<core::TimestampMs>(stamp.sec) * 1000ULL +
		static_cast<core::TimestampMs>(stamp.nanosec) / 1000000ULL;
	state.position_x_m = message.pose.pose.position.x;
	state.position_y_m = message.pose.pose.position.y;
	state.position_z_m = message.pose.pose.position.z;
	state.velocity_x_mps = message.twist.twist.linear.x;
	state.velocity_y_mps = message.twist.twist.linear.y;
	state.velocity_z_mps = message.twist.twist.linear.z;
	state.yaw_rad = quaternionToYaw(
		orientation.x * inverse_orientation_norm,
		orientation.y * inverse_orientation_norm,
		orientation.z * inverse_orientation_norm,
		orientation.w * inverse_orientation_norm);
	state.valid = state.timestamp_ms != 0 &&
		std::isfinite(state.position_x_m) && std::isfinite(state.position_y_m) &&
		std::isfinite(state.position_z_m) && std::isfinite(state.velocity_x_mps) &&
		std::isfinite(state.velocity_y_mps) && std::isfinite(state.velocity_z_mps) &&
		std::isfinite(state.yaw_rad);
	return state;
}

bool isWithinOdometryStateEnvelope(
	const CurrentVehicleState& state,
	const Ros2OdometryStateProviderConfig& config)
{
	return state.valid && hasValidPhysicalEnvelope(config) &&
		std::hypot(state.position_x_m, state.position_y_m) <=
			config.max_horizontal_position_m &&
		state.position_z_m >= config.min_up_m &&
		state.position_z_m <= config.max_up_m &&
		std::hypot(state.velocity_x_mps, state.velocity_y_mps) <=
			config.max_horizontal_speed_mps &&
		std::fabs(state.velocity_z_mps) <= config.max_vertical_speed_mps;
}

Ros2OdometryStateProvider::Ros2OdometryStateProvider(
	rclcpp::Node& node,
	const Ros2OdometryStateProviderConfig& config)
	: config_(config)
{
	if (isConfigurationValid())
	{
		subscription_ = node.create_subscription<nav_msgs::msg::Odometry>(
			config_.odometry_topic,
			rclcpp::QoS(config_.qos_depth),
			[this](const nav_msgs::msg::Odometry::SharedPtr message)
			{
				callback(message);
			});
	}
}

VendorVehicleStateStatus Ros2OdometryStateProvider::currentState(
	core::TimestampMs now_ms,
	core::TimestampMs max_state_age_ms,
	CurrentVehicleState& output) const
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (!has_state_)
	{
		output = CurrentVehicleState();
		return VendorVehicleStateStatus::Invalid;
	}
	output = latest_state_;
	return classifyVehicleState(output, now_ms, max_state_age_ms);
}

bool Ros2OdometryStateProvider::isConfigurationValid() const
{
	return !config_.odometry_topic.empty() &&
		config_.odometry_topic.front() == '/' && config_.qos_depth != 0 &&
		hasValidPhysicalEnvelope(config_);
}

const std::string& Ros2OdometryStateProvider::odometryTopic() const
{
	return config_.odometry_topic;
}

void Ros2OdometryStateProvider::callback(
	const nav_msgs::msg::Odometry::SharedPtr message)
{
	if (!message)
	{
		return;
	}
	CurrentVehicleState state = odometryToCurrentVehicleState(*message);
	state.valid = isWithinOdometryStateEnvelope(state, config_);
	std::lock_guard<std::mutex> lock(mutex_);
	latest_state_ = state;
	has_state_ = true;
}

} // namespace platform
} // namespace multi_uav
