#include "multi_uav/platform/Ros2VendorMissionCommandSink.hpp"

#include <cmath>
#include <exception>

namespace multi_uav
{
namespace platform
{

Ros2VendorMissionCommandSink::Ros2VendorMissionCommandSink(
	rclcpp::Node& node,
	const Ros2VendorMissionCommandSinkConfig& config)
	: config_(config), publisher_()
{
	if (isConfigurationValid())
	{
		publisher_ = node.create_publisher<std_msgs::msg::Float32MultiArray>(
			config_.mission_topic, rclcpp::QoS(config_.qos_depth));
	}
}

bool Ros2VendorMissionCommandSink::publish(
	const std::string& topic,
	const VendorMissionCommand& command)
{
	if (!isEnabled() || topic != config_.mission_topic)
	{
		return false;
	}
	for (float value : command.fields())
	{
		if (!std::isfinite(value))
		{
			return false;
		}
	}
	try
	{
		publisher_->publish(toRosMessage(command));
		return true;
	}
	catch (const std::exception&)
	{
		return false;
	}
}

bool Ros2VendorMissionCommandSink::isEnabled() const
{
	return isConfigurationValid() && static_cast<bool>(publisher_);
}

bool Ros2VendorMissionCommandSink::isConfigurationValid() const
{
	return config_.output_enabled && !config_.mission_topic.empty() &&
		config_.mission_topic.front() == '/' && config_.qos_depth != 0;
}

const std::string& Ros2VendorMissionCommandSink::missionTopic() const
{
	return config_.mission_topic;
}

std_msgs::msg::Float32MultiArray
	Ros2VendorMissionCommandSink::toRosMessage(
		const VendorMissionCommand& command)
{
	std_msgs::msg::Float32MultiArray message;
	const std::array<float, 11> fields = command.fields();
	message.data.assign(fields.begin(), fields.end());
	return message;
}

} // namespace platform
} // namespace multi_uav
