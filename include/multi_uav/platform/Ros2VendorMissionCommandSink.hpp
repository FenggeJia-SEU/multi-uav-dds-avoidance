#pragma once

#include <cstddef>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include "multi_uav/platform/VendorMissionAdapter.hpp"

namespace multi_uav
{
namespace platform
{

struct Ros2VendorMissionCommandSinkConfig
{
	bool output_enabled = false;
	std::string mission_topic;
	std::size_t qos_depth = 10;
};

/**
 * Optional ROS 2 transport only. It does not choose mapping semantics.
 * Construction with the default disabled configuration creates no publisher.
 */
class Ros2VendorMissionCommandSink final
	: public IVendorMissionCommandSink
{
public:
	Ros2VendorMissionCommandSink(
		rclcpp::Node& node,
		const Ros2VendorMissionCommandSinkConfig& config);

	bool publish(
		const std::string& topic,
		const VendorMissionCommand& command) override;

	bool isEnabled() const;
	bool isConfigurationValid() const;
	const std::string& missionTopic() const;

	static std_msgs::msg::Float32MultiArray toRosMessage(
		const VendorMissionCommand& command);

private:
	Ros2VendorMissionCommandSinkConfig config_;
	rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr publisher_;
};

} // namespace platform
} // namespace multi_uav
