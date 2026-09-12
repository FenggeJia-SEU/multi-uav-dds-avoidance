#include "multi_uav/platform/Ros2VendorMissionCommandSink.hpp"
#include "multi_uav/platform/Ros2OdometryStateProvider.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>

namespace
{

using namespace multi_uav::platform;

void require(bool condition, const char* message)
{
	if (!condition)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		std::exit(1);
	}
}

class NeverResolvedMapper final : public IVendorMissionVelocityMapper
{
public:
	VendorMissionMappingStatus mapVelocity(
		const multi_uav::core::Velocity3D&,
		const CurrentVehicleState&,
		const PositionYawReference&,
		VendorMissionCommand&) const override
	{
		return VendorMissionMappingStatus::Unresolved;
	}
};

class ValidStateProvider final : public IVendorVehicleStateProvider
{
public:
	VendorVehicleStateStatus currentState(
		multi_uav::core::TimestampMs,
		multi_uav::core::TimestampMs,
		CurrentVehicleState& output) const override
	{
		output.valid = true;
		output.timestamp_ms = 1000;
		return VendorVehicleStateStatus::Valid;
	}
};

void testRosConversionAndTransportGate(rclcpp::Node& node)
{
	VendorMissionCommand command;
	command.yaw = 0.0F;
	command.yaw_rate = 1.0F;
	command.px = 2.0F;
	command.py = 3.0F;
	command.pz = 4.0F;
	command.vx = 5.0F;
	command.vy = 6.0F;
	command.vz = 7.0F;
	command.ax = 8.0F;
	command.ay = 9.0F;
	command.az = 10.0F;
	const auto message = Ros2VendorMissionCommandSink::toRosMessage(command);
	require(message.data.size() == 11, "ROS message has 11 fields");
	for (std::size_t index = 0; index < message.data.size(); ++index)
	{
		require(message.data[index] == static_cast<float>(index),
			"ROS message preserves confirmed field order");
	}

	Ros2VendorMissionCommandSinkConfig disabled_config;
	disabled_config.mission_topic = "/pr10_test/mission";
	Ros2VendorMissionCommandSink disabled(node, disabled_config);
	require(!disabled.isEnabled(), "ROS transport defaults disabled");
	require(!disabled.publish(disabled_config.mission_topic, command),
		"disabled ROS transport rejects publication");

	Ros2VendorMissionCommandSinkConfig enabled_config;
	enabled_config.output_enabled = true;
	enabled_config.mission_topic = "/pr10_test/mission";
	enabled_config.qos_depth = 3;
	Ros2VendorMissionCommandSink enabled(node, enabled_config);
	require(enabled.isEnabled(), "explicit test transport is enabled");
	require(enabled.missionTopic() == enabled_config.mission_topic,
		"configured topic is preserved");
	require(!enabled.publish("/pr10_test/other_mission", command),
		"transport rejects a topic mismatch");
	require(enabled.publish(enabled_config.mission_topic, command),
		"transport publishes converted message on test topic");
	VendorMissionCommand nonfinite = command;
	nonfinite.vx = std::numeric_limits<float>::quiet_NaN();
	require(!enabled.publish(enabled_config.mission_topic, nonfinite),
		"transport rejects a non-finite command even when called directly");

	NeverResolvedMapper unresolved;
	VendorMissionAdapterConfig adapter_config;
	adapter_config.output_enabled = true;
	adapter_config.mission_topic = enabled_config.mission_topic;
	adapter_config.publish_rate_hz = 20.0;
	RealUavVelocityResolver resolver = [](
		multi_uav::core::TimestampMs,
		multi_uav::core::Velocity3D& velocity)
	{
		velocity = multi_uav::core::Velocity3D();
		return RealUavCommandResolution::ConservativeStop;
	};
	ValidStateProvider state_provider;
	HoldReferencePosition reference_policy;
	VendorMissionAdapter adapter(
		adapter_config, resolver, state_provider, reference_policy,
		unresolved, enabled);
	require(adapter.tick(1000).status ==
		VendorMissionAdapterStatus::MappingUnresolved,
		"ROS sink cannot bypass unresolved mapping gate");
}

void testOdometryConversionAndQuaternionYaw()
{
	nav_msgs::msg::Odometry message;
	message.header.stamp.sec = 1700000000;
	message.header.stamp.nanosec = 500000000;
	message.pose.pose.position.x = 10.0;
	message.pose.pose.position.y = 20.0;
	message.pose.pose.position.z = 30.0;
	message.twist.twist.linear.x = 1.0;
	message.twist.twist.linear.y = 2.0;
	message.twist.twist.linear.z = 0.5;
	// Quaternion for +pi/2 yaw.
	message.pose.pose.orientation.z = 0.7071067811865476;
	message.pose.pose.orientation.w = 0.7071067811865476;
	const auto state = odometryToCurrentVehicleState(message);
	require(state.valid, "valid ROS Odometry converts to valid state");
	require(state.timestamp_ms == 1700000000500ULL,
		"Odometry stamp converts to epoch milliseconds");
	require(state.position_x_m == 10.0 && state.position_y_m == 20.0 &&
		state.position_z_m == 30.0, "Odometry position is preserved");
	require(state.velocity_x_mps == 1.0 && state.velocity_y_mps == 2.0 &&
		state.velocity_z_mps == 0.5, "Odometry velocity is preserved");
	require(std::fabs(state.yaw_rad - 1.5707963267948966) < 1e-12,
		"quaternion converts to yaw");

	Ros2OdometryStateProviderConfig envelope;
	envelope.odometry_topic = "/pr10_test/odom";
	envelope.max_horizontal_position_m = 25.0;
	envelope.min_up_m = -5.0;
	envelope.max_up_m = 30.0;
	envelope.max_horizontal_speed_mps = 3.0;
	envelope.max_vertical_speed_mps = 0.5;
	require(isWithinOdometryStateEnvelope(state, envelope),
		"exact odometry altitude and vertical-speed boundaries are accepted");

	CurrentVehicleState outside = state;
	outside.position_x_m = 25.001;
	outside.position_y_m = 0.0;
	require(!isWithinOdometryStateEnvelope(outside, envelope),
		"horizontal position outside the output envelope is rejected");
	outside = state;
	outside.position_z_m = -5.001;
	require(!isWithinOdometryStateEnvelope(outside, envelope),
		"altitude outside the output envelope is rejected");
	outside = state;
	outside.velocity_x_mps = 3.001;
	outside.velocity_y_mps = 0.0;
	require(!isWithinOdometryStateEnvelope(outside, envelope),
		"horizontal speed outside the output envelope is rejected");
	outside = state;
	outside.velocity_z_mps = -0.501;
	require(!isWithinOdometryStateEnvelope(outside, envelope),
		"vertical speed outside the output envelope is rejected");

	envelope.max_horizontal_position_m = 0.0;
	require(!isWithinOdometryStateEnvelope(state, envelope),
		"missing output state envelope fails closed");

	message.pose.pose.orientation.x = 0.0;
	message.pose.pose.orientation.y = 0.0;
	message.pose.pose.orientation.z = 0.0;
	message.pose.pose.orientation.w = 0.0;
	require(!odometryToCurrentVehicleState(message).valid,
		"zero-norm quaternion is rejected");
}

} // namespace

int main(int argc, char** argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<rclcpp::Node>("pr10_vendor_sink_test");
	testOdometryConversionAndQuaternionYaw();
	testRosConversionAndTransportGate(*node);
	rclcpp::shutdown();
	std::cout << "[PASS] ROS 2 vendor mission sink tests" << std::endl;
	return 0;
}
