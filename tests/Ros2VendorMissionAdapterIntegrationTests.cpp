#include "multi_uav/platform/Ros2OdometryStateProvider.hpp"
#include "multi_uav/platform/Ros2VendorMissionCommandSink.hpp"
#include "multi_uav/platform/RealUavUdpCommandIngress.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

namespace
{

using namespace std::chrono_literals;
using namespace multi_uav::platform;

void require(bool condition, const char* message)
{
	if (!condition)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		std::exit(1);
	}
}

void spinUntil(
	rclcpp::executors::SingleThreadedExecutor& executor,
	const std::function<bool()>& predicate)
{
	for (int attempt = 0; attempt < 200; ++attempt)
	{
		executor.spin_some();
		if (predicate())
		{
			return;
		}
		std::this_thread::sleep_for(5ms);
	}
	require(predicate(), "ROS 2 graph delivered the expected sample");
}

nav_msgs::msg::Odometry makeOdometry(
	std::int32_t seconds, std::uint32_t nanoseconds)
{
	nav_msgs::msg::Odometry message;
	message.header.stamp.sec = seconds;
	message.header.stamp.nanosec = nanoseconds;
	message.pose.pose.position.x = 10.0;
	message.pose.pose.position.y = 20.0;
	message.pose.pose.position.z = 30.0;
	message.twist.twist.linear.x = 1.0;
	message.twist.twist.linear.y = 2.0;
	message.twist.twist.linear.z = 0.5;
	// Quaternion for a +pi/2 yaw.
	message.pose.pose.orientation.z = 0.7071067811865476;
	message.pose.pose.orientation.w = 0.7071067811865476;
	return message;
}

void assertMissionFields(
	const std_msgs::msg::Float32MultiArray& message,
	float px, float py, float pz,
	float vx, float vy, float vz,
	float yaw)
{
	require(message.data.size() == 11, "mission message has exactly 11 fields");
	require(message.data[0] == yaw, "field 0 is yaw");
	require(message.data[1] == 0.0F, "field 1 is zero yaw-rate");
	require(message.data[2] == px && message.data[3] == py &&
		message.data[4] == pz, "fields 2-4 preserve held position");
	require(message.data[5] == vx && message.data[6] == vy &&
		message.data[7] == vz, "fields 5-7 preserve mapped velocity");
	require(message.data[8] == 0.0F && message.data[9] == 0.0F &&
		message.data[10] == 0.0F, "fields 8-10 are zero acceleration");
}

void testOdometryToMissionChain(
	const std::shared_ptr<rclcpp::Node>& source_node)
{
	auto provider_node = std::make_shared<rclcpp::Node>(
		"pr10_state_provider_integration");
	auto sink_node = std::make_shared<rclcpp::Node>(
		"pr10_mission_sink_integration");
	auto observer_node = std::make_shared<rclcpp::Node>(
		"pr10_mission_observer_integration");

	Ros2OdometryStateProviderConfig provider_config;
	provider_config.odometry_topic = "/pr10_test/odom";
	provider_config.qos_depth = 10;
	provider_config.max_horizontal_position_m = 100.0;
	provider_config.min_up_m = -5.0;
	provider_config.max_up_m = 50.0;
	provider_config.max_horizontal_speed_mps = 10.0;
	provider_config.max_vertical_speed_mps = 2.0;
	Ros2OdometryStateProvider provider(*provider_node, provider_config);
	require(provider.isConfigurationValid(), "Odometry provider config is valid");

	Ros2VendorMissionCommandSinkConfig sink_config;
	sink_config.output_enabled = true;
	sink_config.mission_topic = "/pr10_test/mission";
	sink_config.qos_depth = 10;
	Ros2VendorMissionCommandSink sink(*sink_node, sink_config);
	require(sink.isEnabled(), "mission sink is explicitly enabled for test topic");

	const auto odom_publisher = source_node->create_publisher<nav_msgs::msg::Odometry>(
		"/pr10_test/odom", rclcpp::QoS(10));
	std_msgs::msg::Float32MultiArray latest_mission;
	std::size_t mission_count = 0;
	const auto mission_subscription = observer_node->create_subscription<
		std_msgs::msg::Float32MultiArray>(
		"/pr10_test/mission", rclcpp::QoS(10),
		[&latest_mission, &mission_count](
			const std_msgs::msg::Float32MultiArray::SharedPtr message)
		{
			latest_mission = *message;
			++mission_count;
		});

	RealUavUdpCommandIngressConfig ingress_config;
	ingress_config.expected_uav_id = 3;
	ingress_config.max_validity_window_ms = 300;
	ingress_config.max_future_skew_ms = 100;
	ingress_config.max_horizontal_speed_mps = 5.0;
	ingress_config.max_vertical_speed_mps = 2.0;
	RealUavUdpCommandIngress ingress(ingress_config);
	const std::string command =
		"AVOIDANCE_COMMAND_V1,3,1000,1300,1,1.0,2.0,0.5";
	require(ingress.processDatagram(
		command.data(), command.size(), 1000) ==
		RealUavUdpCommandIngressStatus::Accepted,
		"fresh PR6 command establishes the velocity source");

	HoldReferencePosition reference_policy;
	EnuToVendorNeuFrameTransform production_transform;
	MixedPositionVelocityMissionMapper mapper(production_transform);
	VendorMissionAdapterConfig adapter_config;
	adapter_config.output_enabled = true;
	adapter_config.allow_nonzero_velocity = true;
	adapter_config.mission_topic = "/pr10_test/mission";
	adapter_config.publish_rate_hz = 20.0;
	adapter_config.max_state_age_ms = 300;
	VendorMissionAdapter adapter(
		adapter_config,
		[&ingress](multi_uav::core::TimestampMs now,
			multi_uav::core::Velocity3D& velocity)
		{
			return ingress.resolveVelocity(now, velocity);
		},
		provider, reference_policy, mapper, sink);

	rclcpp::executors::SingleThreadedExecutor executor;
	executor.add_node(source_node);
	executor.add_node(provider_node);
	executor.add_node(sink_node);
	executor.add_node(observer_node);

	odom_publisher->publish(makeOdometry(1, 0));
	spinUntil(executor, [&provider]()
	{
		CurrentVehicleState state;
		return provider.currentState(1000, 300, state) ==
			VendorVehicleStateStatus::Valid;
	});

	const auto fresh = adapter.tick(1000);
	require(fresh.status == VendorMissionAdapterStatus::Published,
		"fresh Odometry maps and publishes once");
	require(fresh.resolution == RealUavCommandResolution::FreshCommand,
		"fresh PR6 command is selected");
	spinUntil(executor, [&mission_count]() { return mission_count == 1; });
	assertMissionFields(latest_mission, 10.0F, 20.0F, 30.0F,
		2.0F, 1.0F, 0.5F,
		static_cast<float>(1.5707963267948966));

	const auto stale = adapter.tick(1301);
	require(stale.status == VendorMissionAdapterStatus::Published &&
		stale.state_status == VendorVehicleStateStatus::Stale,
		"stale Odometry publishes a held-reference conservative stop");
	spinUntil(executor, [&mission_count]() { return mission_count == 2; });
	assertMissionFields(latest_mission, 10.0F, 20.0F, 30.0F,
		0.0F, 0.0F, 0.0F,
		static_cast<float>(1.5707963267948966));

	odom_publisher->publish(makeOdometry(0, 0));
	spinUntil(executor, [&provider]()
	{
		CurrentVehicleState state;
		return provider.currentState(1000, 300, state) ==
			VendorVehicleStateStatus::Invalid;
	});
	const auto invalid = adapter.tick(1000);
	require(invalid.status == VendorMissionAdapterStatus::Published &&
		invalid.state_status == VendorVehicleStateStatus::Invalid,
		"invalid Odometry publishes a held-reference conservative stop");
	spinUntil(executor, [&mission_count]() { return mission_count == 3; });
	assertMissionFields(latest_mission, 10.0F, 20.0F, 30.0F,
		0.0F, 0.0F, 0.0F,
		static_cast<float>(1.5707963267948966));

	nav_msgs::msg::Odometry outside_envelope = makeOdometry(1, 100000000);
	outside_envelope.pose.pose.position.x = 100.001;
	outside_envelope.pose.pose.position.y = 0.0;
	odom_publisher->publish(outside_envelope);
	spinUntil(executor, [&provider]()
	{
		CurrentVehicleState state;
		const auto status = provider.currentState(1100, 300, state);
		return status == VendorVehicleStateStatus::Invalid &&
			state.timestamp_ms == 1100 && state.position_x_m == 100.001;
	});
	const auto physical_stop = adapter.tick(1100);
	require(physical_stop.status == VendorMissionAdapterStatus::Published &&
		physical_stop.state_status == VendorVehicleStateStatus::Invalid,
		"out-of-envelope Odometry publishes only a held-reference stop");
	spinUntil(executor, [&mission_count]() { return mission_count == 4; });
	assertMissionFields(latest_mission, 10.0F, 20.0F, 30.0F,
		0.0F, 0.0F, 0.0F,
		static_cast<float>(1.5707963267948966));

	// Refresh state while retaining the original hold reference. The PR6
	// command has expired at 1301, so the adapter must publish a conservative
	// stop: held position/yaw and zero velocity.
	odom_publisher->publish(makeOdometry(1, 301000000));
	spinUntil(executor, [&provider]()
	{
		CurrentVehicleState state;
		return provider.currentState(1301, 300, state) ==
			VendorVehicleStateStatus::Valid;
	});
	const auto stopped = adapter.tick(1301);
	require(stopped.status == VendorMissionAdapterStatus::Published,
		"fresh state permits conservative-stop publication");
	require(stopped.resolution == RealUavCommandResolution::ConservativeStop,
		"expired PR6 command selects conservative stop");
	spinUntil(executor, [&mission_count]() { return mission_count == 5; });
	assertMissionFields(latest_mission, 10.0F, 20.0F, 30.0F,
		0.0F, 0.0F, 0.0F,
		static_cast<float>(1.5707963267948966));

	(void)mission_subscription;
}

} // namespace

int main(int argc, char** argv)
{
	rclcpp::init(argc, argv);
	auto source_node = std::make_shared<rclcpp::Node>(
		"pr10_odom_source_integration");
	testOdometryToMissionChain(source_node);
	rclcpp::shutdown();
	std::cout << "[PASS] ROS 2 vendor mission adapter integration tests"
		<< std::endl;
	return 0;
}
