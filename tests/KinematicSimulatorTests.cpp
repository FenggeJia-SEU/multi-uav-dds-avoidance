#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "multi_uav/core/Types.hpp"
#include "multi_uav/simulation/KinematicSimulator.hpp"

using multi_uav::core::UavState;
using multi_uav::core::Velocity3D;
using multi_uav::simulation::KinematicSimulator;
using multi_uav::simulation::KinematicSimulatorConfig;

namespace
{

	bool nearlyEqual(
		double actual,
		double expected,
		double tolerance = 1.0e-9
	)
	{
		return std::abs(actual - expected) <= tolerance;
	}

	UavState makeState(
		unsigned int uav_id,
		unsigned long long timestamp_ms,
		double east_m,
		double north_m,
		double up_m
	)
	{
		UavState state;
		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;
		state.position.east_m = east_m;
		state.position.north_m = north_m;
		state.position.up_m = up_m;
		return state;
	}

	Velocity3D makeVelocity(
		double east_mps,
		double north_mps,
		double up_mps
	)
	{
		Velocity3D velocity;
		velocity.east_mps = east_mps;
		velocity.north_mps = north_mps;
		velocity.up_mps = up_mps;
		return velocity;
	}

	bool sameState(const UavState& left, const UavState& right)
	{
		return left.uav_id == right.uav_id &&
			left.timestamp_ms == right.timestamp_ms &&
			nearlyEqual(left.position.east_m, right.position.east_m) &&
			nearlyEqual(left.position.north_m, right.position.north_m) &&
			nearlyEqual(left.position.up_m, right.position.up_m) &&
			nearlyEqual(left.velocity.east_mps, right.velocity.east_mps) &&
			nearlyEqual(left.velocity.north_mps, right.velocity.north_mps) &&
			nearlyEqual(left.velocity.up_mps, right.velocity.up_mps);
	}

	bool testFixedStepUpdate()
	{
		const UavState initial = makeState(7, 1000, 1.0, -2.0, 10.0);
		const KinematicSimulatorConfig config(100, 15.0);
		KinematicSimulator simulator(initial, config);

		simulator.step(makeVelocity(2.0, 3.0, -1.0));

		const UavState& state = simulator.state();
		return state.uav_id == 7 &&
			state.timestamp_ms == 1100 &&
			nearlyEqual(state.position.east_m, 1.2) &&
			nearlyEqual(state.position.north_m, -1.7) &&
			nearlyEqual(state.position.up_m, 9.9) &&
			nearlyEqual(state.velocity.east_mps, 2.0) &&
			nearlyEqual(state.velocity.north_mps, 3.0) &&
			nearlyEqual(state.velocity.up_mps, -1.0);
	}

	bool testHorizontalSpeedLimit()
	{
		const KinematicSimulatorConfig config(200, 5.0);

		KinematicSimulator simulator(
			makeState(1, 0, 0.0, 0.0, 50.0),
			config
		);

		// The 6-8-0 command has magnitude 10 and must become 3-4-0.
		simulator.step(makeVelocity(6.0, 8.0, 0.0));

		const UavState& state = simulator.state();
		return state.timestamp_ms == 200 &&
			nearlyEqual(state.position.east_m, 0.6) &&
			nearlyEqual(state.position.north_m, 0.8) &&
			nearlyEqual(state.position.up_m, 50.0) &&
			nearlyEqual(state.velocity.east_mps, 3.0) &&
			nearlyEqual(state.velocity.north_mps, 4.0) &&
			nearlyEqual(state.velocity.up_mps, 0.0);
	}
	bool testThreeDimensionalSpeedLimit()
	{
		const KinematicSimulatorConfig config(200, 6.5);

		KinematicSimulator simulator(
			makeState(1, 0, 0.0, 0.0, 50.0),
			config
		);

		// (3, 4, 12) 的三维模长为 13。
		// 最大速度为 6.5，因此三个分量都应乘以 0.5，
		// 限幅后的速度为 (1.5, 2.0, 6.0)。
		simulator.step(makeVelocity(3.0, 4.0, 12.0));

		const UavState& state = simulator.state();
		return state.timestamp_ms == 200 &&
			nearlyEqual(state.position.east_m, 0.3) &&
			nearlyEqual(state.position.north_m, 0.4) &&
			nearlyEqual(state.position.up_m, 51.2) &&
			nearlyEqual(state.velocity.east_mps, 1.5) &&
			nearlyEqual(state.velocity.north_mps, 2.0) &&
			nearlyEqual(state.velocity.up_mps, 6.0);
	}

	bool testReset()
	{
		const KinematicSimulatorConfig config(100, 15.0);
		KinematicSimulator simulator(
			makeState(1, 100, 1.0, 2.0, 3.0),
			config
		);
		simulator.step(makeVelocity(1.0, 0.0, 0.0));

		const UavState reset_state =
			makeState(9, 5000, -4.0, 5.0, 6.0);
		simulator.reset(reset_state);

		return sameState(simulator.state(), reset_state);
	}

	bool testDeterministicReplay()
	{
		const KinematicSimulatorConfig config(100, 12.0);

		const UavState initial = makeState(2, 400, 3.0, 4.0, 5.0);
		KinematicSimulator first(initial, config);
		KinematicSimulator second(initial, config);

		const std::vector<Velocity3D> commands = {
			makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(0.0, -3.0, 1.0),
			makeVelocity(20.0, 0.0, 0.0),
			makeVelocity(0.0, 0.0, 0.0)
		};

		for (const Velocity3D& command : commands)
		{
			first.step(command);
			second.step(command);
		}

		return sameState(first.state(), second.state());
	}

	bool testRejectedCommandDoesNotChangeState()
	{
		const KinematicSimulatorConfig config(100, 15.0);
		KinematicSimulator simulator(
			makeState(3, 900, 1.0, 2.0, 3.0),
			config
		);
		const UavState before = simulator.state();

		Velocity3D invalid_command;
		invalid_command.east_mps =
			std::numeric_limits<double>::quiet_NaN();

		bool threw = false;
		try
		{
			simulator.step(invalid_command);
		}
		catch (const std::invalid_argument&)
		{
			threw = true;
		}

		return threw && sameState(simulator.state(), before);
	}

	bool testInvalidConfigurationIsRejected()
	{
		const UavState initial = makeState(4, 0, 0.0, 0.0, 0.0);
		bool rejected_zero_period = false;
		bool rejected_negative_speed = false;

		try
		{
			KinematicSimulator simulator(
				initial,
				KinematicSimulatorConfig(0, 10.0)
			);
		}
		catch (const std::invalid_argument&)
		{
			rejected_zero_period = true;
		}

		try
		{
			KinematicSimulator simulator(
				initial,
				KinematicSimulatorConfig(100, -1.0)
			);
		}
		catch (const std::invalid_argument&)
		{
			rejected_negative_speed = true;
		}

		return rejected_zero_period && rejected_negative_speed;
	}

	struct TestCase
	{
		std::string name;
		bool (*run)();
	};

} // namespace

int main()
{
	const std::vector<TestCase> tests = {
		{ "Fixed-step position, velocity, and timestamp update", testFixedStepUpdate },
		{ "Horizontal velocity magnitude limit", testHorizontalSpeedLimit },
		{ "Three-dimensional velocity magnitude limit", testThreeDimensionalSpeedLimit },
		{ "Reset restores an explicit state", testReset },
		{ "Identical input produces an identical trajectory", testDeterministicReplay },
		{ "Invalid command is rejected atomically", testRejectedCommandDoesNotChangeState },
		{ "Invalid configuration is rejected", testInvalidConfigurationIsRejected }
	};

	int failed_count = 0;
	for (const TestCase& test : tests)
	{
		const bool passed = test.run();
		std::cout
			<< (passed ? "[PASS] " : "[FAIL] ")
			<< test.name
			<< std::endl;

		if (!passed)
		{
			++failed_count;
		}
	}

	if (failed_count == 0)
	{
		std::cout
			<< "All 6 kinematic simulator tests passed."
			<< std::endl;
		return 0;
	}

	std::cerr
		<< failed_count
		<< " kinematic simulator test(s) failed."
		<< std::endl;
	return 1;
}