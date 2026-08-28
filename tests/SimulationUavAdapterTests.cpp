#include "multi_uav/simulation/SimulationUavAdapter.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace
{
	namespace core = multi_uav::core;
	namespace simulation = multi_uav::simulation;

	bool nearlyEqual(double actual, double expected)
	{
		return std::abs(actual - expected) <= 1.0e-9;
	}

	core::UavState makeState(
		core::UavId uav_id,
		core::TimestampMs timestamp_ms)
	{
		core::UavState state;
		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;
		return state;
	}

	core::AvoidanceCommand makeCommand(
		core::UavId uav_id,
		core::TimestampMs timestamp_ms,
		bool active,
		double east_mps,
		double north_mps,
		double up_mps)
	{
		core::AvoidanceCommand command;
		command.uav_id = uav_id;
		command.timestamp_ms = timestamp_ms;
		command.active = active;
		command.desired_velocity.east_mps = east_mps;
		command.desired_velocity.north_mps = north_mps;
		command.desired_velocity.up_mps = up_mps;
		return command;
	}

	bool testApplyCommandDoesNotAdvanceTime()
	{
		simulation::KinematicSimulator simulator(
			makeState(7, 1000),
			simulation::KinematicSimulatorConfig(100, 10.0));
		simulation::SimulationUavAdapter adapter(simulator);

		const core::AvoidanceCommand command =
			makeCommand(7, 1000, true, 2.0, 0.0, 0.0);

		return adapter.applyCommand(command) &&
			simulator.state().timestamp_ms == 1000 &&
			nearlyEqual(simulator.state().position.east_m, 0.0);
	}

	bool testInitialVelocityContinuesWithoutCommand()
	{
		core::UavState initial = makeState(14, 8000);
		initial.position.east_m = 1.0;
		initial.position.north_m = 2.0;
		initial.position.up_m = 3.0;
		initial.velocity.east_mps = 2.0;
		initial.velocity.north_mps = -1.0;
		initial.velocity.up_mps = 0.5;

		simulation::KinematicSimulator simulator(
			initial,
			simulation::KinematicSimulatorConfig(100, 10.0));
		simulation::SimulationUavAdapter adapter(simulator);

		return adapter.step() &&
			simulator.state().timestamp_ms == 8100 &&
			nearlyEqual(simulator.state().position.east_m, 1.2) &&
			nearlyEqual(simulator.state().position.north_m, 1.9) &&
			nearlyEqual(simulator.state().position.up_m, 3.05) &&
			nearlyEqual(simulator.state().velocity.east_mps, 2.0) &&
			nearlyEqual(simulator.state().velocity.north_mps, -1.0) &&
			nearlyEqual(simulator.state().velocity.up_mps, 0.5);
	}

	bool testInactiveCommandStillExecutesDesiredVelocity()
	{
		simulation::KinematicSimulator simulator(
			makeState(8, 2000),
			simulation::KinematicSimulatorConfig(100, 20.0));
		simulation::SimulationUavAdapter adapter(simulator);

		const core::AvoidanceCommand command =
			makeCommand(8, 2000, false, 2.0, -3.0, 1.0);

		if (!adapter.applyCommand(command) || !adapter.step())
		{
			return false;
		}

		core::UavState state;
		return adapter.readState(state) &&
			state.timestamp_ms == 2100 &&
			nearlyEqual(state.position.east_m, 0.2) &&
			nearlyEqual(state.position.north_m, -0.3) &&
			nearlyEqual(state.position.up_m, 0.1) &&
			nearlyEqual(state.velocity.east_mps, 2.0) &&
			nearlyEqual(state.velocity.north_mps, -3.0) &&
			nearlyEqual(state.velocity.up_mps, 1.0);
	}

	bool testSimulatorOwnsThreeDimensionalSpeedLimit()
	{
		simulation::KinematicSimulator simulator(
			makeState(9, 3000),
			simulation::KinematicSimulatorConfig(200, 5.0));
		simulation::SimulationUavAdapter adapter(simulator);

		const core::AvoidanceCommand command =
			makeCommand(9, 3000, true, 6.0, 8.0, 0.0);

		return adapter.applyCommand(command) &&
			adapter.step() &&
			simulator.state().timestamp_ms == 3200 &&
			nearlyEqual(simulator.state().velocity.east_mps, 3.0) &&
			nearlyEqual(simulator.state().velocity.north_mps, 4.0) &&
			nearlyEqual(simulator.state().position.east_m, 0.6) &&
			nearlyEqual(simulator.state().position.north_m, 0.8);
	}

	bool testMismatchedTargetIsRejectedWithoutReplacingCommand()
	{
		simulation::KinematicSimulator simulator(
			makeState(10, 4000),
			simulation::KinematicSimulatorConfig(100, 10.0));
		simulation::SimulationUavAdapter adapter(simulator);

		const core::AvoidanceCommand valid =
			makeCommand(10, 4000, true, 1.0, 0.0, 0.0);
		const core::AvoidanceCommand wrong_target =
			makeCommand(99, 4100, true, 9.0, 0.0, 0.0);

		return adapter.applyCommand(valid) &&
			!adapter.applyCommand(wrong_target) &&
			adapter.step() &&
			nearlyEqual(simulator.state().velocity.east_mps, 1.0) &&
			nearlyEqual(simulator.state().position.east_m, 0.1);
	}

	bool testInvalidVelocityIsRejected()
	{
		simulation::KinematicSimulator simulator(
			makeState(11, 5000),
			simulation::KinematicSimulatorConfig(100, 10.0));
		simulation::SimulationUavAdapter adapter(simulator);
		core::AvoidanceCommand invalid =
			makeCommand(11, 5000, true, 1.0, 0.0, 0.0);
		invalid.desired_velocity.up_mps =
			std::numeric_limits<double>::quiet_NaN();

		return !adapter.applyCommand(invalid) &&
			simulator.state().timestamp_ms == 5000;
	}

	bool testCommandFreshnessWindow()
	{
		simulation::KinematicSimulator simulator(
			makeState(14, 8000),
			simulation::KinematicSimulatorConfig(100, 10.0));
		simulation::SimulationUavAdapter adapter(simulator);

		// 恰好达到 300 ms 边界的指令仍然有效。
		const core::AvoidanceCommand boundary =
			makeCommand(14, 7700, true, 2.0, 0.0, 0.0);

		// 超过 300 ms 的指令必须被拒绝。
		const core::AvoidanceCommand stale =
			makeCommand(14, 7699, true, 8.0, 0.0, 0.0);

		// 仿真时钟尚未到达的未来指令也必须被拒绝。
		const core::AvoidanceCommand future =
			makeCommand(14, 8001, true, 9.0, 0.0, 0.0);

		return adapter.applyCommand(boundary) &&
			!adapter.applyCommand(stale) &&
			!adapter.applyCommand(future) &&
			adapter.step() &&
			simulator.state().timestamp_ms == 8100 &&
			nearlyEqual(
				simulator.state().velocity.east_mps, 2.0);
	}

	bool testResetClearsCachedCommand()
	{
		simulation::KinematicSimulator simulator(
			makeState(12, 6000),
			simulation::KinematicSimulatorConfig(100, 10.0));
		simulation::SimulationUavAdapter adapter(simulator);

		if (!adapter.applyCommand(
			makeCommand(12, 6000, true, 4.0, 0.0, 0.0)))
		{
			return false;
		}

		core::UavState reset_state = makeState(13, 7000);
		reset_state.position.east_m = 5.0;
		reset_state.position.north_m = 1.0;
		reset_state.position.up_m = 2.0;
		reset_state.velocity.east_mps = -2.0;
		reset_state.velocity.north_mps = 1.0;
		reset_state.velocity.up_mps = 0.5;

		return adapter.reset(reset_state) &&
			adapter.step() &&
			simulator.state().uav_id == 13 &&
			simulator.state().timestamp_ms == 7100 &&
			nearlyEqual(simulator.state().position.east_m, 4.8) &&
			nearlyEqual(simulator.state().position.north_m, 1.1) &&
			nearlyEqual(simulator.state().position.up_m, 2.05) &&
			nearlyEqual(simulator.state().velocity.east_mps, -2.0) &&
			nearlyEqual(simulator.state().velocity.north_mps, 1.0) &&
			nearlyEqual(simulator.state().velocity.up_mps, 0.5);
	}

	int fail(const char* name)
	{
		std::cerr << "[FAIL] " << name << std::endl;
		return EXIT_FAILURE;
	}

} // namespace

int main()
{
	if (!testApplyCommandDoesNotAdvanceTime())
	{
		return fail("applyCommand does not advance simulation time");
	}
	if (!testInitialVelocityContinuesWithoutCommand())
	{
		return fail("initial velocity continues without a command");
	}
	if (!testInactiveCommandStillExecutesDesiredVelocity())
	{
		return fail("inactive command executes desired velocity");
	}
	if (!testSimulatorOwnsThreeDimensionalSpeedLimit())
	{
		return fail("simulator owns speed limiting and timestamp update");
	}
	if (!testMismatchedTargetIsRejectedWithoutReplacingCommand())
	{
		return fail("mismatched target is rejected");
	}
	if (!testInvalidVelocityIsRejected())
	{
		return fail("non-finite velocity is rejected");
	}
	if (!testCommandFreshnessWindow())
	{
		return fail("command freshness window");
	}
	if (!testResetClearsCachedCommand())
	{
		return fail("reset clears the cached command");
	}

	std::cout << "[PASS] SimulationUavAdapter tests" << std::endl;
	return EXIT_SUCCESS;
}
