#include "multi_uav/application/AvoidanceApplication.hpp"
#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/avoidance/StopOnConflictPlanner.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/simulation/KinematicSimulator.hpp"

#include <cmath>
#include <iostream>
#include <string>

namespace
{
	namespace application = multi_uav::application;
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;
	namespace simulation = multi_uav::simulation;

	bool check(bool condition, const std::string& name)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << name << std::endl;
			return false;
		}

		return true;
	}

	bool nearlyEqual(
		double actual,
		double expected,
		double tolerance = 1.0e-9)
	{
		return std::abs(actual - expected) <= tolerance;
	}

	core::Velocity3D velocity(double east, double north, double up)
	{
		core::Velocity3D result;
		result.east_mps = east;
		result.north_mps = north;
		result.up_mps = up;
		return result;
	}

	core::UavState state(
		core::UavId id,
		core::TimestampMs timestamp_ms,
		double east,
		double north,
		double up)
	{
		core::UavState result;
		result.uav_id = id;
		result.timestamp_ms = timestamp_ms;
		result.position.east_m = east;
		result.position.north_m = north;
		result.position.up_m = up;
		return result;
	}

	bool sameVelocity(
		const core::Velocity3D& lhs,
		const core::Velocity3D& rhs)
	{
		return nearlyEqual(lhs.east_mps, rhs.east_mps) &&
			nearlyEqual(lhs.north_mps, rhs.north_mps) &&
			nearlyEqual(lhs.up_mps, rhs.up_mps);
	}

	bool sameState(
		const core::UavState& lhs,
		const core::UavState& rhs)
	{
		return lhs.uav_id == rhs.uav_id &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			nearlyEqual(lhs.position.east_m, rhs.position.east_m) &&
			nearlyEqual(lhs.position.north_m, rhs.position.north_m) &&
			nearlyEqual(lhs.position.up_m, rhs.position.up_m) &&
			sameVelocity(lhs.velocity, rhs.velocity);
	}

	detection::ConflictDetectionReport validReport(
		const core::UavState& self_state)
	{
		detection::ConflictDetectionReport report;
		report.evaluation_timestamp_ms = self_state.timestamp_ms;
		report.self_state_status = detection::StateReadStatus::Fresh;
		report.has_aligned_self_state = true;
		report.self_source_timestamp_ms = self_state.timestamp_ms;
		report.aligned_self_state = self_state;
		return report;
	}

	class FixedDetectionReportSource final :
		public application::IDetectionReportSource
	{
	public:
		detection::ConflictDetectionReport detect() override
		{
			++call_count;
			return report;
		}

		int call_count = 0;
		detection::ConflictDetectionReport report;
	};

	class FixedCommandService final :
		public application::IAvoidanceCommandService
	{
	public:
		avoidance::AvoidanceServicePlanStatus tryPlan(
			const detection::ConflictDetectionReport&,
			const core::Velocity3D& preferred_velocity,
			core::AvoidanceCommand& output_command) override
		{
			++call_count;
			last_preferred_velocity = preferred_velocity;
			if (status == avoidance::AvoidanceServicePlanStatus::Success)
			{
				output_command = command;
			}
			return status;
		}

		int call_count = 0;
		avoidance::AvoidanceServicePlanStatus status =
			avoidance::AvoidanceServicePlanStatus::Success;
		core::AvoidanceCommand command;
		core::Velocity3D last_preferred_velocity;
	};

	class CountingPlanner final : public avoidance::IAvoidancePlanner
	{
	public:
		core::AvoidanceCommand plan(
			const avoidance::AvoidancePlanningContext& context) override
		{
			++call_count;
			core::AvoidanceCommand command;
			command.uav_id = context.self_state.uav_id;
			command.timestamp_ms = context.now_ms;
			command.desired_velocity = context.preferred_velocity;
			return command;
		}

		const char* name() const override
		{
			return "Counting";
		}

		int call_count = 0;
	};

	class SimulatorCommandSink final : public application::ICommandSink
	{
	public:
		explicit SimulatorCommandSink(
			simulation::KinematicSimulator& simulator)
			: simulator_(simulator)
		{
		}

		bool publish(const core::AvoidanceCommand& command) override
		{
			++publish_call_count;
			last_command = command;

			if (command.uav_id != simulator_.state().uav_id)
			{
				return false;
			}

			// active is semantic metadata, not a command-validity or
			// execution gate. Every valid command executes its own desired
			// velocity; the simulator alone applies its speed limit and clock.
			simulator_.step(command.desired_velocity);
			++step_call_count;
			return true;
		}

		int publish_call_count = 0;
		int step_call_count = 0;
		core::AvoidanceCommand last_command;

	private:
		simulation::KinematicSimulator& simulator_;
	};

	bool testActiveCommandUsesDesiredVelocityAndSimulatorLimit()
	{
		const core::UavState initial = state(7, 1000, 1.0, -2.0, 10.0);
		simulation::KinematicSimulator simulator(
			initial, simulation::KinematicSimulatorConfig(200, 5.0));
		FixedDetectionReportSource detection_source;
		detection_source.report = validReport(initial);
		FixedCommandService command_service;
		command_service.command.uav_id = 7;
		command_service.command.timestamp_ms = 1000;
		command_service.command.active = true;
		command_service.command.desired_velocity = velocity(6.0, 8.0, 0.0);
		SimulatorCommandSink sink(simulator);
		application::AvoidanceApplication app(
			detection_source, command_service, sink);

		const bool result = app.step(velocity(1.0, 0.0, 0.0));
		const core::UavState& next = simulator.state();

		return check(result, "active command application step succeeds") &&
			check(sink.publish_call_count == 1 && sink.step_call_count == 1,
				"active command reaches simulator exactly once") &&
			check(sameVelocity(next.velocity, velocity(3.0, 4.0, 0.0)),
				"simulator applies its own three-dimensional speed limit") &&
			check(nearlyEqual(next.position.east_m, 1.6) &&
				nearlyEqual(next.position.north_m, -1.2) &&
				nearlyEqual(next.position.up_m, 10.0),
				"position advances using simulator-limited command") &&
			check(next.timestamp_ms == 1200,
				"simulator step alone advances timestamp");
	}

	bool testInactiveCommandExecutesPreferredDesiredVelocity()
	{
		const core::UavState initial = state(8, 3000, -1.0, 2.0, 5.0);
		simulation::KinematicSimulator simulator(
			initial, simulation::KinematicSimulatorConfig(100, 20.0));
		FixedDetectionReportSource detection_source;
		detection_source.report = validReport(initial);
		avoidance::StopOnConflictPlanner planner;
		avoidance::AvoidanceService pure_service(planner);
		application::AvoidanceServiceAdapter command_service(pure_service);
		SimulatorCommandSink sink(simulator);
		application::AvoidanceApplication app(
			detection_source, command_service, sink);
		const core::Velocity3D preferred = velocity(2.0, -3.0, 1.0);

		const bool result = app.step(preferred);
		const core::UavState& next = simulator.state();

		return check(result, "inactive command application step succeeds") &&
			check(!sink.last_command.active,
				"no-conflict command is inactive metadata") &&
			check(sameVelocity(sink.last_command.desired_velocity, preferred),
				"preferred velocity becomes command desired velocity") &&
			check(sink.step_call_count == 1 &&
				sameVelocity(next.velocity, sink.last_command.desired_velocity),
				"inactive command still executes desired velocity") &&
			check(nearlyEqual(next.position.east_m, -0.8) &&
				nearlyEqual(next.position.north_m, 1.7) &&
				nearlyEqual(next.position.up_m, 5.1),
				"inactive preferred command advances position") &&
			check(next.timestamp_ms == 3100,
				"inactive command advances simulator timestamp");
	}

	bool testMismatchedTargetDoesNotStepSimulator()
	{
		const core::UavState initial = state(9, 4000, 3.0, 4.0, 5.0);
		simulation::KinematicSimulator simulator(
			initial, simulation::KinematicSimulatorConfig(100, 10.0));
		FixedDetectionReportSource detection_source;
		detection_source.report = validReport(initial);
		FixedCommandService command_service;
		command_service.command.uav_id = 99;
		command_service.command.timestamp_ms = 4000;
		command_service.command.active = true;
		command_service.command.desired_velocity = velocity(1.0, 2.0, 3.0);
		SimulatorCommandSink sink(simulator);
		application::AvoidanceApplication app(
			detection_source, command_service, sink);

		const bool result = app.step(velocity(4.0, 0.0, 0.0));

		return check(!result, "mismatched target returns failure") &&
			check(sink.publish_call_count == 1 && sink.step_call_count == 0,
				"mismatched target is rejected before simulator step") &&
			check(sameState(simulator.state(), initial),
				"mismatched target leaves state and timestamp unchanged");
	}

	bool testApplicationFailureDoesNotStepSimulator()
	{
		const core::UavState initial = state(10, 5000, 6.0, 7.0, 8.0);
		simulation::KinematicSimulator simulator(
			initial, simulation::KinematicSimulatorConfig(100, 10.0));
		FixedDetectionReportSource detection_source;
		detection_source.report.evaluation_timestamp_ms = 5000;
		detection_source.report.self_state_status =
			detection::StateReadStatus::NotFound;
		detection_source.report.has_aligned_self_state = false;
		CountingPlanner planner;
		avoidance::AvoidanceService pure_service(planner);
		application::AvoidanceServiceAdapter command_service(pure_service);
		SimulatorCommandSink sink(simulator);
		application::AvoidanceApplication app(
			detection_source, command_service, sink);

		const bool result = app.step(velocity(1.0, 0.0, 0.0));

		return check(!result, "invalid self state returns failure") &&
			check(planner.call_count == 0,
				"invalid self state does not invoke planner") &&
			check(sink.publish_call_count == 0 && sink.step_call_count == 0,
				"application failure does not publish or step simulator") &&
			check(sameState(simulator.state(), initial),
				"application failure leaves state and timestamp unchanged");
	}
}

int main()
{
	bool ok = true;

	ok = testActiveCommandUsesDesiredVelocityAndSimulatorLimit() && ok;
	ok = testInactiveCommandExecutesPreferredDesiredVelocity() && ok;
	ok = testMismatchedTargetDoesNotStepSimulator() && ok;
	ok = testApplicationFailureDoesNotStepSimulator() && ok;

	if (!ok)
	{
		return 1;
	}

	std::cout
		<< "All AvoidanceApplication-to-KinematicSimulator integration tests passed."
		<< std::endl;
	return 0;
}
