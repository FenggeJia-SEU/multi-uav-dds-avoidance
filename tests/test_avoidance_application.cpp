#include "multi_uav/application/AvoidanceApplication.hpp"
#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/avoidance/StopOnConflictPlanner.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;

	bool check(bool condition, const std::string& name)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << name << std::endl;
			return false;
		}

		return true;
	}

	core::Velocity3D velocity(double east, double north, double up)
	{
		core::Velocity3D result;
		result.east_mps = east;
		result.north_mps = north;
		result.up_mps = up;
		return result;
	}

	bool sameVelocity(
		const core::Velocity3D& lhs,
		const core::Velocity3D& rhs)
	{
		return lhs.east_mps == rhs.east_mps &&
			lhs.north_mps == rhs.north_mps &&
			lhs.up_mps == rhs.up_mps;
	}

	struct CallOrder
	{
		std::vector<std::string> events;
	};

	core::UavState state(
		core::UavId id,
		core::TimestampMs timestamp_ms,
		double east)
	{
		core::UavState result;
		result.uav_id = id;
		result.timestamp_ms = timestamp_ms;
		result.position.east_m = east;
		result.position.north_m = 2.0 * east;
		result.position.up_m = 10.0;
		result.velocity = velocity(1.0, -0.5, 0.25);
		return result;
	}

	detection::ConflictDetectionReport reportWithPeer()
	{
		detection::ConflictDetectionReport report;
		report.evaluation_timestamp_ms = 5000;
		report.self_state_status = detection::StateReadStatus::Fresh;
		report.has_aligned_self_state = true;
		report.self_source_timestamp_ms = 4800;
		report.aligned_self_state = state(1, 5000, 3.0);

		detection::PeerConflictEvaluation evaluation;
		evaluation.peer_source_timestamp_ms = 3500;
		evaluation.aligned_peer_state = state(2, 5000, 20.0);
		evaluation.conflict_result.self_id = 1;
		evaluation.conflict_result.peer_id = 2;
		evaluation.conflict_result.conflict = true;
		evaluation.conflict_result.tcpa_s = 4.0;
		evaluation.conflict_result.dcpa_3d_m = 2.0;
		evaluation.conflict_result.horizontal_separation_m = 1.5;
		evaluation.conflict_result.vertical_separation_m = 0.5;
		report.peer_evaluations.push_back(evaluation);
		return report;
	}

	class MockDetectionReportSource final :
		public application::IDetectionReportSource
	{
	public:
		detection::ConflictDetectionReport detect() override
		{
			++call_count;
			if (order != nullptr)
			{
				order->events.push_back("detect");
			}
			return report_to_return;
		}

		int call_count = 0;
		detection::ConflictDetectionReport report_to_return;
		CallOrder* order = nullptr;
	};

	class MockAvoidanceCommandService final :
		public application::IAvoidanceCommandService
	{
	public:
		avoidance::AvoidanceServicePlanStatus tryPlan(
			const detection::ConflictDetectionReport& report,
			const core::Velocity3D& preferred_velocity,
			core::AvoidanceCommand& output_command) override
		{
			++call_count;
			if (order != nullptr)
			{
				order->events.push_back("avoidance");
			}
			last_report = report;
			last_preferred_velocity = preferred_velocity;
			if (status_to_return ==
				avoidance::AvoidanceServicePlanStatus::Success)
			{
				output_command = command_to_return;
			}
			return status_to_return;
		}

		int call_count = 0;
		detection::ConflictDetectionReport last_report;
		core::Velocity3D last_preferred_velocity;
		core::AvoidanceCommand command_to_return;
		avoidance::AvoidanceServicePlanStatus status_to_return =
			avoidance::AvoidanceServicePlanStatus::Success;
		CallOrder* order = nullptr;
	};

	class MockCommandSink final : public application::ICommandSink
	{
	public:
		bool publish(const core::AvoidanceCommand& command) override
		{
			++call_count;
			if (order != nullptr)
			{
				order->events.push_back("sink");
			}
			last_command = command;
			return publish_result;
		}

		int call_count = 0;
		bool publish_result = true;
		core::AvoidanceCommand last_command;
		CallOrder* order = nullptr;
	};

	class RecordingPreferredVelocitySource final :
		public application::IPreferredVelocitySource
	{
	public:
		core::Velocity3D getPreferredVelocity() override
		{
			++call_count;
			if (order != nullptr)
			{
				order->events.push_back("preferred");
			}
			return value;
		}

		int call_count = 0;
		core::Velocity3D value = velocity(1.0, 0.0, 0.0);
		CallOrder* order = nullptr;
	};

	class RecordingPlanner final : public avoidance::IAvoidancePlanner
	{
	public:
		core::AvoidanceCommand plan(
			const avoidance::AvoidancePlanningContext& context) override
		{
			++call_count;
			last_context = context;
			core::AvoidanceCommand command;
			command.uav_id = context.self_state.uav_id;
			command.timestamp_ms = context.now_ms;
			command.active = true;
			command.desired_velocity = context.preferred_velocity;
			return command;
		}

		const char* name() const override
		{
			return "Recording";
		}

		int call_count = 0;
		avoidance::AvoidancePlanningContext last_context;
	};
}

int main()
{
	bool ok = true;

	{
		MockDetectionReportSource detection_source;
		detection_source.report_to_return = reportWithPeer();
		MockAvoidanceCommandService avoidance_service;
		avoidance_service.command_to_return.uav_id = 1;
		avoidance_service.command_to_return.timestamp_ms = 5000;
		avoidance_service.command_to_return.active = true;
		avoidance_service.command_to_return.desired_velocity =
			velocity(-1.0, 2.0, 0.0);
		MockCommandSink sink;
		application::AvoidanceApplication app(
			detection_source, avoidance_service, sink);
		const core::Velocity3D preferred = velocity(3.0, 1.0, 0.5);

		const bool result = app.step(preferred);

		ok = check(result, "complete chain reports publish success") && ok;
		ok = check(detection_source.call_count == 1,
			"detection called once") && ok;
		ok = check(avoidance_service.call_count == 1,
			"avoidance called once") && ok;
		ok = check(sink.call_count == 1,
			"sink called once") && ok;
		ok = check(sameVelocity(
			avoidance_service.last_preferred_velocity, preferred),
			"preferred velocity propagated") && ok;
		ok = check(sink.last_command.uav_id == 1 &&
			sink.last_command.timestamp_ms == 5000 &&
			sameVelocity(sink.last_command.desired_velocity,
				avoidance_service.command_to_return.desired_velocity),
			"generated command propagated to sink") && ok;
	}

	{
		MockDetectionReportSource detection_source;
		detection_source.report_to_return = reportWithPeer();
		RecordingPlanner planner;
		avoidance::AvoidanceService pure_service(planner);
		application::AvoidanceServiceAdapter avoidance_service(pure_service);
		MockCommandSink sink;
		application::AvoidanceApplication app(
			detection_source, avoidance_service, sink);

		app.step(velocity(2.0, 0.0, 0.0));

		ok = check(planner.call_count == 1,
			"real AvoidanceService called once") && ok;
		ok = check(planner.last_context.self_state.uav_id == 1 &&
			planner.last_context.self_state.timestamp_ms == 5000 &&
			planner.last_context.self_state.position.east_m == 3.0,
			"aligned self state reaches planner") && ok;
		ok = check(planner.last_context.neighbors.size() == 1 &&
			planner.last_context.neighbors[0].state.uav_id == 2 &&
			planner.last_context.neighbors[0].state.position.east_m == 20.0 &&
			planner.last_context.neighbors[0].conflict.peer_id == 2 &&
			planner.last_context.neighbors[0].conflict.conflict,
			"bound peer evaluation reaches planner") && ok;
		ok = check(
			planner.last_context.neighbors[0].communication.available &&
			planner.last_context.neighbors[0].communication.state_age_s == 1.5,
			"CommunicationQuality mapping reaches planner") && ok;
	}

	{
		MockDetectionReportSource detection_source;
		detection_source.report_to_return = reportWithPeer();
		MockAvoidanceCommandService avoidance_service;
		MockCommandSink sink;
		sink.publish_result = false;
		application::AvoidanceApplication app(
			detection_source, avoidance_service, sink);

		const bool result = app.step(velocity(1.0, 0.0, 0.0));

		ok = check(!result, "sink failure returned by application") && ok;
		ok = check(detection_source.call_count == 1 &&
			avoidance_service.call_count == 1 && sink.call_count == 1,
			"sink failure does not skip orchestration stages") && ok;
	}

	{
		MockDetectionReportSource detection_source;
		detection_source.report_to_return.evaluation_timestamp_ms = 7000;
		detection_source.report_to_return.self_state_status =
			detection::StateReadStatus::Fresh;
		detection_source.report_to_return.has_aligned_self_state = true;
		detection_source.report_to_return.aligned_self_state =
			state(5, 7000, 0.0);
		avoidance::StopOnConflictPlanner planner;
		avoidance::AvoidanceService pure_service(planner);
		application::AvoidanceServiceAdapter avoidance_service(pure_service);
		MockCommandSink sink;
		application::AvoidanceApplication app(
			detection_source, avoidance_service, sink);
		const core::Velocity3D preferred = velocity(4.0, -1.0, 0.25);

		const bool result = app.step(preferred);

		ok = check(result && sink.call_count == 1,
			"empty report still publishes command") && ok;
		ok = check(sink.last_command.uav_id == 5 &&
			sink.last_command.timestamp_ms == 7000 &&
			!sink.last_command.active &&
			sameVelocity(sink.last_command.desired_velocity, preferred),
			"empty report produces normal preferred command") && ok;
	}

	{
		MockDetectionReportSource detection_source;
		detection_source.report_to_return.evaluation_timestamp_ms = 8000;
		detection_source.report_to_return.self_state_status =
			detection::StateReadStatus::NotFound;
		detection_source.report_to_return.has_aligned_self_state = false;
		RecordingPlanner planner;
		avoidance::AvoidanceService pure_service(planner);
		application::AvoidanceServiceAdapter avoidance_service(pure_service);
		MockCommandSink sink;
		application::AvoidanceApplication app(
			detection_source, avoidance_service, sink);

		const bool result = app.step(velocity(2.0, 0.0, 0.0));

		ok = check(!result,
			"invalid self state returns application failure") && ok;
		ok = check(planner.call_count == 0,
			"invalid self state does not invoke planner") && ok;
		ok = check(sink.call_count == 0,
			"invalid self state does not publish command") && ok;
	}

	{
		detection::UavStateCache cache;
		cache.update(state(7, 9000, 0.0));
		cache.update(state(8, 9000, 10.0));
		detection::ConflictDetectionService detector;
		int now_calls = 0;
		application::DetectionReportSource source(
			cache, detector, 7,
			[&now_calls]() -> core::TimestampMs
			{
				++now_calls;
				return 9000;
			});

		const detection::ConflictDetectionReport report = source.detect();
		cache.update(state(8, 9100, 30.0));
		ok = check(now_calls == 1,
			"detection source evaluates injected time once") && ok;
		ok = check(report.has_aligned_self_state &&
			report.aligned_self_state.uav_id == 7,
			"concrete source aligns self state") && ok;
		ok = check(report.peer_evaluations.size() == 1 &&
			report.peer_evaluations[0].aligned_peer_state.uav_id == 8 &&
			report.peer_evaluations[0].peer_source_timestamp_ms == 9000 &&
			report.peer_evaluations[0].conflict_result.peer_id == 8,
			"concrete source preserves bound peer evaluation") && ok;
		ok = check(report.peer_evaluations[0].aligned_peer_state.position.east_m == 10.0,
			"returned report is an immutable snapshot of source input") && ok;
	}

	{
		MockDetectionReportSource detection_source;
		detection_source.report_to_return = reportWithPeer();
		MockAvoidanceCommandService avoidance_service;
		MockCommandSink sink;
		const core::Velocity3D preferred = velocity(2.0, 3.0, 0.0);
		application::FixedPreferredVelocitySource preferred_source(preferred);
		application::AvoidanceApplication app(
			detection_source, preferred_source, avoidance_service, sink);

		const bool result = app.step();
		ok = check(result && detection_source.call_count == 1 &&
			avoidance_service.call_count == 1 && sink.call_count == 1,
			"source-based application cycle succeeds") && ok;
		ok = check(sameVelocity(
			avoidance_service.last_preferred_velocity, preferred),
			"preferred velocity source reaches avoidance service") && ok;
		ok = check(preferred_source.getPreferredVelocity().east_mps == 2.0 &&
			preferred_source.getPreferredVelocity().north_mps == 3.0,
			"fixed preferred velocity source is stable") && ok;
	}

	{
		MockDetectionReportSource detection_source;
		detection_source.report_to_return.evaluation_timestamp_ms = 9100;
		detection_source.report_to_return.has_aligned_self_state = false;
		RecordingPlanner planner;
		avoidance::AvoidanceService pure_service(planner);
		application::AvoidanceServiceAdapter avoidance_service(pure_service);
		MockCommandSink sink;
		application::FixedPreferredVelocitySource preferred_source(
			velocity(1.0, 0.0, 0.0));
		application::AvoidanceApplication app(
			detection_source, preferred_source, avoidance_service, sink);

		const bool result = app.step();
		ok = check(!result && planner.call_count == 0 && sink.call_count == 0,
			"source-based invalid self cycle fails without planner or sink") && ok;
	}

	{
		CallOrder order;
		MockDetectionReportSource detection_source;
		detection_source.report_to_return = reportWithPeer();
		detection_source.order = &order;
		MockAvoidanceCommandService avoidance_service;
		avoidance_service.order = &order;
		MockCommandSink sink;
		sink.order = &order;
		RecordingPreferredVelocitySource preferred_source;
		preferred_source.order = &order;
		application::AvoidanceApplication app(
			detection_source, preferred_source, avoidance_service, sink);

		const bool result = app.step();
		const std::vector<std::string> expected =
			{"detect", "preferred", "avoidance", "sink"};
		ok = check(result && order.events == expected,
			"single-cycle call order is detect-preferred-avoidance-sink") && ok;
		ok = check(detection_source.call_count == 1 &&
			preferred_source.call_count == 1 &&
			avoidance_service.call_count == 1 && sink.call_count == 1,
			"single-cycle components are each called once") && ok;
	}

	if (!ok)
	{
		return 1;
	}

	std::cout << "All AvoidanceApplication tests passed." << std::endl;
	return 0;
}
