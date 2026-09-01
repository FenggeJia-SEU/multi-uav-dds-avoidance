#include "multi_uav/application/AvoidanceApplication.hpp"

#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"

namespace multi_uav
{
	namespace application
	{

		AvoidanceServiceAdapter::AvoidanceServiceAdapter(
			avoidance::AvoidanceService& service)
			: service_(service)
		{
		}

		avoidance::AvoidanceServicePlanStatus
			AvoidanceServiceAdapter::tryPlan(
			const detection::ConflictDetectionReport& report,
			const core::Velocity3D& preferred_velocity,
			core::AvoidanceCommand& output_command)
		{
			return service_.tryPlan(
				report, preferred_velocity, output_command);
		}

		AvoidanceApplication::AvoidanceApplication(
			IDetectionReportSource& detection_source,
			IAvoidanceCommandService& avoidance_service,
			ICommandSink& command_sink)
			: detection_source_(detection_source),
			  preferred_velocity_source_(nullptr),
			  avoidance_service_(avoidance_service),
			  command_sink_(command_sink)
		{
		}

		AvoidanceApplication::AvoidanceApplication(
			IDetectionReportSource& detection_source,
			IPreferredVelocitySource& preferred_velocity_source,
			IAvoidanceCommandService& avoidance_service,
			ICommandSink& command_sink)
			: detection_source_(detection_source),
			  preferred_velocity_source_(&preferred_velocity_source),
			  avoidance_service_(avoidance_service),
			  command_sink_(command_sink)
		{
		}

		bool AvoidanceApplication::step(
			const core::Velocity3D& preferred_velocity)
		{
			const detection::ConflictDetectionReport report =
				detection_source_.detect();
			return step(report, preferred_velocity);
		}

		bool AvoidanceApplication::step(
			const detection::ConflictDetectionReport& report,
			const core::Velocity3D& preferred_velocity)
		{
			core::AvoidanceCommand command;
			const avoidance::AvoidanceServicePlanStatus status =
				avoidance_service_.tryPlan(
					report, preferred_velocity, command);
			if (status != avoidance::AvoidanceServicePlanStatus::Success)
			{
				return false;
			}

			return command_sink_.publish(command);
		}

		bool AvoidanceApplication::step(
			const detection::ConflictDetectionReport& report)
		{
			if (preferred_velocity_source_ == nullptr)
			{
				return false;
			}

			return step(
				report,
				preferred_velocity_source_->getPreferredVelocity());
		}

		bool AvoidanceApplication::step()
		{
			if (preferred_velocity_source_ == nullptr)
			{
				return false;
			}

			const detection::ConflictDetectionReport report =
				detection_source_.detect();
			return step(report);
		}

	} // namespace application
} // namespace multi_uav
