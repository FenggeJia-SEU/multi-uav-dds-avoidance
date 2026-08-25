#pragma once

#include "multi_uav/application/ICommandSink.hpp"

namespace multi_uav
{
	namespace avoidance
	{
		class AvoidanceService;
		enum class AvoidanceServicePlanStatus;
	}

	namespace detection
	{
		struct ConflictDetectionReport;
	}

	namespace application
	{

		/**
		 * @brief Source for one complete, immutable detection evaluation.
		 *
		 * A future composition root may bind this port to a scheduled detection
		 * service. The application does not access a state cache or system clock.
		 */
		class IDetectionReportSource
		{
		public:
			virtual ~IDetectionReportSource() = default;

			virtual detection::ConflictDetectionReport detect() = 0;
		};

		/**
		 * @brief Application-facing port for avoidance command generation.
		 */
		class IAvoidanceCommandService
		{
		public:
			virtual ~IAvoidanceCommandService() = default;

			virtual avoidance::AvoidanceServicePlanStatus tryPlan(
				const detection::ConflictDetectionReport& report,
				const core::Velocity3D& preferred_velocity,
				core::AvoidanceCommand& output_command) = 0;
		};

		/**
		 * @brief Non-owning adapter for the existing pure AvoidanceService.
		 */
		class AvoidanceServiceAdapter final : public IAvoidanceCommandService
		{
		public:
			explicit AvoidanceServiceAdapter(
				avoidance::AvoidanceService& service);

			avoidance::AvoidanceServicePlanStatus tryPlan(
				const detection::ConflictDetectionReport& report,
				const core::Velocity3D& preferred_velocity,
				core::AvoidanceCommand& output_command) override;

		private:
			avoidance::AvoidanceService& service_;
		};

		/**
		 * @brief Runs one detection-to-command orchestration step.
		 *
		 * All dependencies are non-owning and must outlive this object.
		 */
		class AvoidanceApplication
		{
		public:
			AvoidanceApplication(
				IDetectionReportSource& detection_source,
				IAvoidanceCommandService& avoidance_service,
				ICommandSink& command_sink);

			bool step(const core::Velocity3D& preferred_velocity);

		private:
			IDetectionReportSource& detection_source_;
			IAvoidanceCommandService& avoidance_service_;
			ICommandSink& command_sink_;
		};

	} // namespace application
} // namespace multi_uav
