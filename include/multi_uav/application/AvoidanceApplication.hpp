#pragma once

#include <functional>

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
		class ConflictDetectionService;
		class UavStateCache;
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

		class IPreferredVelocitySource
		{
		public:
			virtual ~IPreferredVelocitySource() = default;
			virtual core::Velocity3D getPreferredVelocity() = 0;
		};

		class FixedPreferredVelocitySource final :
			public IPreferredVelocitySource
		{
		public:
			explicit FixedPreferredVelocitySource(
				const core::Velocity3D& velocity);
			core::Velocity3D getPreferredVelocity() override;

		private:
			core::Velocity3D velocity_;
		};

		class DetectionReportSource final : public IDetectionReportSource
		{
		public:
			using EvaluationTimeProvider =
				std::function<core::TimestampMs()>;

			DetectionReportSource(
				const detection::UavStateCache& state_cache,
				detection::ConflictDetectionService& detection_service,
				core::UavId self_id,
				EvaluationTimeProvider evaluation_time_provider);

			detection::ConflictDetectionReport detect() override;

		private:
			const detection::UavStateCache& state_cache_;
			detection::ConflictDetectionService& detection_service_;
			core::UavId self_id_;
			EvaluationTimeProvider evaluation_time_provider_;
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

			AvoidanceApplication(
				IDetectionReportSource& detection_source,
				IPreferredVelocitySource& preferred_velocity_source,
				IAvoidanceCommandService& avoidance_service,
				ICommandSink& command_sink);

			bool step(const core::Velocity3D& preferred_velocity);
			bool step();

		private:
			IDetectionReportSource& detection_source_;
			IPreferredVelocitySource* preferred_velocity_source_;
			IAvoidanceCommandService& avoidance_service_;
			ICommandSink& command_sink_;
		};

	} // namespace application
} // namespace multi_uav
