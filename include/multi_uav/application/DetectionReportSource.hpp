#pragma once

#include <functional>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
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
		 */
		class IDetectionReportSource
		{
		public:
			virtual ~IDetectionReportSource() = default;

			virtual detection::ConflictDetectionReport detect() = 0;
		};

		/**
		 * @brief Binds the detection service to a cache, local UAV and clock.
		 */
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

	} // namespace application
} // namespace multi_uav
