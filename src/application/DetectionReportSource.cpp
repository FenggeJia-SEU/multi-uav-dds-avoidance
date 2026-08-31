#include "multi_uav/application/DetectionReportSource.hpp"

#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"

namespace multi_uav
{
	namespace application
	{

	DetectionReportSource::DetectionReportSource(
		const detection::UavStateCache& state_cache,
		detection::ConflictDetectionService& detection_service,
		core::UavId self_id,
		EvaluationTimeProvider evaluation_time_provider)
		: state_cache_(state_cache),
		  detection_service_(detection_service),
		  self_id_(self_id),
		  evaluation_time_provider_(evaluation_time_provider)
	{
	}

	detection::ConflictDetectionReport DetectionReportSource::detect()
	{
		return detection_service_.detectAll(
			state_cache_, self_id_, evaluation_time_provider_());
	}

	} // namespace application
} // namespace multi_uav
