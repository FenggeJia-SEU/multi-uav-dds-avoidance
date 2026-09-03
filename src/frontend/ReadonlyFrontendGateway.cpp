#include "multi_uav/frontend/ReadonlyFrontendGateway.hpp"

namespace multi_uav
{
	namespace frontend
	{


		ReadonlyFrontendGateway::ReadonlyFrontendGateway(
			monitoring::SystemStatusDataCollector& collector,
			monitoring::SystemMonitorNode& monitor)
			:
			collector_(collector),
			monitor_(monitor)
		{
		}


		FrontendSnapshot ReadonlyFrontendGateway::snapshot(
			std::uint64_t timestamp_ms) const
		{
			FrontendSnapshot result;

			result.timestamp_ms = timestamp_ms;


			auto monitoring_input =
				collector_.readLatest();


			result.experiment_running =
				monitoring_input.experiment_running;


			result.communication_healthy =
				monitoring_input.communication_healthy;


			result.dropped_state_count =
				monitoring_input.dropped_state_count;


			result.max_compute_time_ms =
				monitoring_input.max_compute_time_ms;


			result.uavs =
				monitor_.latestStatuses();


			return result;
		}


	} // namespace frontend
} // namespace multi_uav