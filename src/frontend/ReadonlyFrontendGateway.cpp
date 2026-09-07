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

			result.data_mode =
				FrontendDataMode::REALTIME;

			auto monitoring_input =
				collector_.readLatest();


			result.system_status.communication_health =
				monitoring_input.communication_healthy;


			result.system_status.dropped_state_count =
				monitoring_input.dropped_state_count;


			result.system_status.compute_time_ms =
				monitoring_input.max_compute_time_ms;


			result.uavs =
				monitor_.latestStatuses();


			result.alerts =
				monitor_.activeAlerts();


			return result;
		}


	} // namespace frontend
} // namespace multi_uav