#pragma once

#include <cstdint>
#include <vector>

#include "multi_uav/core/Types.hpp"
#include "multi_uav/monitoring/system_monitor.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/monitoring/system_monitor_node.hpp"

namespace multi_uav
{
	namespace frontend
	{

		struct FrontendSnapshot
		{
			std::uint64_t timestamp_ms = 0;

			bool experiment_running = false;

			bool communication_healthy = false;

			std::uint64_t dropped_state_count = 0;

			double max_compute_time_ms = 0.0;

			std::vector<monitoring::UAVStatus> uavs;
		};


		class ReadonlyFrontendGateway
		{
		public:

			ReadonlyFrontendGateway(
				monitoring::SystemStatusDataCollector& collector,
				monitoring::SystemMonitorNode& monitor);


			FrontendSnapshot snapshot(
				std::uint64_t timestamp_ms) const;


		private:

			monitoring::SystemStatusDataCollector& collector_;

			monitoring::SystemMonitorNode& monitor_;
		};


	} // namespace frontend
} // namespace multi_uav