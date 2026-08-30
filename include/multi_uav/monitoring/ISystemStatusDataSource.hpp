#pragma once

#include <cstdint>
#include <vector>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace monitoring
	{

		/**
		 * @brief One transport-neutral input snapshot for system monitoring.
		 *
		 * latest_uav_states contains at most one latest state per UAV. The
		 * monitoring application calculates state ages against its step time.
		 * dropped_state_count is cumulative for the current process session.
		 */
		struct SystemStatusMonitoringInput
		{
			bool experiment_running = false;
			bool communication_healthy = false;
			std::vector<core::UavState> latest_uav_states;
			std::uint64_t dropped_state_count = 0;
			double max_compute_time_ms = 0.0;
		};

		/**
		 * @brief Application input port for the latest monitoring data.
		 */
		class ISystemStatusDataSource
		{
		public:
			virtual ~ISystemStatusDataSource() = default;

			virtual SystemStatusMonitoringInput readLatest() = 0;
		};

	} // namespace monitoring
} // namespace multi_uav
