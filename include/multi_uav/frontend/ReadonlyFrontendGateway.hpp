#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "multi_uav/core/Types.hpp"
#include "multi_uav/monitoring/system_monitor.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/monitoring/system_monitor_node.hpp"

namespace multi_uav
{
	namespace frontend
	{
		enum class FrontendDataMode
		{
			REALTIME,
			REPLAY,
			DEMO
		};

		struct FrontendSystemStatus
		{
			bool communication_health = false;

			std::uint64_t dropped_state_count = 0;

			double compute_time_ms = 0.0;
		};

		struct FrontendFieldAvailability
		{
			bool avoidance_active = true;

			bool system_communication_health = true;

			bool system_dropped_state_count = true;

			bool system_compute_time_ms = true;
		};

		struct SafetyEnvelope
		{
			bool available = false;
		};

		struct FrontendSnapshot
		{
			std::string schema_version = "1.0";

			std::uint64_t timestamp_ms = 0;

			FrontendDataMode data_mode =
				FrontendDataMode::REALTIME;


			std::vector<monitoring::UAVStatus> uavs;


			std::vector<core::CollisionAlert> alerts;


			FrontendSystemStatus system_status;


			FrontendFieldAvailability field_availability;


			SafetyEnvelope safety_envelope;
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