#pragma once

#include <vector>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace communication
	{
		/**
		 * @brief Read-only observation path for a global monitoring process.
		 *
		 * ICommunication keeps the per-UAV delivery contract used by flight
		 * nodes. This optional interface exposes the same valid DDS samples to a
		 * monitor without changing or bypassing that target filtering contract.
		 */
		class IMonitoringEventSource
		{
		public:
			virtual ~IMonitoringEventSource() = default;

			virtual std::vector<core::CollisionAlert>
				takeObservedCollisionAlerts() = 0;

			virtual std::vector<core::AvoidanceCommand>
				takeObservedAvoidanceCommands() = 0;
		};

	} // namespace communication
} // namespace multi_uav
