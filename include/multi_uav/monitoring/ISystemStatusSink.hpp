#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace monitoring
	{

		/**
		 * @brief Application output port for one system status snapshot.
		 */
		class ISystemStatusSink
		{
		public:
			virtual ~ISystemStatusSink() = default;

			virtual bool publish(
				const core::SystemStatus& status) = 0;
		};

	} // namespace monitoring
} // namespace multi_uav
