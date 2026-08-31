#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace application
	{

		/**
		 * @brief Application-facing output port for COLLISION_ALERT.
		 */
		class ICollisionAlertSink
		{
		public:
			virtual ~ICollisionAlertSink() = default;

			virtual bool publish(
				const core::CollisionAlert& alert) = 0;
		};

	} // namespace application
} // namespace multi_uav
