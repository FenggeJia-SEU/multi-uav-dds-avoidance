#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace application
	{

		/**
		 * @brief Transport-neutral destination for an avoidance command.
		 */
		class ICommandSink
		{
		public:
			virtual ~ICommandSink() = default;

			virtual bool publish(
				const core::AvoidanceCommand& command) = 0;
		};

	} // namespace application
} // namespace multi_uav
