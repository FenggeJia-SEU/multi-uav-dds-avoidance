#pragma once

#include "multi_uav/application/ICommandSink.hpp"

namespace multi_uav
{
	namespace communication
	{
		class ICommunication;
	}

	namespace application
	{
		/**
		 * @brief Forwards avoidance commands to the communication abstraction.
		 *
		 * The injected communication object is non-owning and must outlive this
		 * adapter. Lifecycle and transport details remain communication concerns.
		 */
		class CommunicationCommandSink final : public ICommandSink
		{
		public:
			explicit CommunicationCommandSink(
				communication::ICommunication& communication);

			bool publish(
				const core::AvoidanceCommand& command) override;

		private:
			communication::ICommunication& communication_;
		};

	} // namespace application
} // namespace multi_uav
