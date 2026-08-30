#pragma once

#include "multi_uav/monitoring/ISystemStatusSink.hpp"

namespace multi_uav
{
	namespace communication
	{
		class ICommunication;
	}

	namespace monitoring
	{

		/**
		 * @brief Forwards system status snapshots to ICommunication unchanged.
		 */
		class CommunicationSystemStatusSink final :
			public ISystemStatusSink
		{
		public:
			explicit CommunicationSystemStatusSink(
				communication::ICommunication& communication);

			bool publish(
				const core::SystemStatus& status) override;

		private:
			communication::ICommunication& communication_;
		};

	} // namespace monitoring
} // namespace multi_uav
