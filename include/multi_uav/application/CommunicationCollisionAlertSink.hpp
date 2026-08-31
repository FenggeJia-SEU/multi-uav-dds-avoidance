#pragma once

#include "multi_uav/application/ICollisionAlertSink.hpp"

namespace multi_uav
{
	namespace communication
	{
		class ICommunication;
	}

	namespace application
	{

		/**
		 * @brief Forwards collision alerts through the communication abstraction.
		 */
		class CommunicationCollisionAlertSink final :
			public ICollisionAlertSink
		{
		public:
			explicit CommunicationCollisionAlertSink(
				communication::ICommunication& communication);

			bool publish(
				const core::CollisionAlert& alert) override;

		private:
			communication::ICommunication& communication_;
		};

	} // namespace application
} // namespace multi_uav
