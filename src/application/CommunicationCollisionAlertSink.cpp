#include "multi_uav/application/CommunicationCollisionAlertSink.hpp"

#include "multi_uav/communication/ICommunication.hpp"

namespace multi_uav
{
	namespace application
	{

		CommunicationCollisionAlertSink::
			CommunicationCollisionAlertSink(
				communication::ICommunication& communication)
			: communication_(communication)
		{
		}

		bool CommunicationCollisionAlertSink::publish(
			const core::CollisionAlert& alert)
		{
			return communication_.publishCollisionAlert(alert);
		}

	} // namespace application
} // namespace multi_uav
