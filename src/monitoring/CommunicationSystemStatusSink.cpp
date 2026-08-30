#include "multi_uav/monitoring/CommunicationSystemStatusSink.hpp"

#include "multi_uav/communication/ICommunication.hpp"

namespace multi_uav
{
	namespace monitoring
	{

		CommunicationSystemStatusSink::CommunicationSystemStatusSink(
			communication::ICommunication& communication)
			: communication_(communication)
		{
		}

		bool CommunicationSystemStatusSink::publish(
			const core::SystemStatus& status)
		{
			return communication_.publishSystemStatus(status);
		}

	} // namespace monitoring
} // namespace multi_uav
