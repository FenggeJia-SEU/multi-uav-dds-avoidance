#include "multi_uav/application/CommunicationCommandSink.hpp"

#include "multi_uav/communication/ICommunication.hpp"

namespace multi_uav
{
	namespace application
	{
		CommunicationCommandSink::CommunicationCommandSink(
			communication::ICommunication& communication)
			: communication_(communication)
		{
		}

		bool CommunicationCommandSink::publish(
			const core::AvoidanceCommand& command)
		{
			return communication_.publishAvoidanceCommand(command);
		}

	} // namespace application
} // namespace multi_uav
