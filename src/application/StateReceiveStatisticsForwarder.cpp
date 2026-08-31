#include "multi_uav/application/StateReceiveStatisticsForwarder.hpp"

#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

namespace multi_uav
{
	namespace application
	{

		StateReceiveStatisticsForwarder::
			StateReceiveStatisticsForwarder(
				communication::IStateReceiveStatisticsSource& source,
				monitoring::SystemStatusDataCollector& collector)
			: source_(source),
			  collector_(collector)
		{
		}

		communication::StateReceiveStatistics
			StateReceiveStatisticsForwarder::forward()
		{
			const communication::StateReceiveStatistics statistics =
				source_.takeStateReceiveStatistics();

			collector_.recordDroppedStates(
				statistics.droppedStateCount());

			return statistics;
		}

	} // namespace application
} // namespace multi_uav
