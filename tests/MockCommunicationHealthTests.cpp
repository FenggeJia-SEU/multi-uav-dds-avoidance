#include <cassert>

#include "multi_uav/communication/MockCommunication.hpp"

using namespace multi_uav;
using namespace multi_uav::communication;


int main()
{
        MockCommunication communication;

        // Deadline misses are incremental: multiple misses for one topic are
        // aggregated until take, then consumed.
        communication.reportDeadlineMiss(
                CommunicationTopic::SYSTEM_STATUS,
                1000);

        communication.reportDeadlineMiss(
                CommunicationTopic::SYSTEM_STATUS,
                2000);

        CommunicationHealthSnapshot snapshot =
                communication.takeCommunicationHealth();

        assert(snapshot.deadline_status.size() == 1);
        assert(snapshot.deadline_status[0].topic ==
                CommunicationTopic::SYSTEM_STATUS);
        assert(snapshot.deadline_status[0].missed_count == 2);
        assert(snapshot.deadline_status[0]
                .last_missed_timestamp == 2000);

        CommunicationHealthSnapshot empty =
                communication.takeCommunicationHealth();

        assert(empty.deadline_status.empty());
        assert(empty.liveliness_status.empty());

        // Liveliness carries a persistent current-state baseline. The event
        // count is consumed by take, but alive=false must remain observable
        // until an explicit recovery transition arrives.
        communication.reportLivelinessChange(
                CommunicationTopic::SYSTEM_STATUS,
                false,
                3000);

        snapshot = communication.takeCommunicationHealth();

        assert(snapshot.liveliness_status.size() == 1);
        assert(snapshot.liveliness_status[0].topic ==
                CommunicationTopic::SYSTEM_STATUS);
        assert(snapshot.liveliness_status[0].alive == false);
        assert(snapshot.liveliness_status[0].change_count == 1);
        assert(snapshot.liveliness_status[0]
                .last_change_timestamp == 3000);

        CommunicationHealthSnapshot baseline =
                communication.takeCommunicationHealth();

        assert(baseline.deadline_status.empty());
        assert(baseline.liveliness_status.size() == 1);
        assert(baseline.liveliness_status[0].alive == false);
        assert(baseline.liveliness_status[0].change_count == 0);
        assert(baseline.liveliness_status[0]
                .last_change_timestamp == 3000);

        // Recovery updates the same baseline and produces one new incremental
        // transition event.
        communication.reportLivelinessChange(
                CommunicationTopic::SYSTEM_STATUS,
                true,
                4000);

        snapshot = communication.takeCommunicationHealth();

        assert(snapshot.liveliness_status.size() == 1);
        assert(snapshot.liveliness_status[0].alive == true);
        assert(snapshot.liveliness_status[0].change_count == 1);
        assert(snapshot.liveliness_status[0]
                .last_change_timestamp == 4000);

        baseline = communication.takeCommunicationHealth();
        assert(baseline.liveliness_status.size() == 1);
        assert(baseline.liveliness_status[0].alive == true);
        assert(baseline.liveliness_status[0].change_count == 0);
        assert(baseline.liveliness_status[0]
                .last_change_timestamp == 4000);

        // A new communication session must start with a clean health state.
        assert(communication.start(1));
        communication.reportDeadlineMiss(
                CommunicationTopic::UAV_STATE,
                5000);
        communication.reportLivelinessChange(
                CommunicationTopic::UAV_STATE,
                false,
                5100);

        communication.stop();
        assert(communication.start(1));

        snapshot = communication.takeCommunicationHealth();
        assert(snapshot.deadline_status.empty());
        assert(snapshot.liveliness_status.empty());

        communication.stop();
        return 0;
}
