#include <cassert>

#include "multi_uav/communication/MockCommunication.hpp"

using namespace multi_uav;
using namespace multi_uav::communication;


int main()
{
        MockCommunication communication;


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



        communication.reportLivelinessChange(
                CommunicationTopic::SYSTEM_STATUS,
                false,
                3000);


        snapshot =
                communication.takeCommunicationHealth();


        assert(snapshot.liveliness_status.size() == 1);

        assert(snapshot.liveliness_status[0].alive == false);

        assert(snapshot.liveliness_status[0].change_count == 1);

        assert(snapshot.liveliness_status[0]
                .last_change_timestamp == 3000);

        return 0;
}
