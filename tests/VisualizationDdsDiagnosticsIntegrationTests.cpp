#include <algorithm>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
#include "multi_uav/communication/ZrddsCommunication.hpp"

namespace {
void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}
}
int main()
{
    using namespace multi_uav;
    using namespace communication;
    try {
        // Isolate this test from production 80 and presentation sample 81.
        ZrddsCommunication observer(82), publisher(82), other_domain(83), invalid(231);
        require(!invalid.start(62004), "invalid domain must be rejected");
        require(observer.start(62002) && publisher.start(62001) && other_domain.start(62003),
            "DDS startup failed (check SDK licence and loopback discovery)");
        std::uint64_t sequence = 0;
        bool all_received = false;
        for (int attempt = 0; attempt < 100 && !all_received; ++attempt) {
            const auto now = diagnosticsWallClockMs();
            core::UavState state;
            state.uav_id = 62001; state.timestamp_ms = now; state.position.up_m = 2.0;
            core::CollisionAlert alert;
            alert.self_id = 62001; alert.peer_id = 62002;
            alert.sequence_number = ++sequence; alert.alert_timestamp_ms = now;
            alert.self_state_timestamp_ms = now; alert.peer_state_timestamp_ms = now;
            core::AvoidanceCommand avoidance;
            avoidance.uav_id = 62001; avoidance.timestamp_ms = now;
            core::MissionCommand mission;
            mission.target_uav_id = 62001; mission.mission_id = 1;
            mission.sequence_number = sequence; mission.timestamp_ms = now;
            mission.valid_until_ms = now + 1000; mission.command_type = core::MissionCommandType::PAUSE;
            core::SystemStatus status;
            status.reporter_id = 62001; status.sequence_number = sequence; status.timestamp_ms = now;
            core::FormationCommand formation;
            formation.target_uav_id = 62002; formation.leader_uav_id = 62001;
            formation.sequence_number = sequence; formation.timestamp_ms = now;
            formation.valid_until_ms = now+1000; formation.active = true;
            core::EnvironmentMapFeature map_feature;
            map_feature.source_id = 62001; map_feature.map_id = 1;
            map_feature.feature_id = 1; map_feature.revision = 1;
            map_feature.feature_count = 1;
            map_feature.type = core::EnvironmentFeatureType::ROAD_SEGMENT;
            map_feature.timestamp_ms = now; map_feature.active = true;
            map_feature.length_m = 10.0; map_feature.width_m = 2.0;
            core::ObjectDetection detection;
            detection.source_id = 62001; detection.detection_index = 0;
            detection.frame_id = sequence; detection.detection_count = 1;
            detection.capture_timestamp_ms = now; detection.valid_until_ms = now + 750;
            detection.class_id = 1; detection.confidence = 0.9;
            detection.center_x_norm = 0.5; detection.center_y_norm = 0.5;
            detection.width_norm = 0.2; detection.height_norm = 0.2;
            require(publisher.publishFormationCommand(formation), "Formation publication failed");
            require(publisher.publishEnvironmentMapFeature(map_feature),
                "Environment-map publication failed");
            require(publisher.publishObjectDetection(detection),
                "Object-detection publication failed");
            require(publisher.publishState(state) && publisher.publishCollisionAlert(alert)
                && publisher.publishAvoidanceCommand(avoidance) && publisher.publishMissionCommand(mission)
                && publisher.publishSystemStatus(status), "DDS publication failed");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            const auto observed = observer.getCommunicationDiagnostics();
            all_received = observed.available && observed.topics.size() == 8;
            for (const auto& topic : observed.topics) all_received = all_received && topic.samples_total > 0;
        }
        require(all_received,
            "observer must receive valid_data for all eight topics, including ObjectDetection");
        const auto first = observer.getCommunicationDiagnostics();
        const auto second = observer.getCommunicationDiagnostics();
        require(second.topics[3].samples_total >= first.topics[3].samples_total,
            "diagnostic reads consumed Mission counts");
        core::MissionCommand untargeted;
        require(!observer.takeLatestMissionCommand(diagnosticsWallClockMs(), untargeted),
            "target filtering must remain unchanged");
        require(!observer.takeReceivedStates().empty(), "diagnostic reads consumed business states");
        require(!observer.takeObservedAvoidanceCommands().empty(), "diagnostic reads consumed monitoring commands");
        for (const auto& topic : first.topics) require(topic.qos_configured, "actual local QoS missing");
        require(first.domain_id == 82 && first.observer_id == 62002
            && first.topics[0].reader_qos.deadline_ms == 300
            && first.topics[0].reader_qos.reliability == "BEST_EFFORT"
            && first.topics[0].writer_qos.lifespan_ms == 500,
            "DDS configuration projection does not match UAV_STATE entity creation arguments");
        std::uint64_t event_baseline = 0;
        for (const auto& event : first.events)
            event_baseline = std::max(event_baseline, event.id);
        for (const auto& topic : first.topics)
            if (topic.qos_events_supported && topic.liveliness_known)
                require(topic.liveliness_alive,
                    "a live publisher was reported lost before the silence phase");
        for (const auto& topic : other_domain.getCommunicationDiagnostics().topics)
            require(topic.samples_total == 0, "traffic crossed DDS domain boundary");
        bool deadline = false;
        for (int i = 0; i < 40 && !deadline; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            deadline = observer.getCommunicationDiagnostics().topics[0].deadline_missed_total > 0;
        }
        require(deadline, "DDS did not report RequestedDeadlineMissed after publication silence");
        bool health_delta_preserved = false;
        for (const auto& entry : observer.takeCommunicationHealth().deadline_status)
            if (entry.topic == CommunicationTopic::UAV_STATE && entry.missed_count > 0) health_delta_preserved = true;
        require(health_delta_preserved, "diagnostic polling stole the application's health deltas");
        require(observer.getCommunicationDiagnostics().topics[0].deadline_missed_total > 0,
            "taking application health reset diagnostic history");
        const auto after_silence = observer.getCommunicationDiagnostics();
        for (const auto& topic : after_silence.topics)
            if (topic.qos_events_supported && topic.liveliness_known)
                require(topic.liveliness_alive,
                    "publication silence while the process is alive fabricated Liveliness loss");
        for (const auto& event : after_silence.events)
            if (event.id > event_baseline && event.kind == "LIVELINESS_CHANGED")
                require(event.alive,
                    "publication silence emitted a false Liveliness-loss event");
        observer.stop();
        require(!observer.getCommunicationDiagnostics().available, "stop must invalidate diagnostic session");
        std::cout << "DDS diagnostics: eight topics, local QoS, non-consuming reads, domain isolation, Deadline passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
