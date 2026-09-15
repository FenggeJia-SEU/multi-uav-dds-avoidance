#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <thread>
#include <vector>
#include "multi_uav/visualization/VisualizationSnapshot.hpp"

namespace {
void require(bool condition, const char* message)
{
    if (!condition) { std::cerr << message << std::endl; std::exit(1); }
}
}
int main(int argc, char** argv)
{
    using namespace multi_uav;
    using namespace communication;
    const auto no_transition = classifyLivelinessTransition(0, 0);
    const auto stale_record_removed = classifyLivelinessTransition(0, -1);
    const auto writer_lost = classifyLivelinessTransition(-1, 1);
    const auto writer_recovered = classifyLivelinessTransition(1, -1);
    require(!no_transition.changed && !stale_record_removed.changed,
        "DDS bookkeeping callbacks must not become Liveliness transitions");
    require(writer_lost.changed && !writer_lost.alive && writer_lost.count == 1,
        "Writer loss delta was classified incorrectly");
    require(writer_recovered.changed && writer_recovered.alive
        && writer_recovered.count == 1,
        "Writer recovery delta was classified incorrectly");
    CommunicationDiagnosticsStore recorder;
    require(!recorder.snapshot(0, 0).available, "unstarted source cannot be available");
    recorder.reset(81, 9001, 100);
    recorder.setReady();
    EndpointQosProfile qos;
    qos.reliability = "BEST_EFFORT";
    qos.durability = "VOLATILE";
    qos.history = "KEEP_LAST";
    qos.history_depth = 1;
    qos.deadline_ms = 300;
    qos.liveliness = "AUTOMATIC";
    qos.lease_ms = 1500;
    auto initial = recorder.snapshot(1000, 100);
    require(initial.topics.size() == 8 && initial.available, "all eight topics must be reported");
    for (const auto& topic : initial.topics) recorder.configure(topic.topic, qos, qos);
    recorder.sample(CommunicationTopic::MISSION_COMMAND, 900, 1000, 200);
    recorder.deadline(CommunicationTopic::UAV_STATE, 3, 1000);
    recorder.deadline(CommunicationTopic::MISSION_COMMAND, 5, 1000);
    recorder.liveliness(CommunicationTopic::UAV_STATE, false, 1, 1, 1, 1001);
    const auto before_zero_delta = recorder.snapshot(1001, 201);
    recorder.liveliness(CommunicationTopic::UAV_STATE, true, 2, 0, 0, 1002);
    const auto after_zero_delta = recorder.snapshot(1002, 202);
    require(after_zero_delta.events.size() == before_zero_delta.events.size()
        && after_zero_delta.topics[0].liveliness_changes_total
            == before_zero_delta.topics[0].liveliness_changes_total
        && after_zero_delta.topics[0].liveliness_alive
            == before_zero_delta.topics[0].liveliness_alive
        && after_zero_delta.topics[0].alive_writers
            == before_zero_delta.topics[0].alive_writers,
        "zero-delta liveliness callbacks must not fabricate a transition");
    const auto first = recorder.snapshot(1200, 400);
    const auto again = recorder.snapshot(1100, 500); // wall clock moved backwards
    require(first.topics[0].deadline_missed_total == 3
        && again.topics[0].deadline_missed_total == 3 && again.events.size() == 2,
        "diagnostic reads must not consume cumulative counters or events");
    require(again.topics[3].samples_total == 1 && again.topics[3].last_receive_age_ms == 300,
        "sample age must use monotonic time and Mission samples must be observable");
    require(again.observer_uptime_ms == 400, "rate clock must be monotonic uptime");
    require(!again.topics[3].qos_events_supported && again.topics[3].deadline_missed_total == 0,
        "unsupported callbacks must not be fabricated");
    require(!again.topics[0].liveliness_alive && again.topics[0].alive_writers == 1,
        "one alive Writer cannot erase a latched loss of another Writer");
    visualization::VisualizationSnapshotStore projection;
    projection.setCommunicationDiagnostics(again);
    const auto json = projection.toJson(1200, visualization::VisualizationDataMode::LIVE, 1000);
    require(json.find("\"dds\":{\"available\":true,\"domain_id\":81") != std::string::npos,
        "DDS projection missing");
    require(json.find("\"deadline_missed_total\":null") != std::string::npos,
        "unsupported callback totals must serialize as null");
    require(json.find("\"last_receive_age_ms\":300") != std::string::npos,
        "monotonic sample age missing");
    require(json.find("\"lifespan_ms\":null") != std::string::npos,
        "infinite lifespan must serialize as null");
    require(json.find("last_received_steady_ms") == std::string::npos,
        "internal clock must not leak into protocol");
    for (int i = 0; i < 100; ++i) recorder.deadline(CommunicationTopic::UAV_STATE, 1, 2000 + i);
    auto bounded = recorder.snapshot(3000, 1000);
    require(bounded.events.size() == 64 && bounded.events.front().id == 39
        && bounded.events.back().id == 102 && bounded.topics[0].deadline_missed_total == 103,
        "event retention must be bounded without losing cumulative totals");
    recorder.deadline(CommunicationTopic::UAV_STATE, std::numeric_limits<std::uint64_t>::max(), 4000);
    require(recorder.snapshot(4000, 1000).topics[0].deadline_missed_total
        == std::numeric_limits<std::uint64_t>::max(), "counters must saturate instead of wrap");
    recorder.reset(82, 42, 1000);
    std::vector<std::thread> workers;
    for (int i = 0; i < 4; ++i) workers.emplace_back([&recorder]() {
        for (int n = 0; n < 1000; ++n) {
            recorder.sample(CommunicationTopic::UAV_STATE, 100, 100, 1100);
            recorder.snapshot(100, 1100);
        }
    });
    for (auto& worker : workers) worker.join();
    auto parallel = recorder.snapshot(100, 1200);
    require(parallel.domain_id == 82 && parallel.observer_id == 42
        && parallel.events.empty() && parallel.topics[0].samples_total == 4000,
        "reset/concurrent callback observations must not retain a prior session or lose increments");
    recorder.stop();
    recorder.sample(CommunicationTopic::UAV_STATE, 100, 100, 1100);
    require(!recorder.snapshot(100, 1200).available && recorder.snapshot(100, 1200).topics.empty(),
        "stopped sources must not accept late callbacks");
    if (argc == 2 && std::string(argv[1]) == "--json") std::cout << json << std::endl;
    else std::cout << "CommunicationDiagnosticsTests passed" << std::endl;
    return 0;
}
