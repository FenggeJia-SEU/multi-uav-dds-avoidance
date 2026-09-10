#pragma once
#include "FormationProcessTransport.hpp"
#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/communication/CommunicationDiagnostics.hpp"
#include <memory>

namespace formation_test {
namespace core = multi_uav::core;
namespace comm = multi_uav::communication;

enum Operation : std::uint32_t { Start = 1, Stop, PublishFormation, TakeFormation,
    PublishState, TakeStates, Diagnostics, PublishEnvironmentMap,
    TakeEnvironmentMap, EnvironmentMapDiagnostics, PublishObjectDetection,
    TakeObjectDetections, ObjectDetectionDiagnostics, PublishAvoidance,
    TakeAvoidance, Exit, ProcessBoundaryExit };

inline void putFormation(Bytes& b, const core::FormationCommand& c) {
    b.put(c.target_uav_id); b.put(c.leader_uav_id); b.put(c.sequence_number);
    b.put(c.timestamp_ms); b.put(c.valid_until_ms); b.put(c.active);
    b.put(c.offset.east_m); b.put(c.offset.north_m); b.put(c.offset.up_m); b.put(c.max_speed_mps);
}
inline core::FormationCommand getFormation(Bytes& b) {
    core::FormationCommand c;
    c.target_uav_id = b.get<core::UavId>(); c.leader_uav_id = b.get<core::UavId>();
    c.sequence_number = b.get<std::uint64_t>(); c.timestamp_ms = b.get<core::TimestampMs>();
    c.valid_until_ms = b.get<core::TimestampMs>(); c.active = b.get<bool>();
    c.offset.east_m = b.get<double>(); c.offset.north_m = b.get<double>();
    c.offset.up_m = b.get<double>(); c.max_speed_mps = b.get<double>();
    return c;
}
inline void putState(Bytes& b, const core::UavState& s) {
    b.put(s.uav_id); b.put(s.timestamp_ms);
    b.put(s.position.east_m); b.put(s.position.north_m); b.put(s.position.up_m);
    b.put(s.velocity.east_mps); b.put(s.velocity.north_mps); b.put(s.velocity.up_mps);
}
inline core::UavState getState(Bytes& b) {
    core::UavState s;
    s.uav_id = b.get<core::UavId>(); s.timestamp_ms = b.get<core::TimestampMs>();
    s.position.east_m = b.get<double>(); s.position.north_m = b.get<double>();
    s.position.up_m = b.get<double>(); s.velocity.east_mps = b.get<double>();
    s.velocity.north_mps = b.get<double>(); s.velocity.up_mps = b.get<double>();
    return s;
}

inline void putAvoidance(Bytes& bytes, const core::AvoidanceCommand& command) {
    bytes.put(command.uav_id); bytes.put(command.timestamp_ms); bytes.put(command.active);
    bytes.put(command.desired_velocity.east_mps);
    bytes.put(command.desired_velocity.north_mps);
    bytes.put(command.desired_velocity.up_mps);
}
inline core::AvoidanceCommand getAvoidance(Bytes& bytes) {
    core::AvoidanceCommand command;
    command.uav_id = bytes.get<core::UavId>();
    command.timestamp_ms = bytes.get<core::TimestampMs>();
    command.active = bytes.get<bool>();
    command.desired_velocity.east_mps = bytes.get<double>();
    command.desired_velocity.north_mps = bytes.get<double>();
    command.desired_velocity.up_mps = bytes.get<double>();
    return command;
}

inline void putEnvironmentMap(Bytes& bytes, const core::EnvironmentMapFeature& feature) {
    bytes.put(feature.source_id); bytes.put(feature.map_id); bytes.put(feature.feature_id);
    bytes.put(feature.revision); bytes.put(feature.feature_count);
    bytes.put(static_cast<std::uint32_t>(feature.type)); bytes.put(feature.timestamp_ms);
    bytes.put(feature.active); bytes.put(feature.center_east_m); bytes.put(feature.center_north_m);
    bytes.put(feature.base_up_m); bytes.put(feature.heading_rad); bytes.put(feature.length_m);
    bytes.put(feature.width_m); bytes.put(feature.height_m);
}
inline core::EnvironmentMapFeature getEnvironmentMap(Bytes& bytes) {
    core::EnvironmentMapFeature feature;
    feature.source_id = bytes.get<core::UavId>();
    feature.map_id = bytes.get<std::uint32_t>();
    feature.feature_id = bytes.get<std::uint32_t>();
    feature.revision = bytes.get<std::uint32_t>();
    feature.feature_count = bytes.get<std::uint32_t>();
    feature.type = static_cast<core::EnvironmentFeatureType>(bytes.get<std::uint32_t>());
    feature.timestamp_ms = bytes.get<core::TimestampMs>(); feature.active = bytes.get<bool>();
    feature.center_east_m = bytes.get<double>(); feature.center_north_m = bytes.get<double>();
    feature.base_up_m = bytes.get<double>(); feature.heading_rad = bytes.get<double>();
    feature.length_m = bytes.get<double>(); feature.width_m = bytes.get<double>();
    feature.height_m = bytes.get<double>();
    return feature;
}

inline void putObjectDetection(Bytes& bytes, const core::ObjectDetection& value) {
    bytes.put(value.source_id); bytes.put(value.detection_index);
    bytes.put(value.frame_id); bytes.put(value.detection_count);
    bytes.put(value.capture_timestamp_ms); bytes.put(value.valid_until_ms);
    bytes.put(value.class_id); bytes.put(value.confidence);
    bytes.put(value.center_x_norm); bytes.put(value.center_y_norm);
    bytes.put(value.width_norm); bytes.put(value.height_norm); bytes.put(value.range_m);
}
inline core::ObjectDetection getObjectDetection(Bytes& bytes) {
    core::ObjectDetection value;
    value.source_id = bytes.get<core::UavId>();
    value.detection_index = bytes.get<std::uint32_t>();
    value.frame_id = bytes.get<std::uint64_t>();
    value.detection_count = bytes.get<std::uint32_t>();
    value.capture_timestamp_ms = bytes.get<core::TimestampMs>();
    value.valid_until_ms = bytes.get<core::TimestampMs>();
    value.class_id = bytes.get<std::uint32_t>();
    value.confidence = bytes.get<double>();
    value.center_x_norm = bytes.get<double>();
    value.center_y_norm = bytes.get<double>();
    value.width_norm = bytes.get<double>();
    value.height_norm = bytes.get<double>();
    value.range_m = bytes.get<double>();
    return value;
}

// Only the actual diagnostic fields asserted by this integration test are projected.
struct FormationDiagnostic {
    bool found = false;
    std::uint64_t samples_total = 0;
    bool qos_configured = false;
    bool reliable = false;
    bool volatile_durability = false;
    int history_depth = 0;
    std::int64_t lifespan_ms = -1;
    bool qos_events_supported = false;
};
using EnvironmentMapDiagnostic = FormationDiagnostic;
using ObjectDetectionDiagnostic = FormationDiagnostic;

inline bool workerMode(int argc, char** argv) {
    return argc == 5 && std::string(argv[1]) == "--formation-worker";
}
inline std::uint32_t workerDomain(char** argv) {
    const auto domain = std::stoul(argv[2]);
    require(domain <= 230, "invalid formation worker domain");
    return static_cast<std::uint32_t>(domain);
}

// The caller owns one persistent communication object. Stop/start in this loop
// recreates its DDS entities in the SAME worker process, not a replacement child.
inline int serveWorker(comm::ICommunication& endpoint, char** argv) {
    Handle input, output;
    input.value = parseHandle(argv[3]); output.value = parseHandle(argv[4]);
    std::cerr << "[FORMATION-WORKER] pid=" << processId()
              << " domain=" << workerDomain(argv) << " ready" << std::endl;
    while (true) {
        std::uint32_t operation = 0;
        Bytes request = receiveMessage(input.value, operation, 0), reply;
        switch (operation) {
        case Start: {
            const auto id = request.get<core::UavId>(); request.end();
            reply.put(endpoint.start(id)); break;
        }
        case Stop:
            request.end(); endpoint.stop(); break;
        case PublishFormation: {
            const auto c = getFormation(request); request.end();
            reply.put(endpoint.publishFormationCommand(c)); break;
        }
        case TakeFormation: {
            const auto leader = request.get<core::UavId>();
            const auto now = request.get<core::TimestampMs>();
            auto command = getFormation(request); request.end();
            const bool accepted = endpoint.takeLatestFormationCommand(leader, now, command);
            reply.put(accepted);
            // Return output even on failure, so unchanged-output assertions remain real.
            putFormation(reply, command); break;
        }
        case PublishState: {
            const auto s = getState(request); request.end();
            reply.put(endpoint.publishState(s)); break;
        }
        case TakeStates: {
            request.end(); const auto states = endpoint.takeReceivedStates();
            require(states.size() <= 1024, "unexpected formation test state count");
            reply.put(static_cast<std::uint32_t>(states.size()));
            for (const auto& state : states) putState(reply, state);
            break;
        }
        case Diagnostics: {
            request.end();
            const auto* source = dynamic_cast<const comm::ICommunicationDiagnosticsSource*>(&endpoint);
            require(source != nullptr, "worker has no native diagnostics source");
            FormationDiagnostic d;
            for (const auto& topic : source->getCommunicationDiagnostics().topics) {
                if (topic.topic != comm::CommunicationTopic::FORMATION_COMMAND) continue;
                d.found = true; d.samples_total = topic.samples_total;
                d.qos_configured = topic.qos_configured;
                d.reliable = topic.reader_qos.reliability == "RELIABLE";
                d.volatile_durability = topic.reader_qos.durability == "VOLATILE";
                d.history_depth = topic.reader_qos.history_depth;
                d.lifespan_ms = topic.writer_qos.lifespan_ms;
                d.qos_events_supported = topic.qos_events_supported;
            }
            reply.put(d.found); reply.put(d.samples_total); reply.put(d.qos_configured);
            reply.put(d.reliable); reply.put(d.volatile_durability); reply.put(d.history_depth);
            reply.put(d.lifespan_ms); reply.put(d.qos_events_supported); break;
        }
        case PublishEnvironmentMap: {
            const auto feature = getEnvironmentMap(request); request.end();
            reply.put(endpoint.publishEnvironmentMapFeature(feature)); break;
        }
        case TakeEnvironmentMap: {
            request.end();
            const auto features = endpoint.takeEnvironmentMapFeatures();
            require(features.size() <= core::kMaxEnvironmentMapFeatures,
                "unexpected environment-map test feature count");
            reply.put(static_cast<std::uint32_t>(features.size()));
            for (const auto& feature : features) putEnvironmentMap(reply, feature);
            break;
        }
        case EnvironmentMapDiagnostics: {
            request.end();
            const auto* source = dynamic_cast<const comm::ICommunicationDiagnosticsSource*>(&endpoint);
            require(source != nullptr, "worker has no native diagnostics source");
            EnvironmentMapDiagnostic d;
            for (const auto& topic : source->getCommunicationDiagnostics().topics) {
                if (topic.topic != comm::CommunicationTopic::ENVIRONMENT_MAP) continue;
                d.found = true; d.samples_total = topic.samples_total;
                d.qos_configured = topic.qos_configured;
                d.reliable = topic.reader_qos.reliability == "RELIABLE";
                d.volatile_durability = topic.reader_qos.durability == "VOLATILE";
                d.history_depth = topic.reader_qos.history_depth;
                d.lifespan_ms = topic.writer_qos.lifespan_ms;
                d.qos_events_supported = topic.qos_events_supported;
            }
            reply.put(d.found); reply.put(d.samples_total); reply.put(d.qos_configured);
            reply.put(d.reliable); reply.put(d.volatile_durability); reply.put(d.history_depth);
            reply.put(d.lifespan_ms); reply.put(d.qos_events_supported); break;
        }
        case PublishObjectDetection: {
            const auto value = getObjectDetection(request); request.end();
            reply.put(endpoint.publishObjectDetection(value)); break;
        }
        case TakeObjectDetections: {
            request.end();
            const auto values = endpoint.takeObjectDetections();
            require(values.size() <= core::kMaxObjectDetectionsPerFrame * 16u,
                "unexpected object-detection test sample count");
            reply.put(static_cast<std::uint32_t>(values.size()));
            for (const auto& value : values) putObjectDetection(reply, value);
            break;
        }
        case ObjectDetectionDiagnostics: {
            request.end();
            const auto* source = dynamic_cast<const comm::ICommunicationDiagnosticsSource*>(&endpoint);
            require(source != nullptr, "worker has no native diagnostics source");
            ObjectDetectionDiagnostic d;
            for (const auto& topic : source->getCommunicationDiagnostics().topics) {
                if (topic.topic != comm::CommunicationTopic::OBJECT_DETECTION) continue;
                d.found = true; d.samples_total = topic.samples_total;
                d.qos_configured = topic.qos_configured;
                d.reliable = topic.reader_qos.reliability == "RELIABLE";
                d.volatile_durability = topic.reader_qos.durability == "VOLATILE";
                d.history_depth = topic.reader_qos.history_depth;
                d.lifespan_ms = topic.writer_qos.lifespan_ms;
                d.qos_events_supported = topic.qos_events_supported;
            }
            reply.put(d.found); reply.put(d.samples_total); reply.put(d.qos_configured);
            reply.put(d.reliable); reply.put(d.volatile_durability); reply.put(d.history_depth);
            reply.put(d.lifespan_ms); reply.put(d.qos_events_supported); break;
        }
        case PublishAvoidance: {
            const auto command = getAvoidance(request); request.end();
            reply.put(endpoint.publishAvoidanceCommand(command)); break;
        }
        case TakeAvoidance: {
            auto command = getAvoidance(request); request.end();
            const bool accepted = endpoint.takeLatestAvoidanceCommand(command);
            reply.put(accepted);
            putAvoidance(reply, command); break;
        }
        case Exit:
            request.end();
            sendMessage(output.value, operation, reply);
            // Normal return: the endpoint destructor and SDK shutdown must complete.
            return 0;
        case ProcessBoundaryExit:
            request.end();
            sendMessage(output.value, operation, reply);
            // The native Formation integration test has already verified all DDS
            // behavior at this point. ZRDDS 2.5.0 can race its receive thread with
            // Participant teardown when several peer processes leave one domain.
            // End this one-participant worker at the process boundary so the OS
            // reclaims the vendor runtime without running its faulty teardown path.
            std::_Exit(0);
        default: throw std::runtime_error("unknown formation worker operation");
        }
        sendMessage(output.value, operation, reply);
    }
}

class ProcessCommunication final : public comm::ICommunication {
    std::string executable_;
    std::uint32_t domain_;
    std::unique_ptr<WorkerProcess> worker_;
    Bytes call(Operation operation, const Bytes& request = Bytes()) const {
        require(worker_ != nullptr, "formation worker not launched");
        return worker_->call(operation, request);
    }
    bool booleanCall(Operation operation, const Bytes& request) const {
        auto reply = call(operation, request);
        const bool result = reply.get<bool>(); reply.end(); return result;
    }
public:
    ProcessCommunication(const std::string& executable, std::uint32_t domain)
        : executable_(executable), domain_(domain) {}
    bool start(core::UavId id) override {
        if (!worker_) {
            worker_.reset(new WorkerProcess());
            worker_->launch(executable_, domain_);
        }
        Bytes request; request.put(id); return booleanCall(Start, request);
    }
    void stop() override { auto reply = call(Stop); reply.end(); }
    void finish() {
        auto reply = call(Exit); reply.end();
        worker_->finish(); worker_.reset();
    }
    void requestProcessBoundaryExit() {
        auto reply = call(ProcessBoundaryExit); reply.end();
    }
    void finishProcessBoundaryExit() {
        worker_->finish(); worker_.reset();
    }
    bool publishFormationCommand(const core::FormationCommand& c) override {
        Bytes request; putFormation(request, c); return booleanCall(PublishFormation, request);
    }
    bool takeLatestFormationCommand(core::UavId leader, core::TimestampMs now,
                                    core::FormationCommand& output) override {
        Bytes request; request.put(leader); request.put(now); putFormation(request, output);
        auto reply = call(TakeFormation, request);
        const bool accepted = reply.get<bool>();
        output = getFormation(reply); reply.end(); return accepted;
    }
    bool publishEnvironmentMapFeature(const core::EnvironmentMapFeature& feature) override {
        Bytes request; putEnvironmentMap(request, feature);
        return booleanCall(PublishEnvironmentMap, request);
    }
    std::vector<core::EnvironmentMapFeature> takeEnvironmentMapFeatures() override {
        auto reply = call(TakeEnvironmentMap);
        const auto count = reply.get<std::uint32_t>();
        require(count <= core::kMaxEnvironmentMapFeatures,
            "invalid worker environment-map count");
        std::vector<core::EnvironmentMapFeature> result;
        result.reserve(count);
        for (std::uint32_t index = 0; index < count; ++index) {
            result.push_back(getEnvironmentMap(reply));
        }
        reply.end(); return result;
    }
    bool publishObjectDetection(const core::ObjectDetection& value) override {
        Bytes request; putObjectDetection(request, value);
        return booleanCall(PublishObjectDetection, request);
    }
    std::vector<core::ObjectDetection> takeObjectDetections() override {
        auto reply = call(TakeObjectDetections);
        const auto count = reply.get<std::uint32_t>();
        require(count <= core::kMaxObjectDetectionsPerFrame * 16u,
            "invalid worker object-detection count");
        std::vector<core::ObjectDetection> result;
        result.reserve(count);
        for (std::uint32_t index = 0; index < count; ++index)
            result.push_back(getObjectDetection(reply));
        reply.end(); return result;
    }
    bool publishState(const core::UavState& state) override {
        Bytes request; putState(request, state); return booleanCall(PublishState, request);
    }
    std::vector<core::UavState> takeReceivedStates() override {
        auto reply = call(TakeStates);
        const auto count = reply.get<std::uint32_t>();
        require(count <= 1024, "invalid worker state count");
        std::vector<core::UavState> result;
        for (std::uint32_t i = 0; i < count; ++i) result.push_back(getState(reply));
        reply.end(); return result;
    }
    FormationDiagnostic formationDiagnostics() const {
        auto reply = call(Diagnostics);
        FormationDiagnostic d;
        d.found = reply.get<bool>(); d.samples_total = reply.get<std::uint64_t>();
        d.qos_configured = reply.get<bool>(); d.reliable = reply.get<bool>();
        d.volatile_durability = reply.get<bool>(); d.history_depth = reply.get<int>();
        d.lifespan_ms = reply.get<std::int64_t>(); d.qos_events_supported = reply.get<bool>();
        reply.end(); return d;
    }
    EnvironmentMapDiagnostic environmentMapDiagnostics() const {
        auto reply = call(EnvironmentMapDiagnostics);
        EnvironmentMapDiagnostic d;
        d.found = reply.get<bool>(); d.samples_total = reply.get<std::uint64_t>();
        d.qos_configured = reply.get<bool>(); d.reliable = reply.get<bool>();
        d.volatile_durability = reply.get<bool>(); d.history_depth = reply.get<int>();
        d.lifespan_ms = reply.get<std::int64_t>(); d.qos_events_supported = reply.get<bool>();
        reply.end(); return d;
    }
    ObjectDetectionDiagnostic objectDetectionDiagnostics() const {
        auto reply = call(ObjectDetectionDiagnostics);
        ObjectDetectionDiagnostic d;
        d.found = reply.get<bool>(); d.samples_total = reply.get<std::uint64_t>();
        d.qos_configured = reply.get<bool>(); d.reliable = reply.get<bool>();
        d.volatile_durability = reply.get<bool>(); d.history_depth = reply.get<int>();
        d.lifespan_ms = reply.get<std::int64_t>(); d.qos_events_supported = reply.get<bool>();
        reply.end(); return d;
    }
    // Unsupported test-control operations must fail loudly if the test grows.
    bool publishCollisionAlert(const core::CollisionAlert&) override { throw std::logic_error("unused collision RPC"); }
    std::vector<core::CollisionAlert> takeReceivedCollisionAlerts() override { throw std::logic_error("unused collision RPC"); }
    bool publishMissionCommand(const core::MissionCommand&) override { throw std::logic_error("unused mission RPC"); }
    bool takeLatestMissionCommand(core::TimestampMs, core::MissionCommand&) override { throw std::logic_error("unused mission RPC"); }
    bool publishSystemStatus(const core::SystemStatus&) override { throw std::logic_error("unused status RPC"); }
    std::vector<core::SystemStatus> takeReceivedSystemStatuses() override { throw std::logic_error("unused status RPC"); }
    bool publishAvoidanceCommand(const core::AvoidanceCommand& command) override {
        Bytes request; putAvoidance(request, command);
        return booleanCall(PublishAvoidance, request);
    }
    bool takeLatestAvoidanceCommand(core::AvoidanceCommand& command) override {
        Bytes request; putAvoidance(request, command);
        auto reply = call(TakeAvoidance, request);
        const bool accepted = reply.get<bool>();
        command = getAvoidance(reply); reply.end(); return accepted;
    }
};
} // namespace formation_test
