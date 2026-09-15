#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "multi_uav/communication/CommunicationHealth.hpp"

namespace multi_uav { namespace communication {

inline core::TimestampMs diagnosticsWallClockMs()
{
    return static_cast<core::TimestampMs>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
}
inline std::uint64_t diagnosticsSteadyMs()
{
    return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
inline const char* communicationTopicName(CommunicationTopic topic)
{
    switch (topic) {
    case CommunicationTopic::UAV_STATE: return "UAV_STATE";
    case CommunicationTopic::COLLISION_ALERT: return "COLLISION_ALERT";
    case CommunicationTopic::AVOIDANCE_COMMAND: return "AVOIDANCE_COMMAND";
    case CommunicationTopic::MISSION_COMMAND: return "MISSION_COMMAND";
    case CommunicationTopic::SYSTEM_STATUS: return "SYSTEM_STATUS";
    case CommunicationTopic::FORMATION_COMMAND: return "FORMATION_COMMAND";
    case CommunicationTopic::ENVIRONMENT_MAP: return "ENVIRONMENT_MAP";
    case CommunicationTopic::OBJECT_DETECTION: return "OBJECT_DETECTION";
    default: return "UNKNOWN";
    }
}

struct LivelinessTransition
{
    bool changed = false;
    bool alive = true;
    std::uint64_t count = 0;
};

// Translate DDS aggregate count deltas into the one latched state exposed by
// the transport-neutral health and diagnostics interfaces. A lost Writer wins
// when discovery and loss share one callback. Removing an old not-alive record
// and a callback with no deltas are bookkeeping only, not state transitions.
inline LivelinessTransition classifyLivelinessTransition(
    int alive_count_change, int not_alive_count_change)
{
    const auto magnitude = [](int value) {
        const std::int64_t wide = value;
        return static_cast<std::uint64_t>(wide < 0 ? -wide : wide);
    };
    LivelinessTransition result;
    if (not_alive_count_change > 0 || alive_count_change < 0) {
        result.changed = true;
        result.alive = false;
        result.count = std::max(
            alive_count_change < 0 ? magnitude(alive_count_change) : std::uint64_t(0),
            not_alive_count_change > 0 ? magnitude(not_alive_count_change) : std::uint64_t(0));
    } else if (alive_count_change > 0) {
        result.changed = true;
        result.alive = true;
        result.count = magnitude(alive_count_change);
    }
    return result;
}

// Values copied from the actual QoS arguments supplied when creating entities.
// They describe local configuration, not a negotiated remote Writer profile.
struct EndpointQosProfile
{
    std::string reliability = "UNKNOWN";
    std::string durability = "UNKNOWN";
    std::string history = "UNKNOWN";
    int history_depth = 0;
    std::int64_t deadline_ms = -1; // -1 is DDS infinite, serialized as null.
    std::int64_t lifespan_ms = -1; // Writer only.
    std::string liveliness = "UNKNOWN";
    std::int64_t lease_ms = -1;
};

struct TopicDiagnostics
{
    CommunicationTopic topic = CommunicationTopic::UAV_STATE;
    std::uint64_t samples_total = 0;
    core::TimestampMs last_received_ms = 0;
    core::TimestampMs last_source_timestamp_ms = 0;
    std::uint64_t last_received_steady_ms = 0; // Internal monotonic clock.
    std::uint64_t last_receive_age_ms = 0;
    bool qos_configured = false;
    EndpointQosProfile reader_qos;
    EndpointQosProfile writer_qos;
    bool qos_events_supported = false;
    std::uint64_t deadline_missed_total = 0;
    std::uint64_t liveliness_changes_total = 0;
    bool liveliness_known = false;
    bool liveliness_alive = false; // Same latched semantics as health source.
    int alive_writers = 0;         // DDS aggregate counts, not aircraft counts.
    int not_alive_writers = 0;
};

struct DiagnosticEvent
{
    std::uint64_t id = 0;
    CommunicationTopic topic = CommunicationTopic::UAV_STATE;
    std::string kind;
    core::TimestampMs observed_at_ms = 0; // Local callback observation time.
    std::uint64_t count = 0;
    bool alive = false;
};

struct CommunicationDiagnosticsSnapshot
{
    bool available = false;
    std::uint32_t domain_id = 0;
    core::UavId observer_id = 0;
    core::TimestampMs observed_at_ms = 0;
    std::uint64_t observer_uptime_ms = 0;
    std::vector<TopicDiagnostics> topics;
    std::vector<DiagnosticEvent> events;
};

class ICommunicationDiagnosticsSource
{
public:
    virtual ~ICommunicationDiagnosticsSource() = default;
    // Non-consuming: cannot steal data or health deltas from an application.
    virtual CommunicationDiagnosticsSnapshot getCommunicationDiagnostics() const = 0;
};

// SDK-independent recorder shared by the real callbacks and deterministic tests.
// Lock order: a callback may hold its business mutex before this recorder's mutex;
// the recorder never acquires any business/lifecycle mutex.
class CommunicationDiagnosticsStore
{
public:
    void reset(std::uint32_t domain, core::UavId observer, std::uint64_t steady_ms)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = CommunicationDiagnosticsSnapshot();
        state_.domain_id = domain;
        state_.observer_id = observer;
        started_ms_ = steady_ms;
        next_event_id_ = 0;
        for (auto topic : {CommunicationTopic::UAV_STATE, CommunicationTopic::COLLISION_ALERT,
                           CommunicationTopic::AVOIDANCE_COMMAND, CommunicationTopic::MISSION_COMMAND,
                           CommunicationTopic::SYSTEM_STATUS, CommunicationTopic::FORMATION_COMMAND,
                           CommunicationTopic::ENVIRONMENT_MAP,
                           CommunicationTopic::OBJECT_DETECTION}) {
            TopicDiagnostics entry;
            entry.topic = topic;
            entry.qos_events_supported = topic == CommunicationTopic::UAV_STATE
                || topic == CommunicationTopic::SYSTEM_STATUS;
            state_.topics.push_back(entry);
        }
    }
    void setReady()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        state_.available = true;
    }
    void stop()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = CommunicationDiagnosticsSnapshot();
        next_event_id_ = 0;
    }
    void configure(CommunicationTopic topic, const EndpointQosProfile& reader,
                   const EndpointQosProfile& writer)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto* entry = find(topic);
        if (!entry) return;
        entry->reader_qos = reader;
        entry->writer_qos = writer;
        entry->qos_configured = true;
    }
    // Counts DDS valid_data samples before target filtering/business validation.
    // It is neither published packet count nor accepted application-state count.
    void sample(CommunicationTopic topic, core::TimestampMs source_ms, core::TimestampMs received_ms,
                std::uint64_t steady_ms = diagnosticsSteadyMs())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto* entry = find(topic);
        if (!entry) return;
        add(entry->samples_total, 1);
        entry->last_received_ms = received_ms;
        entry->last_received_steady_ms = steady_ms;
        entry->last_source_timestamp_ms = source_ms;
    }
    void deadline(CommunicationTopic topic, std::uint64_t count, core::TimestampMs observed_ms)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto* entry = find(topic);
        if (!entry || !entry->qos_events_supported || !count) return;
        add(entry->deadline_missed_total, count);
        event(topic, "DEADLINE_MISSED", observed_ms, count, false);
    }
    void liveliness(CommunicationTopic topic, bool alive, int alive_count, int not_alive_count,
                    std::uint64_t changes, core::TimestampMs observed_ms)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto* entry = find(topic);
        // Some DDS implementations can invoke the status callback while both
        // change fields are zero. That is an observation refresh, not a
        // Writer transition, so it must not overwrite the latched state or
        // create a diagnostic event.
        if (!entry || !entry->qos_events_supported || !changes) return;
        entry->liveliness_known = true;
        entry->liveliness_alive = alive;
        entry->alive_writers = std::max(0, alive_count);
        entry->not_alive_writers = std::max(0, not_alive_count);
        add(entry->liveliness_changes_total, changes);
        if (changes) event(topic, "LIVELINESS_CHANGED", observed_ms, changes, alive);
    }
    CommunicationDiagnosticsSnapshot snapshot(core::TimestampMs wall_ms, std::uint64_t steady_ms) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto result = state_;
        result.observed_at_ms = wall_ms;
        result.observer_uptime_ms = steady_ms >= started_ms_ ? steady_ms - started_ms_ : 0;
        for (auto& entry : result.topics) {
            entry.last_receive_age_ms = steady_ms >= entry.last_received_steady_ms
                ? steady_ms - entry.last_received_steady_ms : 0;
        }
        return result;
    }
private:
    static void add(std::uint64_t& target, std::uint64_t delta)
    {
        const auto maximum = std::numeric_limits<std::uint64_t>::max();
        target = delta > maximum - target ? maximum : target + delta;
    }
    TopicDiagnostics* find(CommunicationTopic topic)
    {
        for (auto& entry : state_.topics) if (entry.topic == topic) return &entry;
        return nullptr;
    }
    void event(CommunicationTopic topic, const char* kind, core::TimestampMs now,
               std::uint64_t count, bool alive)
    {
        DiagnosticEvent entry;
        add(next_event_id_, 1);
        entry.id = next_event_id_;
        entry.topic = topic;
        entry.kind = kind;
        entry.observed_at_ms = now;
        entry.count = count;
        entry.alive = alive;
        state_.events.push_back(entry);
        if (state_.events.size() > 64) state_.events.erase(state_.events.begin());
    }
    mutable std::mutex mutex_;
    CommunicationDiagnosticsSnapshot state_;
    std::uint64_t started_ms_ = 0;
    std::uint64_t next_event_id_ = 0;
};

} } // namespace multi_uav::communication
