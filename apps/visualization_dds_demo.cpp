#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include "multi_uav/communication/ZrddsCommunication.hpp"

namespace {
std::atomic<bool> running(true);
void onSignal(int) { running.store(false); }
}

// Native DDS traffic fixture. No flight-platform binding or avoidance algorithm.
// Domain 81 is deliberately fixed: never publish sample commands to domain 80.
int main(int argc, char** argv)
{
    std::uint64_t duration_ms = 60000;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg(argv[i]);
            if (arg == "--help") {
                std::cout << "DDS communication sample ONLY; fixed isolated domain 81.\n"
                          << "Usage: visualization_dds_demo [--duration-ms 1000..3600000]\n"
                          << "Cycle: publish 6s -> silence 4s -> publish 6s.\n"
                          << "Silence tests Deadline, not automatic Liveliness expiry.\n";
                return 0;
            }
            if (arg != "--duration-ms" || i + 1 >= argc)
                throw std::runtime_error("unknown or incomplete option: " + arg);
            const std::string value(argv[++i]);
            std::size_t parsed = 0;
            duration_ms = std::stoull(value, &parsed);
            if (parsed != value.size() || duration_ms < 1000 || duration_ms > 3600000)
                throw std::runtime_error("--duration-ms must be in [1000, 3600000]");
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 2;
    }
    using namespace multi_uav;
    communication::ZrddsCommunication publisher(81);
    if (!publisher.start(65001)) return 1;
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::cout << "COMMUNICATION SAMPLE ONLY | domain=81 | UAV=65001 | no flight output\n"
              << "Wait for feed discovery. Keep the feed in domain 81.\n";
    const auto started = communication::diagnosticsSteadyMs();
    std::uint64_t sequence = 0;
    int previous_phase = -1;
    bool failed = false;
    while (running.load()) {
        const auto elapsed = communication::diagnosticsSteadyMs() - started;
        if (elapsed >= duration_ms) break;
        const auto cycle = elapsed % 16000;
        const int phase = cycle < 6000 ? 0 : cycle < 10000 ? 1 : 2;
        if (phase != previous_phase) {
            std::cout << (phase == 0 ? "PUBLISH" : phase == 1 ? "SILENCE (process alive)" : "RECOVER")
                      << " elapsed_ms=" << elapsed << std::endl;
            previous_phase = phase;
        }
        if (phase != 1) {
            const auto now = communication::diagnosticsWallClockMs();
            const double angle = static_cast<double>(elapsed) / 5000.0;
            core::UavState state;
            state.uav_id = 65001;
            state.timestamp_ms = now;
            state.position.east_m = 4.0 * std::cos(angle);
            state.position.north_m = 4.0 * std::sin(angle);
            state.position.up_m = 2.0;
            state.velocity.east_mps = -0.8 * std::sin(angle);
            state.velocity.north_mps = 0.8 * std::cos(angle);
            core::CollisionAlert alert;
            alert.self_id = 65001;
            alert.peer_id = 65002;
            alert.sequence_number = ++sequence;
            alert.alert_timestamp_ms = now;
            alert.self_state_timestamp_ms = now;
            alert.peer_state_timestamp_ms = now;
            // Inactive sample: never pretend this fixture ran a conflict detector.
            core::AvoidanceCommand avoidance;
            avoidance.uav_id = 65001;
            avoidance.timestamp_ms = now;
            core::MissionCommand mission;
            mission.target_uav_id = 65001;
            mission.mission_id = 1;
            mission.sequence_number = sequence;
            mission.timestamp_ms = now;
            mission.valid_until_ms = now + 1000;
            mission.command_type = core::MissionCommandType::PAUSE;
            core::SystemStatus status;
            status.reporter_id = 65001;
            status.sequence_number = sequence;
            status.timestamp_ms = now;
            status.health_level = core::SystemHealthLevel::UNKNOWN;
            status.active_uav_count = 1;
            // Evaluate every write; failures must be visible in terminal/exit code.
            bool ok = publisher.publishState(state);
            ok = publisher.publishCollisionAlert(alert) && ok;
            ok = publisher.publishAvoidanceCommand(avoidance) && ok;
            ok = publisher.publishMissionCommand(mission) && ok;
            ok = publisher.publishSystemStatus(status) && ok;
            if (!ok) { failed = true; break; }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    publisher.stop();
    std::cout << (failed ? "DDS write failed" : "Communication sample stopped") << std::endl;
    return failed ? 1 : 0;
}
