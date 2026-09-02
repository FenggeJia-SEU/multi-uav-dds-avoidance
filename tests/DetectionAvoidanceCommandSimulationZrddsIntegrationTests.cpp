#include "multi_uav/application/AvoidanceApplication.hpp"
#include "multi_uav/application/CollisionAlertApplication.hpp"
#include "multi_uav/application/CommunicationCollisionAlertSink.hpp"
#include "multi_uav/application/CommunicationCommandSink.hpp"
#include "multi_uav/application/DetectionCollisionAlertPipeline.hpp"
#include "multi_uav/application/DetectionReportSource.hpp"
#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/simulation/SimulationUavNode.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

namespace
{
    namespace app = multi_uav::application;
    namespace avoidance = multi_uav::avoidance;
    namespace communication = multi_uav::communication;
    namespace core = multi_uav::core;
    namespace detection = multi_uav::detection;
    namespace simulation = multi_uav::simulation;
    namespace monitoring = multi_uav::monitoring;

    core::UavState makeState(
        core::UavId id,
        core::TimestampMs timestamp,
        double east,
        double east_velocity)
    {
        core::UavState state;
        state.uav_id = id;
        state.timestamp_ms = timestamp;
        state.position.east_m = east;
        state.position.north_m = 0.0;
        state.position.up_m = 0.0;
        state.velocity.east_mps = east_velocity;
        state.velocity.north_mps = 0.0;
        state.velocity.up_mps = 0.0;
        return state;
    }

    core::MissionCommand startCommand(core::UavId target, core::TimestampMs now)
    {
        core::MissionCommand command;
        command.target_uav_id = target;
        command.mission_id = 1;
        command.sequence_number = 1;
        command.timestamp_ms = now;
        command.valid_until_ms = now + 5000;
        command.command_type = core::MissionCommandType::START;
        return command;
    }

    bool finiteVelocity(const core::Velocity3D& velocity)
    {
        return std::isfinite(velocity.east_mps) &&
            std::isfinite(velocity.north_mps) &&
            std::isfinite(velocity.up_mps);
    }

    // ZRDDS 2.5.0 cannot reliably tear down several Participants sequentially
    // in one process after discovery traffic. Production runs one Participant
    // per process, while the dedicated communication integration test covers
    // stop(). End this multi-node test before stack communication destruction.
    class ProcessExitGuard final
    {
    public:
        ProcessExitGuard()
            : exit_code_(EXIT_FAILURE)
        {
        }

        ~ProcessExitGuard()
        {
            std::_Exit(exit_code_);
        }

        void markSuccess()
        {
            exit_code_ = EXIT_SUCCESS;
        }

    private:
        int exit_code_;
    };

    class RecordingDetectionSource final : public app::IDetectionReportSource
    {
    public:
        explicit RecordingDetectionSource(app::IDetectionReportSource& source)
            : source_(source), calls_(0)
        {
        }

        detection::ConflictDetectionReport detect() override
        {
            ++calls_;
            last_report_ = source_.detect();
            return last_report_;
        }

        std::size_t calls() const { return calls_; }
        const detection::ConflictDetectionReport& lastReport() const
        {
            return last_report_;
        }

    private:
        app::IDetectionReportSource& source_;
        std::size_t calls_;
        detection::ConflictDetectionReport last_report_;
    };

    bool waitForState(
        communication::ICommunication& receiver,
        core::UavId id,
        core::TimestampMs minimum_timestamp,
        core::UavState& result,
        core::TimestampMs timeout_ms)
    {
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(timeout_ms);
        do
        {
            const std::vector<core::UavState> states =
                receiver.takeReceivedStates();
            for (const core::UavState& state : states)
            {
                if (state.uav_id == id &&
                    state.timestamp_ms > minimum_timestamp)
                {
                    result = state;
                    return true;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
    }

    bool waitForStates(
        communication::ICommunication& receiver,
        core::UavId self_id,
        core::UavId peer_id,
        core::TimestampMs minimum_timestamp,
        core::UavState& self_state,
        core::UavState& peer_state,
        core::TimestampMs timeout_ms)
    {
        bool got_self = false;
        bool got_peer = false;
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(timeout_ms);
        do
        {
            const std::vector<core::UavState> states =
                receiver.takeReceivedStates();
            for (const core::UavState& state : states)
            {
                if (state.timestamp_ms <= minimum_timestamp)
                {
                    continue;
                }
                if (state.uav_id == self_id)
                {
                    self_state = state;
                    got_self = true;
                }
                else if (state.uav_id == peer_id)
                {
                    peer_state = state;
                    got_peer = true;
                }
            }
            if (got_self && got_peer)
            {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
    }

    bool waitForObservedCommand(
        communication::ZrddsCommunication& observer,
        core::UavId target_id,
        core::TimestampMs expected_timestamp,
        core::AvoidanceCommand& result,
        core::TimestampMs timeout_ms)
    {
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(timeout_ms);
        do
        {
            const std::vector<core::AvoidanceCommand> commands =
                observer.takeObservedAvoidanceCommands();
            for (const core::AvoidanceCommand& command : commands)
            {
                if (command.uav_id == target_id &&
                    command.timestamp_ms == expected_timestamp)
                {
                    result = command;
                    return true;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
    }

    bool waitForRunningNode(
        communication::ZrddsCommunication& controller,
        simulation::SimulationUavNode& node,
        const core::MissionCommand& command,
        core::TimestampMs first_tick_ms,
        simulation::SimulationUavNodeStepResult& result,
        core::TimestampMs& running_tick_ms)
    {
        const int max_attempts = 50;
        for (int attempt = 0; attempt < max_attempts; ++attempt)
        {
            if (!controller.publishMissionCommand(command))
            {
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));

            running_tick_ms = first_tick_ms +
                static_cast<core::TimestampMs>(attempt);
            result = node.tick(running_tick_ms);
            if (node.missionState() ==
                app::MissionExecutionState::Running)
            {
                return result.state_published;
            }
        }
        return false;
    }
}

int main()
{
    const core::UavId self_id = 1001;
    const core::UavId peer_id = 1002;
    const core::UavId controller_id = 9000;
    const core::TimestampMs initial_time = 1000;

    communication::ZrddsCommunication self_communication;
    communication::ZrddsCommunication peer_communication;
    communication::ZrddsCommunication controller_communication;
    ProcessExitGuard process_exit_guard;

    if (!self_communication.start(self_id) ||
        !peer_communication.start(peer_id) ||
        !controller_communication.start(controller_id))
    {
        std::cerr << "[FAIL] ZRDDS communication startup failed" << std::endl;
        return 1;
    }

    const core::UavState self_initial =
        makeState(self_id, initial_time, -5.0, 1.0);
    simulation::SimulationUavNode self_node(self_communication, self_initial);

    if (simulation::SimulationUavNode::stepPeriodMs() != 100)
    {
        std::cerr << "[FAIL] unexpected simulation step period" << std::endl;
        return 1;
    }
    simulation::SimulationUavNodeStepResult start_result;
    core::TimestampMs cycle_time = initial_time;
    if (!waitForRunningNode(
            controller_communication,
            self_node,
            startCommand(self_id, initial_time),
            initial_time,
            start_result,
            cycle_time))
    {
        std::cerr << "[FAIL] SimulationUavNode did not enter Running" << std::endl;
        return 1;
    }

    const core::UavState self_cycle_state =
        self_node.currentObservation();
    const core::UavState peer_state =
        makeState(peer_id, cycle_time, 5.0, -1.0);

    if (!peer_communication.publishState(peer_state))
    {
        std::cerr << "[FAIL] peer UAV_STATE publish failed" << std::endl;
        return 1;
    }
    detection::UavStateCache cache;
    detection::ConflictDetectionService detection_service;
    monitoring::SystemStatusDataCollector monitoring_collector;
    app::UavStateIngestionService ingestion(
        self_communication, cache, monitoring_collector);
    app::DetectionReportSource report_source(
        cache, detection_service, self_id,
        [cycle_time]() { return cycle_time; });
    RecordingDetectionSource recording_source(report_source);

    avoidance::DelayAwareOrcaPlanner planner;
    avoidance::AvoidanceService avoidance_service(planner);
    app::AvoidanceServiceAdapter avoidance_adapter(avoidance_service);
    core::Velocity3D preferred_velocity;
    preferred_velocity.east_mps = 1.0;
    app::FixedPreferredVelocitySource preferred_velocity_source(
        preferred_velocity);
    app::CommunicationCommandSink command_sink(controller_communication);
    app::AvoidanceApplication avoidance_application(
        recording_source, preferred_velocity_source, avoidance_adapter,
        command_sink);
    app::CommunicationCollisionAlertSink alert_sink(controller_communication);
    app::CollisionAlertApplication collision_alert_application(
        app::CollisionAlertApplicationConfig(), recording_source, alert_sink);

    app::DetectionCollisionAlertPipelineConfig pipeline_config;
    pipeline_config.authoritative_reporter_id = controller_id;
    app::DetectionCollisionAlertPipeline pipeline(
        pipeline_config, controller_communication, controller_communication,
        ingestion, recording_source, collision_alert_application,
        avoidance_application);

    if (!self_communication.publishState(self_cycle_state) ||
        !peer_communication.publishState(peer_state))
    {
        std::cerr << "[FAIL] initial UAV_STATE publish failed" << std::endl;
        return 1;
    }

    core::UavState received_self;
    core::UavState received_peer;
    if (!waitForStates(
            controller_communication, self_id, peer_id, cycle_time - 1,
            received_self, received_peer, 2000))
    {
        std::cerr << "[FAIL] controller did not receive initial UAV_STATE samples"
                  << std::endl;
        return 1;
    }

    const std::vector<core::UavState> received_batch =
        {received_self, received_peer};
    ingestion.ingestBatch(received_batch);

    const app::DetectionCollisionAlertPipelineReport cycle =
        pipeline.step(received_self, cycle_time);
    if (!cycle.detection_executed || !cycle.avoidance_executed ||
        !cycle.avoidance_succeeded)
    {
        std::cerr << "[FAIL] detection-to-avoidance cycle failed" << std::endl;
        return 1;
    }

    if (recording_source.calls() != 1 ||
        recording_source.lastReport().evaluation_timestamp_ms != cycle_time)
    {
        std::cerr << "[FAIL] detection report was not produced exactly once"
                  << std::endl;
        return 1;
    }

    core::AvoidanceCommand target_observed_command;
    if (!waitForObservedCommand(
            self_communication,
            self_id,
            recording_source.lastReport().evaluation_timestamp_ms,
            target_observed_command,
            2000) ||
        target_observed_command.uav_id != self_id ||
        target_observed_command.timestamp_ms !=
            recording_source.lastReport().evaluation_timestamp_ms)
    {
        std::cerr << "[FAIL] target UAV did not receive command over DDS"
                  << std::endl;
        return 1;
    }

    const simulation::SimulationUavNodeStepResult command_result =
        self_node.tick(cycle_time + simulation::SimulationUavNode::stepPeriodMs());
    if (!command_result.command_received ||
        !command_result.command_accepted ||
        !command_result.state_advanced)
    {
        std::cerr << "[FAIL] SimulationUavNode did not consume command" << std::endl;
        return 1;
    }

    const core::UavState next_state = self_node.currentObservation();
    if (next_state.timestamp_ms != cycle_time + 100 ||
        !finiteVelocity(next_state.velocity))
    {
        std::cerr << "[FAIL] simulator did not produce a valid next state" << std::endl;
        return 1;
    }

    if (!self_node.publishCurrentObservation())
    {
        std::cerr << "[FAIL] next UAV_STATE publish failed" << std::endl;
        return 1;
    }
    core::UavState received_next_state;
    if (!waitForState(
            controller_communication, self_id, cycle_time,
            received_next_state, 2000) ||
        received_next_state.timestamp_ms != cycle_time + 100 ||
        !finiteVelocity(received_next_state.velocity))
    {
        std::cerr << "[FAIL] controller did not receive next UAV_STATE over DDS"
                  << std::endl;
        return 1;
    }
    std::cout << "Detection -> avoidance -> command -> simulation ZRDDS integration passed."
              << std::endl;
    process_exit_guard.markSuccess();
    return 0;
}
