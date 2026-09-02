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
}

int main()
{
    const core::UavId self_id = 1001;
    const core::UavId peer_id = 1002;
    const core::UavId controller_id = 9000;
    const core::UavId command_observer_id = 9001;
    const core::TimestampMs initial_time = 1000;

    communication::ZrddsCommunication self_communication;
    communication::ZrddsCommunication peer_communication;
    communication::ZrddsCommunication controller_communication;
    communication::ZrddsCommunication command_observer_communication;

    if (!self_communication.start(self_id) ||
        !peer_communication.start(peer_id) ||
        !controller_communication.start(controller_id) ||
        !command_observer_communication.start(command_observer_id))
    {
        std::cerr << "[FAIL] ZRDDS communication startup failed" << std::endl;
        return 1;
    }

    const core::UavState self_initial =
        makeState(self_id, initial_time, -5.0, 1.0);
    const core::UavState peer_state =
        makeState(peer_id, initial_time, 5.0, -1.0);

    simulation::SimulationUavNode self_node(self_communication, self_initial);

    if (!controller_communication.publishMissionCommand(
            startCommand(self_id, initial_time)))
    {
        std::cerr << "[FAIL] START mission command publish failed" << std::endl;
        return 1;
    }

    if (simulation::SimulationUavNode::stepPeriodMs() != 100)
    {
        std::cerr << "[FAIL] unexpected simulation step period" << std::endl;
        return 1;
    }
    const simulation::SimulationUavNodeStepResult start_result =
        self_node.tick(initial_time);
    if (!start_result.state_published ||
        self_node.missionState() != app::MissionExecutionState::Running)
    {
        std::cerr << "[FAIL] SimulationUavNode did not enter Running" << std::endl;
        return 1;
    }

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
        [initial_time]() { return initial_time; });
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
        pipeline_config, controller_communication, ingestion, recording_source,
        collision_alert_application, avoidance_application);

    if (!self_communication.publishState(self_initial) ||
        !peer_communication.publishState(peer_state))
    {
        std::cerr << "[FAIL] initial UAV_STATE publish failed" << std::endl;
        return 1;
    }

    core::UavState received_self;
    core::UavState received_peer;
    if (!waitForStates(
            controller_communication, self_id, peer_id, initial_time - 1,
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
        pipeline.step(received_self, initial_time);
    if (!cycle.detection_executed || !cycle.avoidance_executed ||
        !cycle.avoidance_succeeded)
    {
        std::cerr << "[FAIL] detection-to-avoidance cycle failed" << std::endl;
        return 1;
    }

    if (recording_source.calls() != 1 ||
        recording_source.lastReport().evaluation_timestamp_ms != initial_time)
    {
        std::cerr << "[FAIL] detection report was not produced exactly once"
                  << std::endl;
        return 1;
    }

    core::AvoidanceCommand received_command;
    const auto command_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(2000);
    bool command_received = false;
    do
    {
        command_received = command_observer_communication.takeLatestAvoidanceCommand(
            received_command);
        if (!command_received)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    } while (!command_received &&
        std::chrono::steady_clock::now() < command_deadline);
    if (!command_received || received_command.uav_id != self_id ||
        received_command.timestamp_ms !=
            recording_source.lastReport().evaluation_timestamp_ms)
    {
        std::cerr << "[FAIL] command DDS sample identity/timestamp mismatch"
                  << std::endl;
        return 1;
    }

    const simulation::SimulationUavNodeStepResult command_result =
        self_node.tick(initial_time + simulation::SimulationUavNode::stepPeriodMs());
    if (!command_result.command_received ||
        !command_result.command_accepted ||
        !command_result.state_advanced)
    {
        std::cerr << "[FAIL] SimulationUavNode did not consume command" << std::endl;
        return 1;
    }

    const core::UavState next_state = self_node.currentObservation();
    if (next_state.timestamp_ms != initial_time + 100 ||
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
            controller_communication, self_id, initial_time,
            received_next_state, 2000) ||
        received_next_state.timestamp_ms != initial_time + 100 ||
        !finiteVelocity(received_next_state.velocity))
    {
        std::cerr << "[FAIL] controller did not receive next UAV_STATE over DDS"
                  << std::endl;
        return 1;
    }
    controller_communication.stop();
    command_observer_communication.stop();
    peer_communication.stop();
    self_communication.stop();
    std::cout << "Detection -> avoidance -> command -> simulation ZRDDS integration passed."
              << std::endl;
    return 0;
}
