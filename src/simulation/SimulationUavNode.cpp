#include "multi_uav/simulation/SimulationUavNode.hpp"

namespace multi_uav
{
    namespace simulation
    {
        SimulationUavNode::SimulationUavNode(
            communication::ICommunication& communication,
            const core::UavState& initial_state,
            const SimulationUavNodeConfig& config)
            : communication_(communication),
              mission_source_(communication),
              mission_application_(mission_source_),
              simulator_(initial_state, {stepPeriodMs(), config.max_speed_mps}),
              adapter_(simulator_)
        {
        }

        core::TimestampMs SimulationUavNode::stepPeriodMs()
        {
            return 100;
        }

        core::UavState SimulationUavNode::state() const
        {
            return simulator_.state();
        }

        application::MissionExecutionState SimulationUavNode::missionState() const
        {
            return mission_application_.state();
        }

        std::uint64_t SimulationUavNode::missionId() const
        {
            return mission_application_.missionId();
        }

        bool SimulationUavNode::publishState(core::TimestampMs now_ms)
        {
            core::UavState observation = state();
            // 只标记这次观测的时间，不改模拟器的累计积分时间和位置。
            observation.timestamp_ms = now_ms;
            return communication_.publishState(observation);
        }

        bool SimulationUavNode::applyStop(core::TimestampMs now_ms)
        {
            core::AvoidanceCommand stop;
            stop.uav_id = state().uav_id;
            stop.timestamp_ms = now_ms;
            stop.active = false;
            stop.desired_velocity = core::Velocity3D();
            // 本地安全降级不伪装成外部新命令，不发布 AVOIDANCE_COMMAND。
            return adapter_.applyCommand(stop, now_ms);
        }

        SimulationUavNodeStepResult SimulationUavNode::tick(core::TimestampMs now_ms)
        {
            SimulationUavNodeStepResult result;
            result.mission_state = missionState();
            if (has_tick_time_ && now_ms <= last_tick_ms_)
            {
                result.status = SimulationUavNodeStepStatus::NonIncreasingTickTime;
                return result;
            }
            has_tick_time_ = true;
            last_tick_ms_ = now_ms;

            // 必须先处理任务指令；暂停中仍能响应 RESUME/ABORT。
            const std::uint64_t previous_mission_id = missionId();
            result.mission_status = mission_application_.step(now_ms);
            result.mission_state = missionState();
            if (missionId() != previous_mission_id)
            {
                has_external_command_ = false;
            }

            using application::MissionExecutionState;
            if (result.mission_state != MissionExecutionState::Running &&
                result.mission_state != MissionExecutionState::ReturningHome)
            {
                // Paused 保留尚未过期的控制命令；恢复时仍由 Adapter 重检。
                // Idle/Aborted 不允许下一任务沿用本任务的速度。
                if (result.mission_state != MissionExecutionState::Paused)
                {
                    has_external_command_ = false;
                }
                result.status = SimulationUavNodeStepStatus::NotAdvancing;
                return result;
            }

            core::AvoidanceCommand received;
            // Running/ReturningHome 每周期只取一次；其他状态完全不取避障命令。
            result.command_received = communication_.takeLatestAvoidanceCommand(received);
            if (result.command_received)
            {
                result.command_accepted = adapter_.applyCommand(received, now_ms);
                if (result.command_accepted)
                {
                    has_external_command_ = true;
                }
            }

            // 新鲜度计算只存在于 Adapter：缓存也沿用原始检测时刻，
            // 晚到或无效的消息不能给旧速度续期；恰好 300 ms 仍有效。
            if (!has_external_command_ || !adapter_.hasFreshCommand(now_ms))
            {
                has_external_command_ = false;
                result.conservative_stop = true;
                if (!applyStop(now_ms))
                {
                    result.status = SimulationUavNodeStepStatus::CommandApplyFailed;
                    return result;
                }
            }

            // 全部控制分支汇合到这一个推进点；悬停也推进时间，但不移动位置。
            if (!adapter_.step())
            {
                has_external_command_ = false;
                result.status = SimulationUavNodeStepStatus::SimulationStepFailed;
                return result;
            }
            result.state_advanced = true;
            result.state_published = publishState(now_ms);
            if (!result.state_published)
            {
                has_external_command_ = false;
                result.status = SimulationUavNodeStepStatus::StatePublishFailed;
            }
            return result;
        }
    } // namespace simulation
} // namespace multi_uav
