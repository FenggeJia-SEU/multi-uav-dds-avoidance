#include "multi_uav/simulation/SimulationUavNode.hpp"

#include "multi_uav/simulation/SimulationTiming.hpp"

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
              adapter_(simulator_),
              current_observation_(initial_state)
        {
            // Node 初始任务状态为 Idle；业务观测不得沿用初始状态中的非零速度。
            current_observation_.velocity = core::Velocity3D();
        }

        core::TimestampMs SimulationUavNode::stepPeriodMs()
        {
            return SimulationTiming::stepPeriodMs();
        }

        core::UavState SimulationUavNode::currentObservation() const
        {
            return current_observation_;
        }

        core::TimestampMs SimulationUavNode::simulationTimeMs() const
        {
            return simulator_.state().timestamp_ms;
        }

        application::MissionExecutionState SimulationUavNode::missionState() const
        {
            return mission_application_.state();
        }

        std::uint64_t SimulationUavNode::missionId() const
        {
            return mission_application_.missionId();
        }

        void SimulationUavNode::sampleCurrentObservation(core::TimestampMs now_ms)
        {
            current_observation_ = simulator_.state();

            using application::MissionExecutionState;
            const MissionExecutionState state = missionState();
            if (state == MissionExecutionState::Idle ||
                state == MissionExecutionState::Paused ||
                state == MissionExecutionState::Aborted)
            {
                // 只修正对外的实际观测。不得调用 applyStop()，否则会覆盖
                // Paused 状态下 Adapter 为 RESUME 保留并重新校验的外部命令。
                current_observation_.velocity = core::Velocity3D();
            }

            // 业务观测时间只写入快照，不反向修改累计积分时间。
            current_observation_.timestamp_ms = now_ms;
        }

        bool SimulationUavNode::publishCurrentObservation()
        {
            return communication_.publishState(current_observation_);
        }

        bool SimulationUavNode::applyStop(core::TimestampMs now_ms)
        {
            core::AvoidanceCommand stop;
            stop.uav_id = simulator_.state().uav_id;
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
            const bool should_advance =
                result.mission_state == MissionExecutionState::Running ||
                result.mission_state == MissionExecutionState::ReturningHome;

            if (!should_advance)
            {
                // Paused 保留尚未过期的控制命令；恢复时仍由 Adapter 重检。
                // Idle/Aborted 不允许下一任务沿用本任务的速度。
                if (result.mission_state != MissionExecutionState::Paused)
                {
                    has_external_command_ = false;
                }
                result.status = SimulationUavNodeStepStatus::NotAdvancing;
            }
            else
            {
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
                    }
                }

                // 全部正常控制分支汇合到这一个推进点；悬停也推进时间但不移动位置。
                if (result.status != SimulationUavNodeStepStatus::CommandApplyFailed)
                {
                    if (!adapter_.step())
                    {
                        has_external_command_ = false;
                        result.status = SimulationUavNodeStepStatus::SimulationStepFailed;
                    }
                    else
                    {
                        result.state_advanced = true;
                    }
                }
            }

            // 每个合法递增 tick 都只生成一次快照；发布和本机检测读取同一成员。
            // 即使任务冻结或本周期推进失败，也要持续维护 UAV_STATE 的 10 Hz 心跳。
            sampleCurrentObservation(now_ms);
            result.state_published = publishCurrentObservation();
            if (!result.state_published)
            {
                has_external_command_ = false;
                result.status = SimulationUavNodeStepStatus::StatePublishFailed;
            }
            return result;
        }
    } // namespace simulation
} // namespace multi_uav
