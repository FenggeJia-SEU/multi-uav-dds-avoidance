#pragma once

#include "multi_uav/application/CommunicationMissionCommandSource.hpp"
#include "multi_uav/application/MissionCommandApplication.hpp"
#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/simulation/SimulationUavAdapter.hpp"

namespace multi_uav
{
    namespace simulation
    {
        struct SimulationUavNodeConfig
        {
            double max_speed_mps = 10.0;
        };

        enum class SimulationUavNodeStepStatus
        {
            Success,
            NotAdvancing,
            NonIncreasingTickTime,
            CommandApplyFailed,
            SimulationStepFailed,
            StatePublishFailed
        };

        struct SimulationUavNodeStepResult
        {
            SimulationUavNodeStepStatus status = SimulationUavNodeStepStatus::Success;
            application::MissionCommandStepStatus mission_status =
                application::MissionCommandStepStatus::NoCommand;
            application::MissionExecutionState mission_state =
                application::MissionExecutionState::Idle;
            bool command_received = false;
            bool command_accepted = false;
            bool conservative_stop = false;
            bool state_advanced = false;
            bool state_published = false;
        };

        /**
         * @brief 单架无人机的任务驱动、固定步长仿真节点。
         *
         * 外部 composition root 以 10 Hz 串行调用 tick(now_ms)，本类不创建线程。
         * now_ms 是与检测评估、MissionCommand 共用的单调业务时钟；暂停时仍递增。
         * state().timestamp_ms 是累计积分的仿真时间，只在有效控制周期增加 100 ms。
         * 发布的 UAV_STATE 使用采样时刻 now_ms，避免暂停后把新观测标成陈旧数据。
         *
         * 通信对象由外部按 initial_state.uav_id 启动，其生命周期必须长于 Node。
         * 本节点独占该通信实例的 Mission/避障命令消费；不消费其他 Topic。
         * 任务状态机、接收缓存、指令校验分别复用现有 Application、通信层和 Adapter。
         * 不生成检测报告或返航速度，不修改收到的命令时间戳或 active 标志。
         */
        class SimulationUavNode final
        {
        public:
            SimulationUavNode(
                communication::ICommunication& communication,
                const core::UavState& initial_state,
                const SimulationUavNodeConfig& config = SimulationUavNodeConfig());

            // 成员之间持有引用，因此不能复制或移动节点。
            SimulationUavNode(const SimulationUavNode&) = delete;
            SimulationUavNode& operator=(const SimulationUavNode&) = delete;
            SimulationUavNode(SimulationUavNode&&) = delete;
            SimulationUavNode& operator=(SimulationUavNode&&) = delete;

            static core::TimestampMs stepPeriodMs();
            core::UavState state() const;
            application::MissionExecutionState missionState() const;
            std::uint64_t missionId() const;

            // 发布当前状态的独立观测；不消费命令、不积分，可用于初始发布和发布重试。
            bool publishState(core::TimestampMs now_ms);

            // 同一或倒退的 now_ms 不重复消费/推进。时间跳跃也不补跑多个周期。
            // 发布失败时 state_advanced 仍为 true，应重试 publishState 而不是重跑 tick。
            SimulationUavNodeStepResult tick(core::TimestampMs now_ms);

        private:
            bool applyStop(core::TimestampMs now_ms);

            communication::ICommunication& communication_;
            application::CommunicationMissionCommandSource mission_source_;
            application::MissionCommandApplication mission_application_;
            KinematicSimulator simulator_;
            SimulationUavAdapter adapter_;
            // 仅记录是否接受过外部命令；完整速度命令只在 Adapter 中缓存。
            bool has_external_command_ = false;
            bool has_tick_time_ = false;
            core::TimestampMs last_tick_ms_ = 0;
        };
    } // namespace simulation
} // namespace multi_uav
