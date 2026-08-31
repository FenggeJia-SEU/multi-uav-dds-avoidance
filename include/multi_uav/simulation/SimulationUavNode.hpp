#pragma once

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/simulation/SimulationUavAdapter.hpp"

namespace multi_uav
{
	namespace simulation
	{
		struct SimulationUavNodeConfig
		{
			double max_speed_mps = 10.0;
			// Node 附加的年龄上限；不能放宽现有 Adapter 的 300 ms 校验。
			core::TimestampMs max_command_age_ms = 300;
		};

		enum class SimulationUavNodeStepStatus
		{
			Success,
			CommandApplyFailed,
			SimulationStepFailed,
			StatePublishFailed
		};

		struct SimulationUavNodeStepResult
		{
			SimulationUavNodeStepStatus status = SimulationUavNodeStepStatus::Success;
			bool command_received = false;
			bool command_accepted = false;
			bool conservative_stop = false;
			bool state_advanced = false;
			bool state_published = false;
		};

		/**
		 * @brief 单架仿真无人机的固定步长命令消费与状态发布核心。
		 *
		 * 调用者提供独立的 ICommunication 实例，以 initial_state.uav_id 启动；
		 * 通信对象必须比 Node 活得更久，start/stop 由调用者管理。
		 * 本类独占该实例的避障命令 take；不消费任务/邻机/监控消息。
		 * 所有 Node 方法由同一线程调用；DDS 回调只更新通信层缓存。
		 *
		 * 每次 step 只取一次最新命令、推进 100 ms、发布一次状态。
		 * 时间校验使用推进前的仿真时间；外部调度器负责真实时间里的 10 Hz。
		 * 无有效命令/命令过期时零速度停车；active=false 仍执行 desired_velocity。
		 *
		 * 不处理 MissionCommand，不提供 preferred velocity，不访问 ZRDDS SDK。
		 * 不支持运行中 reset；新实验需重建 Node 并重启通信以清空去重基线。
		 */
		class SimulationUavNode final
		{
		public:
			SimulationUavNode(
				communication::ICommunication& communication,
				const core::UavState& initial_state,
				const SimulationUavNodeConfig& config);

			// 内部 Adapter 引用内部 Simulator，不能复制或移动。
			SimulationUavNode(const SimulationUavNode&) = delete;
			SimulationUavNode& operator=(const SimulationUavNode&) = delete;
			SimulationUavNode(SimulationUavNode&&) = delete;
			SimulationUavNode& operator=(SimulationUavNode&&) = delete;

			static core::TimestampMs stepPeriodMs();
			core::UavState state() const;

			// 可用于发布初始状态或重发当前状态；不取命令、不推进时间。
			bool publishState();

			// 发布失败时 state_advanced 仍为 true，禁止把重试发布写成再次 step。
			SimulationUavNodeStepResult step();

		private:
			bool isUsable(const core::AvoidanceCommand& command) const;
			bool applyStop();

			communication::ICommunication& communication_;
			SimulationUavNodeConfig config_;
			KinematicSimulator simulator_;
			SimulationUavAdapter adapter_;
			core::AvoidanceCommand latest_command_;
			bool has_command_ = false;
			bool has_accepted_timestamp_ = false;
			core::TimestampMs last_accepted_timestamp_ms_ = 0;
		};
	} // namespace simulation
} // namespace multi_uav
