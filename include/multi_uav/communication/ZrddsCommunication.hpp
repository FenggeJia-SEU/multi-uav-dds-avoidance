#pragma once

#include <memory>
#include <vector>

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/communication/CommunicationDiagnostics.hpp"
#include "multi_uav/communication/ICommunicationHealthSource.hpp"
#include "multi_uav/communication/IMonitoringEventSource.hpp"
#include "multi_uav/communication/IStateReceiveStatisticsSource.hpp"

namespace multi_uav
{
	namespace communication
	{

		/**
		 * @brief 基于 ZRDDS 的实际通信实现。
		 *
		 * 上层业务只依赖 ICommunication。
		 *
		 * ZRDDS SDK 的具体类型和实现细节通过 PImpl
		 * 隐藏在 ZrddsCommunication.cpp 中，避免
		 * ZRDDS 依赖泄漏到公共头文件。
		 */
		class ZrddsCommunication final :
			public ICommunication,
			public IStateReceiveStatisticsSource,
			public ICommunicationHealthSource,
			public IMonitoringEventSource,
			public ICommunicationDiagnosticsSource
		{
		public:
            bool publishObjectDetection(
                const core::ObjectDetection& detection) override;
            std::vector<core::ObjectDetection>
                takeObjectDetections() override;
            bool publishEnvironmentMapFeature(
                const core::EnvironmentMapFeature& feature) override;
            std::vector<core::EnvironmentMapFeature>
                takeEnvironmentMapFeatures() override;
            bool publishFormationCommand(const core::FormationCommand& command) override;
            bool takeLatestFormationCommand(core::UavId expected_leader_id, core::TimestampMs now_ms,
                                            core::FormationCommand& output) override;
            bool takeLatestFormationCommandFor(core::UavId target_uav_id,
                core::UavId expected_leader_id, core::TimestampMs now_ms,
                core::FormationCommand& output) override;
			ZrddsCommunication();

			explicit ZrddsCommunication(std::uint32_t domain_id);

			CommunicationDiagnosticsSnapshot getCommunicationDiagnostics() const override;

			~ZrddsCommunication() override;

			// ZRDDS 通信对象包含非复制资源，因此禁止复制。
			ZrddsCommunication(const ZrddsCommunication&) = delete;

			ZrddsCommunication& operator=(
				const ZrddsCommunication&) = delete;

			/**
			 * @brief 启动当前无人机节点的通信服务。
			 *
			 * @param local_uav_id 当前无人机编号。
			 * @return 启动成功返回 true，否则返回 false。
			 */
			bool start(core::UavId local_uav_id) override;

			/**
			 * @brief 停止通信并释放相关资源。
			 */
			void stop() override;

			/**
			 * @brief 发布本机 UAV_STATE。
			 *
			 * @param state 本机当前状态。
			 * @return 发布成功返回 true，否则返回 false。
			 */
			bool publishState(
				const core::UavState& state) override;

			/**
			 * @brief 获取当前已经接收到的其他无人机状态。
			 *
			 * 返回后，当前内部待处理队列被清空。
			 */
			std::vector<core::UavState>
				takeReceivedStates() override;

			StateReceiveStatistics
				takeStateReceiveStatistics() override;

			CommunicationHealthSnapshot
				takeCommunicationHealth() override;

			/**
             * @brief 通过 ZRDDS 发布碰撞告警。
             */
			bool publishCollisionAlert(
				const core::CollisionAlert& alert) override;

			/**
			 * @brief 取出当前节点收到的最新碰撞告警。
			 *
			 * 每个 peer_id 最多返回一条最新告警。
			 */
			std::vector<core::CollisionAlert>
				takeReceivedCollisionAlerts() override;

			bool publishMissionCommand(
				const core::MissionCommand& command) override;

			bool takeLatestMissionCommand(
				core::TimestampMs now_ms,
				core::MissionCommand& output_command) override;

			/**
             * @brief 通过 ZRDDS 发布系统运行状态。
             */
			bool publishSystemStatus(
				const core::SystemStatus& status) override;

			/**
			 * @brief 获取每个发布节点尚未处理的一条最新系统状态。
			 */
			std::vector<core::SystemStatus>
				takeReceivedSystemStatuses() override;

			/**
			 * @brief 发布避障控制指令。
			 *
			 * 当前阶段暂未接入 AVOIDANCE_COMMAND DDS Topic。
			 */
			bool publishAvoidanceCommand(
				const core::AvoidanceCommand& command) override;

			bool takeLatestAvoidanceCommand(
				core::AvoidanceCommand& output_command) override;

			std::vector<core::CollisionAlert>
				takeObservedCollisionAlerts() override;

			std::vector<core::AvoidanceCommand>
				takeObservedAvoidanceCommands() override;

		private:
			/**
			 * @brief ZRDDS 具体实现。
			 *
			 * ZRDDS 类型全部隐藏在 .cpp 中。
			 */
			struct Impl;

			std::unique_ptr<Impl> impl_;
		};

	} // namespace communication
} // namespace multi_uav
