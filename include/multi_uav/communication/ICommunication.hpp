#pragma once

#include <vector>
#include "multi_uav/core/EnvironmentMap.hpp"
#include "multi_uav/core/FormationCommand.hpp"
#include "multi_uav/core/ObjectDetection.hpp"

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace communication
	{

		/**
		 * @brief 多无人机系统的通信抽象接口。
		 *
		 * 上层业务只依赖该接口，不直接依赖具体的通信中间件。
		 *
		 * 当前计划提供两种实现：
		 * - MockCommunication：本地测试使用，不依赖 ZRDDS；
		 * - ZrddsCommunication：正式联调时接入 ZRDDS。
		 *
		 * 这样冲突检测和避障算法无需关心底层使用哪种通信方式。
		 */
		class ICommunication
		{
		public:
            // Optional camera-perception channel. One complete frame is sent
            // as detection_count samples; an empty frame uses one zero-count marker.
            virtual bool publishObjectDetection(
                const core::ObjectDetection&) { return false; }
            virtual std::vector<core::ObjectDetection>
                takeObjectDetections() { return {}; }
            // Optional versioned digital-map channel. Each sample is one
            // feature in ENVIRONMENT_MAP; unsupported transports return false.
            virtual bool publishEnvironmentMapFeature(
                const core::EnvironmentMapFeature&) { return false; }
            virtual std::vector<core::EnvironmentMapFeature>
                takeEnvironmentMapFeatures() { return {}; }
            // Optional formation lease channel; unsupported implementations return false.
            // The receiver binds expected_leader_id until stop/start. No broadcast target.
            virtual bool publishFormationCommand(const core::FormationCommand&) { return false; }
            virtual bool takeLatestFormationCommand(core::UavId, core::TimestampMs,
                                                     core::FormationCommand&) { return false; }
            // A controller process can represent a physical follower while
            // retaining its own endpoint ID. Implementations must apply the
            // same target, leader, freshness and deduplication checks as the
            // local-endpoint overload above.
            virtual bool takeLatestFormationCommandFor(
                core::UavId, core::UavId, core::TimestampMs,
                core::FormationCommand&) { return false; }
			/**
			 * @brief 虚析构函数。
			 *
			 * 确保通过接口指针销毁具体通信对象时，
			 * 能够正确调用子类的析构函数。
			 */
			virtual ~ICommunication() = default;

			/**
			 * @brief 启动当前无人机节点的通信服务。
			 *
			 * @param local_uav_id 当前节点对应的无人机编号。
			 * @return 启动成功返回 true，否则返回 false。
			 */
			virtual bool start(core::UavId local_uav_id) = 0;

			/**
			 * @brief 停止通信并释放相关资源。
			 */
			virtual void stop() = 0;

			/**
			 * @brief 发布本机当前状态。
			 *
			 * @param state 要发布的位置、速度和时间戳信息。
			 * @return 发布成功返回 true，否则返回 false。
			 */
			virtual bool publishState(
				const core::UavState& state
			) = 0;

			/**
			 * @brief 获取当前已经接收到的其他无人机状态。
			 *
			 * 调用后返回尚未处理的状态数据。
			 * 具体的队列管理方式由通信实现类负责。
			 *
			 * @return 接收到的无人机状态集合。
			 */
			virtual std::vector<core::UavState> takeReceivedStates() = 0;

			/**
             * @brief 发布本机生成的碰撞告警。
             *
             * self_id 必须是当前通信节点的无人机编号，
             * peer_id 表示与本机存在潜在冲突的无人机。
             *
             * @param alert 要发布的碰撞告警。
             * @return 发布成功返回 true，否则返回 false。
             */
			virtual bool publishCollisionAlert(
				const core::CollisionAlert& alert
			) = 0;

			/**
			 * @brief 取出本节点尚未处理的最新碰撞告警。
			 *
			 * 每个 peer_id 最多返回一条最新告警。
			 * 成功取出后清空待处理集合，但保留乱序判断基准。
			 *
			 * @return 本节点收到的最新碰撞告警集合。
			 */
			virtual std::vector<core::CollisionAlert>
				takeReceivedCollisionAlerts() = 0;

			/**
             * @brief 发布任务生命周期控制指令。
             *
             * target_uav_id 为 0 时广播给全部节点，
             * 非 0 时只发送给指定无人机。
             */
			virtual bool publishMissionCommand(
				const core::MissionCommand& command
			) = 0;

			/**
			 * @brief 取出适用于本节点的最新任务指令。
			 *
			 * 接收端使用 now_ms 拒绝未来指令和已经超过
			 * valid_until_ms 的过期指令。
			 */
			virtual bool takeLatestMissionCommand(
				core::TimestampMs now_ms,
				core::MissionCommand& output_command
			) = 0;

			/**
             * @brief 发布当前监控节点生成的系统运行状态。
             *
             * SYSTEM_STATUS 为广播 Topic，不指定目标接收节点。
             *
             * @param status 要发布的系统状态。
             * @return DDS 写入成功时返回 true，否则返回 false。
             */
			virtual bool publishSystemStatus(
				const core::SystemStatus& status
			) = 0;

			/**
			 * @brief 获取尚未被上层处理的最新系统状态。
			 *
			 * 每个 reporter_id 最多返回一条最新状态。
			 * 成功取出后清空待处理缓存，但保留序列号去重基线。
			 *
			 * @return 按 reporter_id 缓存的最新系统状态集合。
			 */
			virtual std::vector<core::SystemStatus>
				takeReceivedSystemStatuses() = 0;

			/**
			 * @brief 发布本机生成的避障控制指令。
			 *
			 * @param command 避障模块计算得到的期望速度指令。
			 * @return 发布成功返回 true，否则返回 false。
			 */
			virtual bool publishAvoidanceCommand(
				const core::AvoidanceCommand& command
			) = 0;

			virtual bool takeLatestAvoidanceCommand(
				core::AvoidanceCommand& output_command
			) = 0;
		};

	} // namespace communication
} // namespace multi_uav
