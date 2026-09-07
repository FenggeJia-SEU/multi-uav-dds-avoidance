// 监控节点订阅表与数据结构定义
#ifndef SYSTEM_MONITOR_HPP
#define SYSTEM_MONITOR_HPP

#include <string>
#include <vector>
#include <cstdint>
#include "multi_uav/core/Types.hpp" // 引入全项目统一的基础类型定义

namespace multi_uav {
	namespace monitoring {

		// 1. 无人机实时状态数据结构（包含全项目统一的 core::UavState + 监控拓展指标）
		struct UAVStatus {
			// 基础飞行状态（复用 core::UavState，包含 uav_id, timestamp_ms, position, velocity）
			core::UavState state;

			// 目标点 (默认集中初始化：调用默认构造函数后将 ENU 设为 -999.0)
			core::Position3D target_position = [] {
				core::Position3D pos;
				pos.east_m = -999.0;
				pos.north_m = -999.0;
				pos.up_m = -999.0;
				return pos;
			}();

			// 算法与运行状态字段（未获得真实元信息时保持明确的 UNKNOWN/255 语义，严禁硬编码伪造）
			std::string planner = "UNKNOWN"; // 规划器名称 (未知/未匹配时)
			uint8_t mode = 255;              // 模式 (255: UNKNOWN, 0: AUTO, 1: MANUAL, 2: RTL)
			bool avoidance_active = false;
			uint8_t conflict = 255;          // 冲突状态 (255: UNKNOWN 未收到过检测, 0: NONE 无冲突, 1: WARNING, 2: CRITICAL)
			uint8_t risk_level = 0;          // 风险等级 (0: NONE, 1: WARNING, 2: CRITICAL)

			// 安全与算法评估指标（未评估或未知字段采用明确无效语义 -1 / -1.0）
			double tcpa_s = -1.0;            // 预计碰撞时间 (s)
			double dcpa_m = -1.0;            // 预计最小距离 (m)
			double min_separation_m = -1.0;  // 当前与最近邻机距离 (m)
			int64_t state_age_ms = 0;        // 数据新鲜度/延迟 (ms)
			int32_t drop_count = -1;         // 丢包数/连续丢失帧数 (未计算时为 -1)
			double compute_time_ms = -1.0;   // 算法单帧计算耗时 (ms, 未计算时为 -1.0)
			uint64_t command_timestamp_ms = 0;// 避障指令时间戳 (ms)
		};

		// 2. 监控节点订阅表
		struct SubscriptionTable {
			std::string topic_uav_state = "UAV/State/Global";      // 订阅全网无人机状态
			std::string topic_alert_event = "UAV/Alert/Event";      // 订阅预警/碰撞事件
			std::string topic_system_health = "System/Health/Log";  // 订阅节点心跳与健康度
		};

	} // namespace monitoring
} // namespace multi_uav

#endif // SYSTEM_MONITOR_HPP