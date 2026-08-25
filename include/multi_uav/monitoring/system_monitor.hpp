// 监控节点订阅表与数据结构定义
#ifndef SYSTEM_MONITOR_HPP
#define SYSTEM_MONITOR_HPP

#include <string>
#include <vector>
#include <cstdint>
#include "multi_uav/core/Types.hpp" // 引入全项目统一的基础类型定义[cite: 1]

namespace multi_uav {
    namespace monitoring {

        // 1. 无人机实时状态数据结构（包含全项目统一的 core::UavState + 监控拓展指标）
        struct UAVStatus {
            // 基础飞行状态（直接复用 core::UavState，包含 uav_id, timestamp_ms, position, velocity）
            core::UavState state; //[cite: 1]

            // 目标点 (ENU 坐标系，复用 core::Position3D)
            core::Position3D target_position; //[cite: 1]

            // 算法与运行状态字段
            std::string planner = "APF"; // 规划器名称
            uint8_t mode = 0;            // 模式 (0: AUTO, 1: MANUAL, 2: RTL)
            uint8_t conflict = 0;        // 冲突状态 (0: 无冲突, 1: 预警, 2: 紧急规避)

            // 安全与算法评估指标
            double tcpa_s = -1.0;            // 预计碰撞时间 (s)
            double dcpa_m = -1.0;            // 预计最小距离 (m)
            double min_separation_m = 15.0;  // 当前与最近邻机距离 (m)
            int64_t state_age_ms = 0;        // 数据新鲜度/延迟 (ms)
            int32_t drop_count = 0;          // 丢包数/连续丢失帧数
            double compute_time_ms = 0.0;    // 算法单帧计算耗时 (ms)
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