#ifndef SYSTEM_MONITOR_HPP
#define SYSTEM_MONITOR_HPP
//监控节点订阅表与数据结构定义
#include <string>
#include <vector>
#include <cstdint>

namespace multi_uav {
    namespace monitoring {

        // 1. 无人机实时状态数据结构（统一字段定义）
        struct UAVStatus {
            int64_t timestamp_ms;    // 时间戳 (毫秒)
            int32_t uav_id;          // 无人机 ID
            double pos_x;            // 位置 X (m)
            double pos_y;            // 位置 Y (m)
            double pos_z;            // 位置 Z (m)
            double vel_x;            // 速度 Vx (m/s)
            double vel_y;            // 速度 Vy (m/s)
            double vel_z;            // 速度 Vz (m/s)
            uint8_t flight_state;    // 飞行状态 (0: 正常, 1: 预警, 2: 避障中, 3: 异常)
            double min_distance;     // 当前与最近邻机距离 (m)
        };

        // 2. 监控节点订阅表草案
        struct SubscriptionTable {
            std::string topic_uav_state = "UAV/State/Global";      // 订阅全网无人机状态
            std::string topic_alert_event = "UAV/Alert/Event";      // 订阅预警/碰撞事件
            std::string topic_system_health = "System/Health/Log";  // 订阅节点心跳与健康度
        };

    } // namespace monitoring
} // namespace multi_uav

#endif // SYSTEM_MONITOR_HPP