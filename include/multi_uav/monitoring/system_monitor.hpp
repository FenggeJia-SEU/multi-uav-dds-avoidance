//监控节点订阅表与数据结构定义
#ifndef SYSTEM_MONITOR_HPP
#define SYSTEM_MONITOR_HPP

#include <string>
#include <vector>
#include <cstdint>

namespace multi_uav {
    namespace monitoring {

        // 1. 无人机实时状态数据结构（严格按照分工第10页统一展开定义，采用 ENU 坐标系）
        struct UAVStatus {
            int64_t timestamp_ms = 0;    // 时间戳 (ms)
            int32_t uav_id = 0;          // 无人机 ID

            // 位置 (ENU 坐标系，单位: m)
            double pos_east_m = 0.0;
            double pos_north_m = 0.0;
            double pos_up_m = 0.0;

            // 速度 (ENU 坐标系，单位: m/s)
            double vel_east_mps = 0.0;
            double vel_north_mps = 0.0;
            double vel_up_mps = 0.0;

            // 目标点 (ENU 坐标系，单位: m)
            double target_east_m = 0.0;
            double target_north_m = 0.0;
            double target_up_m = 0.0;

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