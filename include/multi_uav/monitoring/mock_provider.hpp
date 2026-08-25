#ifndef MULTI_UAV_MONITORING_MOCK_PROVIDER_HPP
#define MULTI_UAV_MONITORING_MOCK_PROVIDER_HPP

#include "multi_uav/monitoring/system_monitor.hpp"
#include <vector>
#include <cmath> // 补全数学函数头文件 (sin, cos)[cite: 4]

namespace multi_uav {
    namespace monitoring {

        class MockProvider {
        public:
            MockProvider() = default;

            // 生成单架无人机在指定时间步的模拟状态（圆形/螺旋轨迹）
            static UAVStatus generateUAVStatus(int32_t uav_id, int64_t timestamp_ms, double step_angle) {
                UAVStatus status;

                // 1. 设置 core::UavState 基础字段
                status.state.timestamp_ms = static_cast<core::TimestampMs>(timestamp_ms); //[cite: 1]
                status.state.uav_id = static_cast<core::UavId>(uav_id); //[cite: 1]

                double radius = 10.0 + uav_id * 5.0;
                double phase = uav_id * 0.5;

                // 三维圆形/螺旋飞行轨迹计算 (ENU)
                status.state.position.east_m = radius * std::cos(step_angle + phase); //[cite: 1]
                status.state.position.north_m = radius * std::sin(step_angle + phase); //[cite: 1]
                status.state.position.up_m = 5.0 + uav_id * 2.0 + std::sin(step_angle); //[cite: 1]

                // 速度模拟 (ENU)
                status.state.velocity.east_mps = -radius * std::sin(step_angle + phase); //[cite: 1]
                status.state.velocity.north_mps = radius * std::cos(step_angle + phase); //[cite: 1]
                status.state.velocity.up_mps = std::cos(step_angle); //[cite: 1]

                // 2. 目标点模拟 (ENU)
                status.target_position.east_m = 0.0; //[cite: 1]
                status.target_position.north_m = 0.0; //[cite: 1]
                status.target_position.up_m = status.state.position.up_m; //[cite: 1]

                // 3. 监控与其他模拟指标
                status.planner = "MockPlanner";
                status.mode = 0;
                status.conflict = 0;
                status.tcpa_s = 999.0;
                status.dcpa_m = 15.0;
                status.min_separation_m = 15.0;
                status.state_age_ms = 1;
                status.drop_count = 0;
                status.compute_time_ms = 0.15;

                return status;
            }
        };

    } // namespace monitoring
} // namespace multi_uav

#endif // MULTI_UAV_MONITORING_MOCK_PROVIDER_HPP