#ifndef MULTI_UAV_MONITORING_MOCK_PROVIDER_HPP
#define MULTI_UAV_MONITORING_MOCK_PROVIDER_HPP

#include "multi_uav/monitoring/system_monitor.hpp"
#include <vector>

namespace multi_uav {
    namespace monitoring {

        class MockProvider {
        public:
            MockProvider() = default;

            // 生成单架无人机在指定时间步的模拟状态（圆形/螺旋轨迹）
            static UAVStatus generateUAVStatus(int32_t uav_id, int64_t timestamp_ms, double step_angle) {
                UAVStatus status;
                status.timestamp_ms = timestamp_ms;
                status.uav_id = uav_id;

                // 给不同无人机设置不同的半径和初始相位，避免轨迹重合
                double radius = 10.0 + uav_id * 5.0;
                double phase = uav_id * 0.5;

                // 三维圆形/螺旋飞行轨迹计算
                status.pos_x = radius * cos(step_angle + phase);
                status.pos_y = radius * sin(step_angle + phase);
                status.pos_z = 5.0 + uav_id * 2.0 + sin(step_angle); // 高度小幅起伏

                // 简化的速度模拟
                status.vel_x = -radius * sin(step_angle + phase);
                status.vel_y = radius * cos(step_angle + phase);
                status.vel_z = cos(step_angle);

                status.flight_state = 0; // 正常飞行状态
                status.min_distance = 15.0; // 模拟安全的最小邻机距离

                return status;
            }
        };

    } // namespace monitoring
} // namespace multi_uav

#endif // MULTI_UAV_MONITORING_MOCK_PROVIDER_HPP