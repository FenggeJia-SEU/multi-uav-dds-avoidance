// CSV 日志记录器实现
#include "multi_uav/monitoring/csv_logger.hpp"
#include <iostream>

namespace multi_uav {
    namespace monitoring {

        bool CsvLogger::init(const std::string& filename) {
            std::lock_guard<std::mutex> lock(mutex_); //[cite: 6]
            file_.open(filename, std::ios::out | std::ios::trunc); //[cite: 6]
            if (!file_.is_open()) { //[cite: 6]
                std::cerr << "[CsvLogger] Error: Failed to open file " << filename << std::endl; //[cite: 6]
                return false; //[cite: 6]
            }

            // 完整 20 个字段表头（保持原有的 20 个列名不变）
            file_ << "timestamp_ms,uav_id,"
                << "pos_east_m,pos_north_m,pos_up_m,"
                << "vel_east_mps,vel_north_mps,vel_up_mps,"
                << "target_east_m,target_north_m,target_up_m,"
                << "planner,mode,conflict,"
                << "tcpa_s,dcpa_m,min_separation_m,state_age_ms,drop,compute_time_ms\n"; //[cite: 6]
            file_.flush(); //[cite: 6]
            return true; //[cite: 6]
        }

        void CsvLogger::logStatus(const UAVStatus& status) {
            std::lock_guard<std::mutex> lock(mutex_); //[cite: 6]
            if (!file_.is_open()) return; //[cite: 6]

            // 从 status.state 和 status.target_position 中提取基础字段
            file_ << status.state.timestamp_ms << "," //[cite: 1, 6]
                << status.state.uav_id << "," //[cite: 1, 6]
                << status.state.position.east_m << "," << status.state.position.north_m << "," << status.state.position.up_m << "," //[cite: 1, 6]
                << status.state.velocity.east_mps << "," << status.state.velocity.north_mps << "," << status.state.velocity.up_mps << "," //[cite: 1, 6]
                << status.target_position.east_m << "," << status.target_position.north_m << "," << status.target_position.up_m << "," //[cite: 1, 6]
                << status.planner << "," << static_cast<int>(status.mode) << "," << static_cast<int>(status.conflict) << "," //[cite: 6]
                << status.tcpa_s << "," << status.dcpa_m << "," << status.min_separation_m << "," //[cite: 6]
                << status.state_age_ms << "," << status.drop_count << "," << status.compute_time_ms << "\n"; //[cite: 6]
        }

        void CsvLogger::close() {
            std::lock_guard<std::mutex> lock(mutex_); //[cite: 6]
            if (file_.is_open()) { //[cite: 6]
                file_.close(); //[cite: 6]
            }
        }

        CsvLogger::~CsvLogger() {
            close(); //[cite: 6]
        }

    } // namespace monitoring
} // namespace multi_uav