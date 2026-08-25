// CSV 日志记录器实现
#include "multi_uav/monitoring/csv_logger.hpp"
#include <iostream>

namespace multi_uav {
    namespace monitoring {

        bool CsvLogger::init(const std::string& filename) {
            std::lock_guard<std::mutex> lock(mutex_);
            file_.open(filename, std::ios::out | std::ios::trunc);
            if (!file_.is_open()) {
                std::cerr << "[CsvLogger] Error: Failed to open file " << filename << std::endl;
                return false;
            }

            // 完整 20 个字段表头（ENU 坐标系）
            file_ << "timestamp_ms,uav_id,"
                << "pos_east_m,pos_north_m,pos_up_m,"
                << "vel_east_mps,vel_north_mps,vel_up_mps,"
                << "target_east_m,target_north_m,target_up_m,"
                << "planner,mode,conflict,"
                << "tcpa_s,dcpa_m,min_separation_m,state_age_ms,drop,compute_time_ms\n";
            file_.flush();
            return true;
        }

        void CsvLogger::logStatus(const UAVStatus& status) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!file_.is_open()) return;

            file_ << status.timestamp_ms << ","
                << status.uav_id << ","
                << status.pos_east_m << "," << status.pos_north_m << "," << status.pos_up_m << ","
                << status.vel_east_mps << "," << status.vel_north_mps << "," << status.vel_up_mps << ","
                << status.target_east_m << "," << status.target_north_m << "," << status.target_up_m << ","
                << status.planner << "," << static_cast<int>(status.mode) << "," << static_cast<int>(status.conflict) << ","
                << status.tcpa_s << "," << status.dcpa_m << "," << status.min_separation_m << ","
                << status.state_age_ms << "," << status.drop_count << "," << status.compute_time_ms << "\n";
        }

        void CsvLogger::close() {
            std::lock_guard<std::mutex> lock(mutex_);
            if (file_.is_open()) {
                file_.close();
            }
        }

        CsvLogger::~CsvLogger() {
            close();
        }

    } // namespace monitoring
} // namespace multi_uav