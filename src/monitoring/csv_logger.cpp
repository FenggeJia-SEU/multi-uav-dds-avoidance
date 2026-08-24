//CSV 日志记录器实现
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

            // 写入统一 CSV 表头
            file_ << "timestamp_ms,uav_id,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,flight_state,min_distance\n";
            file_.flush();
            return true;
        }

        void CsvLogger::logStatus(const UAVStatus& status) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!file_.is_open()) return;

            file_ << status.timestamp_ms << ","
                << status.uav_id << ","
                << status.pos_x << ","
                << status.pos_y << ","
                << status.pos_z << ","
                << status.vel_x << ","
                << status.vel_y << ","
                << status.vel_z << ","
                << static_cast<int>(status.flight_state) << ","
                << status.min_distance << "\n";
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