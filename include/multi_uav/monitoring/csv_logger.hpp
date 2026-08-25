#ifndef CSV_LOGGER_HPP
#define CSV_LOGGER_HPP
//CSV 日志记录器头文件
#include "multi_uav/monitoring/system_monitor.hpp"
#include <fstream>
#include <string>
#include <mutex>

namespace multi_uav {
    namespace monitoring {

        class CsvLogger {
        public:
            CsvLogger() = default;
            ~CsvLogger();

            // 初始化 CSV 文件并写入表头
            bool init(const std::string& filename);

            // 写入单条无人机状态数据
            void logStatus(const UAVStatus& status);

            // 关闭文件流
            void close();

        private:
            std::ofstream file_;
            std::mutex mutex_; // 保证多线程写入安全
        };

    } // namespace monitoring
} // namespace multi_uav

#endif // CSV_LOGGER_HPP