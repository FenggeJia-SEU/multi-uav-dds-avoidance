#pragma once

#include <cstddef>
#include <vector>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace communication
	{
		class ICommunication;
	}

	namespace detection
	{
		class UavStateCache;
	}

	namespace monitoring
	{
		class SystemStatusDataCollector;
	}

	namespace application
	{

		/**
		 * @brief 一轮 UAV_STATE 摄取的分类统计结果。
		 */
		struct UavStateIngestionReport
		{
			// 本轮从通信层取出或由调用方传入的状态总数。
			std::size_t received_count = 0;

			// 首次写入检测缓存的无人机状态数量。
			std::size_t inserted_count = 0;

			// 以更新的时间戳替换检测缓存旧值的状态数量。
			std::size_t updated_count = 0;

			// 因时间戳相同而被检测缓存拒绝的状态数量。
			std::size_t duplicate_count = 0;

			// 因时间戳更早而被检测缓存拒绝的状态数量。
			std::size_t out_of_order_count = 0;

			// 因 UAV ID、NaN 或无穷运动学字段而被拒绝的状态数量。
			std::size_t invalid_count = 0;

			// 检测缓存接受但监控采集器拒绝的内部状态不一致数量。
			std::size_t monitoring_mismatch_count = 0;
		};

		/**
		 * @brief 将一批通信状态同时写入检测缓存和监控采集器。
		 *
		 * step() 每轮只调用一次 ICommunication::takeReceivedStates()，
		 * 防止检测和监控分别取数而争抢同一批消息。UavStateCache 是状态是否
		 * 可用于检测的判断基准；重复、乱序和非法状态只向监控累计一次丢弃数。
		 *
		 * communication、state_cache 和 monitoring_collector 均为非拥有引用，
		 * 其生命周期必须长于本服务。
		 */
		class UavStateIngestionService
		{
		public:
			UavStateIngestionService(
				communication::ICommunication& communication,
				detection::UavStateCache& state_cache,
				monitoring::SystemStatusDataCollector&
					monitoring_collector);

			/**
			 * @brief 从通信层取出一批未处理状态并完成双路写入。
			 */
			UavStateIngestionReport step();

			/**
			 * @brief 摄取调用方已经取得的一批状态。
			 *
			 * 该接口用于纯逻辑测试，也允许未来将本机平台状态与通信状态复用
			 * 同一套过滤、缓存和监控统计规则。
			 */
			UavStateIngestionReport ingestBatch(
				const std::vector<core::UavState>& states);

		private:
			communication::ICommunication& communication_;
			detection::UavStateCache& state_cache_;
			monitoring::SystemStatusDataCollector&
				monitoring_collector_;
		};

	} // namespace application
} // namespace multi_uav
