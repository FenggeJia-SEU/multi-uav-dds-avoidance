#include "multi_uav/monitoring/SystemStatusMonitoringApplication.hpp"

#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace multi_uav
{
	namespace monitoring
	{
		namespace
		{
			bool isPublishDue(
				bool has_publish_attempt,
				core::TimestampMs last_publish_attempt_ms,
				core::TimestampMs now_ms,
				core::TimestampMs publish_period_ms)
			{
				if (!has_publish_attempt ||
					now_ms < last_publish_attempt_ms)
				{
					return true;
				}

				return
					now_ms - last_publish_attempt_ms >=
					publish_period_ms;
			}
		}

		SystemStatusMonitoringApplication::
			SystemStatusMonitoringApplication(
				const SystemStatusMonitoringConfig& config,
				ISystemStatusDataSource& source,
				ISystemStatusSink& sink)
			: config_(config),
			  source_(source),
			  sink_(sink),
			  has_publish_attempt_(false),
			  last_publish_attempt_ms_(0),
			  next_sequence_number_(1)
		{
			// 构造阶段拒绝无法生成合法 SYSTEM_STATUS 或无法正确调度的配置。
			if (config_.reporter_id == 0)
			{
				throw std::invalid_argument(
					"system status reporter_id must be non-zero");
			}

			if (config_.publish_period_ms == 0)
			{
				throw std::invalid_argument(
					"system status publish period must be positive");
			}

			if (config_.stale_after_ms == 0)
			{
				throw std::invalid_argument(
					"system status stale threshold must be positive");
			}

			if (!std::isfinite(config_.compute_time_budget_ms) ||
				config_.compute_time_budget_ms < 0.0)
			{
				throw std::invalid_argument(
					"system status compute budget must be finite and non-negative");
			}

			if (config_.critical_stale_uav_count == 0)
			{
				throw std::invalid_argument(
					"critical stale UAV count must be positive");
			}
		}

		SystemStatusMonitoringStepResult
			SystemStatusMonitoringApplication::step(
				core::TimestampMs now_ms)
		{
			// 未到发布周期时不读取 Source，避免无意义地消费监控快照。
			if (!isPublishDue(
				has_publish_attempt_,
				last_publish_attempt_ms_,
				now_ms,
				config_.publish_period_ms))
			{
				return SystemStatusMonitoringStepResult::NotDue;
			}

			if (next_sequence_number_ ==
				std::numeric_limits<std::uint64_t>::max())
			{
				throw std::overflow_error(
					"system status sequence number exhausted");
			}

			has_publish_attempt_ = true;
			last_publish_attempt_ms_ = now_ms;

			const SystemStatusMonitoringInput input =
				source_.readLatest();

			const std::uint64_t sequence_number =
				next_sequence_number_++;

			const core::SystemStatus status = buildStatus(
				input, now_ms, sequence_number);

			return sink_.publish(status)
				? SystemStatusMonitoringStepResult::Published
				: SystemStatusMonitoringStepResult::PublishFailed;
		}

		core::SystemStatus
			SystemStatusMonitoringApplication::buildStatus(
				const SystemStatusMonitoringInput& input,
				core::TimestampMs now_ms,
				std::uint64_t sequence_number) const
		{
			core::SystemStatus status;

			status.reporter_id = config_.reporter_id;
			status.sequence_number = sequence_number;
			status.timestamp_ms = now_ms;
			status.experiment_running = input.experiment_running;
			status.communication_healthy =
				input.communication_healthy;
			status.dropped_state_count =
				input.dropped_state_count;

			bool input_valid =
				std::isfinite(input.max_compute_time_ms) &&
				input.max_compute_time_ms >= 0.0;

			status.max_compute_time_ms = input_valid
				? input.max_compute_time_ms
				: 0.0;

			// 防御性去重：每个非零 UAV ID 只保留时间戳最新的一条状态。
			std::map<core::UavId, core::TimestampMs> latest_timestamps;

			for (const core::UavState& state : input.latest_uav_states)
			{
				if (state.uav_id == 0)
				{
					input_valid = false;
					continue;
				}

				auto existing = latest_timestamps.find(state.uav_id);

				if (existing == latest_timestamps.end() ||
					state.timestamp_ms > existing->second)
				{
					latest_timestamps[state.uav_id] =
						state.timestamp_ms;
				}
			}

			for (const auto& entry : latest_timestamps)
			{
				const core::TimestampMs timestamp_ms = entry.second;

				if (timestamp_ms > now_ms)
				{
					// 检测链路不能使用未来时间戳，因此将其作为过期状态处理。
					++status.stale_uav_count;
					input_valid = false;
					continue;
				}

				const core::TimestampMs state_age_ms =
					now_ms - timestamp_ms;

				if (state_age_ms > status.max_state_age_ms)
				{
					status.max_state_age_ms = state_age_ms;
				}

				if (state_age_ms > config_.stale_after_ms)
				{
					++status.stale_uav_count;
				}
				else
				{
					++status.active_uav_count;
				}
			}

			const std::uint32_t observed_uav_count =
				status.active_uav_count + status.stale_uav_count;

			// 健康等级按照 UNKNOWN、CRITICAL、DEGRADED、HEALTHY 的优先级判定。
			if (!input.experiment_running)
			{
				status.health_level =
					core::SystemHealthLevel::UNKNOWN;
			}
			else if (!input.communication_healthy ||
				!input_valid ||
				observed_uav_count == 0 ||
				(status.stale_uav_count > 0 &&
					status.active_uav_count == 0) ||
				status.stale_uav_count >=
					config_.critical_stale_uav_count)
			{
				status.health_level =
					core::SystemHealthLevel::CRITICAL;
			}
			else if (status.stale_uav_count > 0 ||
				status.max_compute_time_ms >
					config_.compute_time_budget_ms)
			{
				status.health_level =
					core::SystemHealthLevel::DEGRADED;
			}
			else
			{
				status.health_level =
					core::SystemHealthLevel::HEALTHY;
			}

			return status;
		}

	} // namespace monitoring
} // namespace multi_uav
