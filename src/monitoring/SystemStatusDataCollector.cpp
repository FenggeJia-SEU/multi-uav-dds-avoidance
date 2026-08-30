#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

#include <cmath>
#include <limits>

namespace multi_uav
{
	namespace monitoring
	{
		namespace
		{
			bool hasFiniteKinematics(const core::UavState& state)
			{
				return
					std::isfinite(state.position.east_m) &&
					std::isfinite(state.position.north_m) &&
					std::isfinite(state.position.up_m) &&
					std::isfinite(state.velocity.east_mps) &&
					std::isfinite(state.velocity.north_mps) &&
					std::isfinite(state.velocity.up_mps);
			}

			void addSaturated(
				std::uint64_t count,
				std::uint64_t& target)
			{
				const std::uint64_t maximum =
					std::numeric_limits<std::uint64_t>::max();

				if (count > maximum - target)
				{
					target = maximum;
					return;
				}

				target += count;
			}
		}

		SystemStatusDataCollector::SystemStatusDataCollector()
			: experiment_running_(false),
			  communication_healthy_(false),
			  dropped_state_count_(0),
			  max_compute_time_ms_(0.0)
		{
		}

		StateObservationResult SystemStatusDataCollector::recordState(
			const core::UavState& state)
		{
			std::lock_guard<std::mutex> lock(mutex_);

			if (state.uav_id == 0 || !hasFiniteKinematics(state))
			{
				addSaturated(1, dropped_state_count_);
				return StateObservationResult::Invalid;
			}

			auto existing = latest_states_.find(state.uav_id);

			if (existing != latest_states_.end())
			{
				if (state.timestamp_ms == existing->second.timestamp_ms)
				{
					addSaturated(1, dropped_state_count_);
					return StateObservationResult::Duplicate;
				}

				if (state.timestamp_ms < existing->second.timestamp_ms)
				{
					addSaturated(1, dropped_state_count_);
					return StateObservationResult::OutOfOrder;
				}
			}

			latest_states_[state.uav_id] = state;
			return StateObservationResult::Accepted;
		}

		void SystemStatusDataCollector::recordDroppedStates(
			std::uint64_t count)
		{
			std::lock_guard<std::mutex> lock(mutex_);
			addSaturated(count, dropped_state_count_);
		}

		bool SystemStatusDataCollector::recordComputeTime(
			double compute_time_ms)
		{
			if (!std::isfinite(compute_time_ms) ||
				compute_time_ms < 0.0)
			{
				return false;
			}

			std::lock_guard<std::mutex> lock(mutex_);

			if (compute_time_ms > max_compute_time_ms_)
			{
				max_compute_time_ms_ = compute_time_ms;
			}

			return true;
		}

		void SystemStatusDataCollector::setExperimentRunning(
			bool running)
		{
			std::lock_guard<std::mutex> lock(mutex_);
			experiment_running_ = running;
		}

		void SystemStatusDataCollector::setCommunicationHealthy(
			bool healthy)
		{
			std::lock_guard<std::mutex> lock(mutex_);
			communication_healthy_ = healthy;
		}

		SystemStatusMonitoringInput
			SystemStatusDataCollector::readLatest()
		{
			std::lock_guard<std::mutex> lock(mutex_);

			SystemStatusMonitoringInput input;
			input.experiment_running = experiment_running_;
			input.communication_healthy = communication_healthy_;
			input.dropped_state_count = dropped_state_count_;
			input.max_compute_time_ms = max_compute_time_ms_;

			input.latest_uav_states.reserve(latest_states_.size());

			for (const auto& entry : latest_states_)
			{
				input.latest_uav_states.push_back(entry.second);
			}

			// 计算耗时采用发布窗口最大值，因此读取后开启新的统计窗口。
			max_compute_time_ms_ = 0.0;

			return input;
		}

		void SystemStatusDataCollector::reset()
		{
			std::lock_guard<std::mutex> lock(mutex_);

			experiment_running_ = false;
			communication_healthy_ = false;
			latest_states_.clear();
			dropped_state_count_ = 0;
			max_compute_time_ms_ = 0.0;
		}

	} // namespace monitoring
} // namespace multi_uav
