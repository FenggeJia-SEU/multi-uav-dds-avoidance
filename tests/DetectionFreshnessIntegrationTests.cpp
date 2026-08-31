#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

#include <cmath>
#include <iostream>
#include <string>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace avoidance = multi_uav::avoidance;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;
	namespace monitoring = multi_uav::monitoring;

	bool check(bool condition, const std::string& message)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << message << std::endl;
			return false;
		}
		return true;
	}

	core::Velocity3D velocity(double east_mps)
	{
		core::Velocity3D result;
		result.east_mps = east_mps;
		return result;
	}

	core::UavState state(
		core::UavId uav_id,
		core::TimestampMs timestamp_ms,
		double east_m,
		double north_m,
		const core::Velocity3D& state_velocity)
	{
		core::UavState result;
		result.uav_id = uav_id;
		result.timestamp_ms = timestamp_ms;
		result.position.east_m = east_m;
		result.position.north_m = north_m;
		result.position.up_m = 100.0;
		result.velocity = state_velocity;
		return result;
	}

	bool sameVelocity(
		const core::Velocity3D& lhs,
		const core::Velocity3D& rhs)
	{
		const double epsilon = 1.0e-9;
		return std::fabs(lhs.east_mps - rhs.east_mps) < epsilon &&
			std::fabs(lhs.north_mps - rhs.north_mps) < epsilon &&
			std::fabs(lhs.up_mps - rhs.up_mps) < epsilon;
	}

	bool nearlyEqual(double lhs, double rhs)
	{
		return std::fabs(lhs - rhs) < 1.0e-9;
	}

	avoidance::DelayAwareOrcaConfig makePlannerConfig()
	{
		avoidance::DelayAwareOrcaConfig config;
		config.base_safety_radius_m = 2.0;
		config.time_horizon_s = 5.0;
		config.collision_time_step_s = 0.2;
		config.max_speed_mps = 4.0;
		config.k_velocity_s = 0.0;
		config.k_state_age_mps = 6.0;
		config.max_age_margin_m = 6.0;
		config.k_loss_m = 0.0;
		config.minimum_effective_radius_m = 1.0;
		config.maximum_effective_radius_m = 10.0;
		return config;
	}

	const detection::PeerConflictEvaluation* findPeer(
		const detection::ConflictDetectionReport& report,
		core::UavId peer_uav_id)
	{
		for (std::size_t index = 0;
			index < report.peer_evaluations.size();
			++index)
		{
			if (report.peer_evaluations[index].aligned_peer_state.uav_id ==
				peer_uav_id)
			{
				return &report.peer_evaluations[index];
			}
		}
		return nullptr;
	}

	detection::ConflictDetectionReport makeFreshComparisonReport(
		core::TimestampMs now_ms)
	{
		detection::UavStateCacheConfig cache_config;
		cache_config.max_state_age_ms = 1000;
		detection::UavStateCache cache(cache_config);

		cache.update(state(1, now_ms, 0.0, 0.0, velocity(2.0)));
		cache.update(state(2, now_ms, 22.0, 0.0, velocity(-2.0)));
		cache.update(state(3, now_ms, 0.0, 100.0, velocity(0.0)));

		detection::ConflictDetectionService service;
		return service.detectAll(cache, 1, now_ms);
	}

	bool testThreeUavFreshnessLifecycle()
	{
		const core::TimestampMs evaluation_time_ms = 11000;

		detection::UavStateCacheConfig cache_config;
		cache_config.max_state_age_ms = 1000;
		detection::UavStateCache cache(cache_config);
		monitoring::SystemStatusDataCollector collector;
		communication::MockCommunication unused_source;
		application::UavStateIngestionService ingestion(
			unused_source,
			cache,
			collector);

		// 同一批次接收三架无人机状态：2 号状态恰好位于最大允许年龄边界。
		std::vector<core::UavState> initial_states;
		initial_states.push_back(
			state(1, evaluation_time_ms, 0.0, 0.0, velocity(2.0)));
		initial_states.push_back(
			state(2, 10000, 24.0, 0.0, velocity(-2.0)));
		initial_states.push_back(
			state(3, evaluation_time_ms, 0.0, 100.0, velocity(0.0)));

		const application::UavStateIngestionReport initial_report =
			ingestion.ingestBatch(initial_states);
		if (!check(initial_report.received_count == 3,
				"initial batch should receive three states") ||
			!check(initial_report.inserted_count == 3,
				"initial batch should insert three states"))
		{
			return false;
		}

		// 重复和乱序状态各统计一次，且不得覆盖缓存中的有效状态。
		std::vector<core::UavState> rejected_states;
		rejected_states.push_back(
			state(2, 10000, 999.0, 0.0, velocity(-2.0)));
		rejected_states.push_back(
			state(3, 10999, 999.0, 0.0, velocity(0.0)));
		const application::UavStateIngestionReport rejected_report =
			ingestion.ingestBatch(rejected_states);
		const monitoring::SystemStatusMonitoringInput monitoring_snapshot =
			collector.readLatest();
		if (!check(rejected_report.duplicate_count == 1,
				"duplicate state should be counted once") ||
			!check(rejected_report.out_of_order_count == 1,
				"out-of-order state should be counted once") ||
			!check(monitoring_snapshot.dropped_state_count == 2,
				"collector should aggregate both rejected states"))
		{
			return false;
		}

		detection::ConflictDetectionService detection_service;
		const detection::ConflictDetectionReport aged_report =
			detection_service.detectAll(cache, 1, evaluation_time_ms);
		const detection::ConflictDetectionReport fresh_report =
			makeFreshComparisonReport(evaluation_time_ms);
		const detection::PeerConflictEvaluation* aged_peer =
			findPeer(aged_report, 2);
		const detection::PeerConflictEvaluation* fresh_peer =
			findPeer(fresh_report, 2);

		if (!check(aged_report.has_aligned_self_state,
				"fresh self state should participate in detection") ||
			!check(aged_report.peer_evaluations.size() == 2,
				"both fresh peers should participate") ||
			!check(aged_peer != nullptr && fresh_peer != nullptr,
				"conflicting peer should be present") ||
			!check(aged_peer->conflict_result.conflict &&
				fresh_peer->conflict_result.conflict,
				"both reports should detect the same encounter") ||
			!check(nearlyEqual(
				aged_peer->aligned_peer_state.position.east_m,
				fresh_peer->aligned_peer_state.position.east_m),
				"time alignment should project both states to the same position") ||
			!check(evaluation_time_ms - aged_peer->peer_source_timestamp_ms == 1000,
				"boundary state age should be preserved") ||
			!check(evaluation_time_ms - fresh_peer->peer_source_timestamp_ms == 0,
				"fresh comparison state should have zero age"))
		{
			return false;
		}

		avoidance::DelayAwareOrcaPlanner planner(makePlannerConfig());
		avoidance::AvoidanceService avoidance_service(planner);
		const core::Velocity3D preferred_velocity = velocity(2.0);
		const core::AvoidanceCommand fresh_command =
			avoidance_service.plan(fresh_report, preferred_velocity);
		const core::AvoidanceCommand aged_command =
			avoidance_service.plan(aged_report, preferred_velocity);

		avoidance::CommunicationQuality fresh_quality;
		fresh_quality.available = true;
		avoidance::CommunicationQuality aged_quality = fresh_quality;
		aged_quality.state_age_s = 1.0;
		const double fresh_radius =
			planner.effectiveSafetyRadius(4.0, fresh_quality);
		const double aged_radius =
			planner.effectiveSafetyRadius(4.0, aged_quality);
		if (!check(aged_radius > fresh_radius,
				"StateAge should enlarge the delay-aware safety radius") ||
			!check(!fresh_command.active,
				"zero-age encounter should not require a command") ||
			!check(aged_command.active,
				"boundary-age encounter should activate avoidance") ||
			!check(!sameVelocity(
				fresh_command.desired_velocity,
				aged_command.desired_velocity),
				"StateAge should change the delay-aware planning result"))
		{
			return false;
		}

		// 超过阈值 1 ms 后，2 号状态必须退出检测和风险规划。
		const core::TimestampMs stale_time_ms = evaluation_time_ms + 1;
		std::vector<core::UavState> refreshed_non_conflicting_states;
		refreshed_non_conflicting_states.push_back(
			state(1, stale_time_ms, 0.002, 0.0, velocity(2.0)));
		refreshed_non_conflicting_states.push_back(
			state(3, stale_time_ms, 0.0, 100.0, velocity(0.0)));
		ingestion.ingestBatch(refreshed_non_conflicting_states);

		const detection::ConflictDetectionReport stale_report =
			detection_service.detectAll(cache, 1, stale_time_ms);
		const core::AvoidanceCommand stale_command =
			avoidance_service.plan(stale_report, preferred_velocity);
		if (!check(stale_report.stale_peer_ids.size() == 1 &&
				stale_report.stale_peer_ids.front() == 2,
				"state older than the threshold by 1 ms should be stale") ||
			!check(findPeer(stale_report, 2) == nullptr,
				"stale peer must be excluded from detection") ||
			!check(stale_report.peer_evaluations.size() == 1,
				"only the remaining fresh peer should participate") ||
			!check(!stale_command.active &&
				sameVelocity(stale_command.desired_velocity, preferred_velocity),
				"stale peer must not affect the avoidance command"))
		{
			return false;
		}

		// 收到更新状态后，2 号无人机应立即恢复并重新进入冲突检测。
		std::vector<core::UavState> recovered_states;
		recovered_states.push_back(
			state(2, stale_time_ms, 22.0, 0.0, velocity(-2.0)));
		const application::UavStateIngestionReport recovery_report =
			ingestion.ingestBatch(recovered_states);
		const detection::ConflictDetectionReport recovered_report =
			detection_service.detectAll(cache, 1, stale_time_ms);
		if (!check(recovery_report.updated_count == 1,
				"newer peer state should update the cache") ||
			!check(recovered_report.stale_peer_ids.empty(),
				"recovered peer should no longer be stale") ||
			!check(findPeer(recovered_report, 2) != nullptr,
				"recovered peer should re-enter detection"))
		{
			return false;
		}

		return true;
	}
} // namespace

int main()
{
	if (!testThreeUavFreshnessLifecycle())
	{
		return 1;
	}

	std::cout << "Detection freshness integration tests passed." << std::endl;
	return 0;
}
