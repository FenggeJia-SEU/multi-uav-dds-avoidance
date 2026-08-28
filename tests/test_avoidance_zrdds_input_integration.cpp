#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"

namespace
{
	namespace avoidance = multi_uav::avoidance;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;

	const core::UavId kSelfId = 41001;
	const core::UavId kFreshPeerId = 41002;
	const core::UavId kStalePeerId = 41003;
	const core::TimestampMs kEvaluationTimeMs = 10000;

	bool check(bool condition, const char* message)
	{
		if (!condition)
		{
			std::cerr << "[FAIL] " << message << std::endl;
			return false;
		}

		return true;
	}

	bool nearlyEqual(
		double actual,
		double expected,
		double tolerance = 1.0e-9)
	{
		return std::abs(actual - expected) <= tolerance;
	}

	core::Velocity3D makeVelocity(
		double east,
		double north,
		double up)
	{
		core::Velocity3D velocity;
		velocity.east_mps = east;
		velocity.north_mps = north;
		velocity.up_mps = up;
		return velocity;
	}

	core::UavState makeState(
		core::UavId id,
		core::TimestampMs timestamp_ms,
		double east,
		double north,
		double up,
		double east_velocity,
		double north_velocity,
		double up_velocity)
	{
		core::UavState state;
		state.uav_id = id;
		state.timestamp_ms = timestamp_ms;
		state.position.east_m = east;
		state.position.north_m = north;
		state.position.up_m = up;
		state.velocity = makeVelocity(
			east_velocity, north_velocity, up_velocity);
		return state;
	}

	bool sameState(
		const core::UavState& lhs,
		const core::UavState& rhs)
	{
		return lhs.uav_id == rhs.uav_id &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.position.east_m == rhs.position.east_m &&
			lhs.position.north_m == rhs.position.north_m &&
			lhs.position.up_m == rhs.position.up_m &&
			lhs.velocity.east_mps == rhs.velocity.east_mps &&
			lhs.velocity.north_mps == rhs.velocity.north_mps &&
			lhs.velocity.up_mps == rhs.velocity.up_mps;
	}

	bool waitForReceivedState(
		communication::ZrddsCommunication& sender,
		communication::ZrddsCommunication& receiver,
		const core::UavState& published,
		core::UavState& received_state)
	{
		const int max_attempts = 50;

		for (int attempt = 0; attempt < max_attempts; ++attempt)
		{
			if (!sender.publishState(published))
			{
				std::cerr << "[FAIL] publishState failed for UAV "
					<< published.uav_id << std::endl;
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			const std::vector<core::UavState> states =
				receiver.takeReceivedStates();

			for (const core::UavState& state : states)
			{
				if (sameState(state, published))
				{
					received_state = state;
					return true;
				}
			}
		}

		std::cerr << "[FAIL] timed out waiting for UAV "
			<< published.uav_id << std::endl;
		return false;
	}

	const detection::PeerConflictEvaluation* findEvaluation(
		const detection::ConflictDetectionReport& report,
		core::UavId peer_id)
	{
		for (const detection::PeerConflictEvaluation& evaluation :
			report.peer_evaluations)
		{
			if (evaluation.aligned_peer_state.uav_id == peer_id)
			{
				return &evaluation;
			}
		}

		return nullptr;
	}

	bool containsId(
		const std::vector<core::UavId>& ids,
		core::UavId expected)
	{
		return std::find(ids.begin(), ids.end(), expected) != ids.end();
	}

	class RecordingPlanner final : public avoidance::IAvoidancePlanner
	{
	public:
		core::AvoidanceCommand plan(
			const avoidance::AvoidancePlanningContext& context) override
		{
			++call_count;
			last_context = context;

			core::AvoidanceCommand command;
			command.uav_id = context.self_state.uav_id;
			command.timestamp_ms = context.now_ms;
			command.active = !context.neighbors.empty();
			command.desired_velocity = context.preferred_velocity;
			return command;
		}

		const char* name() const override
		{
			return "Recording";
		}

		int call_count = 0;
		avoidance::AvoidancePlanningContext last_context;
	};

} // namespace

int main()
{
	bool ok = true;
	communication::ZrddsCommunication receiver;
	communication::ZrddsCommunication fresh_sender;
	communication::ZrddsCommunication stale_sender;

	if (!receiver.start(kSelfId))
	{
		return check(false, "receiver failed to start") ?
			EXIT_SUCCESS : EXIT_FAILURE;
	}

	if (!fresh_sender.start(kFreshPeerId))
	{
		receiver.stop();
		return check(false, "fresh peer sender failed to start") ?
			EXIT_SUCCESS : EXIT_FAILURE;
	}

	// Match the existing ZRDDS integration test's discovery warm-up. Actual
	// delivery below still uses bounded polling and exits as soon as it succeeds.
	std::this_thread::sleep_for(std::chrono::milliseconds(500));

	const core::UavState self_state = makeState(
		kSelfId, 9500, 0.0, 0.0, 20.0, 2.0, 0.0, 0.0);
	const core::UavState published_fresh_peer = makeState(
		kFreshPeerId, 9250, 20.0, 1.0, 20.0, -1.0, 0.5, 0.0);
	core::UavState received_fresh_peer;

	const bool fresh_received = waitForReceivedState(
		fresh_sender,
		receiver,
		published_fresh_peer,
		received_fresh_peer);

	ok = check(fresh_received,
		"receiver obtains fresh peer through real DDS") && ok;
	ok = check(fresh_received &&
		sameState(received_fresh_peer, published_fresh_peer),
		"DDS receive preserves every core UavState field") && ok;

	detection::UavStateCacheConfig cache_config;
	cache_config.max_state_age_ms = 1000;
	detection::UavStateCache state_cache(cache_config);

	ok = check(
		state_cache.update(self_state) ==
			detection::StateUpdateStatus::Inserted,
		"local self state enters cache") && ok;

	if (fresh_received)
	{
		// This is the exact object returned by takeReceivedStates(); no peer
		// state is reconstructed by the test before crossing into the cache.
		ok = check(
			state_cache.update(received_fresh_peer) ==
				detection::StateUpdateStatus::Inserted,
			"DDS-received peer state enters cache") && ok;
	}

	detection::ConflictDetectionService detection_service;
	const detection::ConflictDetectionReport report =
		detection_service.detectAll(
			state_cache, kSelfId, kEvaluationTimeMs);

	ok = check(report.has_aligned_self_state &&
		report.self_state_status == detection::StateReadStatus::Fresh,
		"detection produces an aligned fresh self state") && ok;
	ok = check(report.aligned_self_state.uav_id == kSelfId &&
		report.aligned_self_state.timestamp_ms == kEvaluationTimeMs,
		"aligned self state comes from local cache state") && ok;

	const detection::PeerConflictEvaluation* fresh_evaluation =
		findEvaluation(report, kFreshPeerId);
	ok = check(fresh_evaluation != nullptr,
		"DDS peer appears in one bound detection evaluation") && ok;

	if (fresh_evaluation != nullptr)
	{
		ok = check(
			fresh_evaluation->peer_source_timestamp_ms ==
				published_fresh_peer.timestamp_ms,
			"peer source timestamp is the real DDS message timestamp") && ok;
		ok = check(
			fresh_evaluation->aligned_peer_state.uav_id == kFreshPeerId &&
			fresh_evaluation->aligned_peer_state.timestamp_ms ==
				kEvaluationTimeMs &&
			nearlyEqual(
				fresh_evaluation->aligned_peer_state.position.east_m,
				19.25) &&
			nearlyEqual(
				fresh_evaluation->aligned_peer_state.position.north_m,
				1.375),
			"detection aligns the DDS peer to evaluation time") && ok;
		ok = check(
			fresh_evaluation->conflict_result.self_id == kSelfId &&
			fresh_evaluation->conflict_result.peer_id == kFreshPeerId,
			"ConflictResult remains atomically bound to the DDS peer") && ok;
	}

	RecordingPlanner planner;
	avoidance::AvoidanceService avoidance_service(planner);
	const core::Velocity3D preferred_velocity =
		makeVelocity(3.0, -0.5, 0.25);
	core::AvoidanceCommand command;
	const avoidance::AvoidanceServicePlanStatus plan_status =
		avoidance_service.tryPlan(
			report, preferred_velocity, command);

	ok = check(
		plan_status == avoidance::AvoidanceServicePlanStatus::Success &&
		planner.call_count == 1,
		"AvoidanceService invokes planner for the detection report") && ok;
	ok = check(command.uav_id == kSelfId && command.uav_id != 0 &&
		command.timestamp_ms == kEvaluationTimeMs,
		"complete inbound path produces a valid local command") && ok;
	ok = check(planner.last_context.self_state.uav_id == kSelfId &&
		planner.last_context.self_state.timestamp_ms == kEvaluationTimeMs,
		"planner self state is report.aligned_self_state") && ok;
	ok = check(planner.last_context.neighbors.size() == 1 &&
		planner.last_context.neighbors[0].state.uav_id == kFreshPeerId &&
		planner.last_context.neighbors[0].conflict.peer_id == kFreshPeerId,
		"planner neighbor is the bound DDS peer evaluation") && ok;
	ok = check(planner.last_context.neighbors.size() == 1 &&
		planner.last_context.neighbors[0].communication.available &&
		nearlyEqual(
			planner.last_context.neighbors[0].communication.state_age_s,
			0.75),
		"state age uses evaluation time minus DDS source timestamp") && ok;

	if (!stale_sender.start(kStalePeerId))
	{
		ok = check(false, "stale peer sender failed to start") && ok;
	}
	else
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(500));
		const core::UavState published_stale_peer = makeState(
			kStalePeerId, 8000, -30.0, 2.0, 20.0, 1.0, 0.0, 0.0);
		core::UavState received_stale_peer;
		const bool stale_received = waitForReceivedState(
			stale_sender,
			receiver,
			published_stale_peer,
			received_stale_peer);

		ok = check(stale_received,
			"receiver obtains stale-timestamp peer through real DDS") && ok;
		if (stale_received)
		{
			ok = check(
				state_cache.update(received_stale_peer) ==
					detection::StateUpdateStatus::Inserted,
				"DDS-received stale peer enters cache") && ok;
		}

		const detection::ConflictDetectionReport stale_report =
			detection_service.detectAll(
				state_cache, kSelfId, kEvaluationTimeMs);
		ok = check(containsId(stale_report.stale_peer_ids, kStalePeerId),
			"stale DDS peer is reported by ID") && ok;
		ok = check(findEvaluation(stale_report, kStalePeerId) == nullptr,
			"stale DDS peer is excluded from peer evaluations") && ok;

		core::AvoidanceCommand stale_command;
		const avoidance::AvoidanceServicePlanStatus stale_plan_status =
			avoidance_service.tryPlan(
				stale_report, preferred_velocity, stale_command);
		ok = check(
			stale_plan_status ==
				avoidance::AvoidanceServicePlanStatus::Success &&
			planner.call_count == 2,
			"report containing stale ID still plans from valid evaluations") && ok;
		ok = check(planner.last_context.neighbors.size() == 1 &&
			planner.last_context.neighbors[0].state.uav_id == kFreshPeerId,
			"AvoidanceService does not recover stale peers from cache") && ok;
	}

	// Reuse the exact DDS-received peer in a cache without local self state.
	// tryPlan must reject the resulting report without invoking the planner.
	if (fresh_received)
	{
		detection::UavStateCache peer_only_cache(cache_config);
		peer_only_cache.update(received_fresh_peer);
		const detection::ConflictDetectionReport invalid_self_report =
			detection_service.detectAll(
				peer_only_cache, kSelfId, kEvaluationTimeMs);
		const int calls_before_invalid_report = planner.call_count;
		core::AvoidanceCommand unchanged_command;
		unchanged_command.uav_id = 99999;

		const avoidance::AvoidanceServicePlanStatus invalid_status =
			avoidance_service.tryPlan(
				invalid_self_report,
				preferred_velocity,
				unchanged_command);

		ok = check(!invalid_self_report.has_aligned_self_state &&
			invalid_status ==
				avoidance::AvoidanceServicePlanStatus::MissingAlignedSelfState,
			"missing local self state returns explicit planning failure") && ok;
		ok = check(planner.call_count == calls_before_invalid_report &&
			unchanged_command.uav_id == 99999,
			"invalid self report neither invokes planner nor creates UAV 0 command") && ok;
	}

	// 同一进程包含多个 Participant 时，先关闭主要接收节点，
	// 避免 ZRDDS 2.5.0 在远端 Writer 删除后销毁匹配 Reader 时异常。
	receiver.stop();
	fresh_sender.stop();
	stale_sender.stop();

	if (!ok)
	{
		return EXIT_FAILURE;
	}

	std::cout
		<< "[PASS] real ZRDDS UAV_STATE to detection and avoidance integration"
		<< std::endl;
	return EXIT_SUCCESS;
}
