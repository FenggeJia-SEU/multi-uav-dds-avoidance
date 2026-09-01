#include "multi_uav/simulation/ScenarioFactory.hpp"
#include "multi_uav/simulation/SimulationUavAdapter.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
	namespace core = multi_uav::core;
	namespace simulation = multi_uav::simulation;
	using simulation::ScenarioFactory;
	using simulation::ScenarioType;

	void require(bool condition, const char* message)
	{
		if (!condition)
		{
			throw std::runtime_error(message);
		}
	}

	bool near(double a, double b)
	{
		return std::abs(a - b) <= 1.0e-8;
	}

	bool sameState(const core::UavState& a, const core::UavState& b)
	{
		// 比较成员而非内存填充；相同运行环境下重复运行必须得到相同数值。
		return a.uav_id == b.uav_id && a.timestamp_ms == b.timestamp_ms &&
			a.position.east_m == b.position.east_m &&
			a.position.north_m == b.position.north_m &&
			a.position.up_m == b.position.up_m &&
			a.velocity.east_mps == b.velocity.east_mps &&
			a.velocity.north_mps == b.velocity.north_mps &&
			a.velocity.up_mps == b.velocity.up_mps;
	}

	bool samePosition(const core::Position3D& a, const core::Position3D& b)
	{
		return a.east_m == b.east_m && a.north_m == b.north_m &&
			a.up_m == b.up_m;
	}

	bool sameVelocity(const core::Velocity3D& a, const core::Velocity3D& b)
	{
		return a.east_mps == b.east_mps && a.north_mps == b.north_mps &&
			a.up_mps == b.up_mps;
	}

	bool sameRecoveryUav(
		const simulation::RecoveryScenarioUav& a,
		const simulation::RecoveryScenarioUav& b)
	{
		return sameState(a.initial_state, b.initial_state) &&
			sameVelocity(a.preferred_velocity, b.preferred_velocity) &&
			samePosition(a.goal_position, b.goal_position);
	}

	simulation::ScenarioConfig config()
	{
		simulation::ScenarioConfig result;
		result.initial_timestamp_ms = 5000;
		result.center.east_m = 10.0;
		result.center.north_m = -7.0;
		result.center.up_m = 80.0;
		result.initial_distance_m = 20.0;
		result.speed_mps = 2.0;
		result.lead_speed_mps = 1.0;
		return result;
	}

	simulation::RecoveryScenarioConfig recoveryConfig()
	{
		simulation::RecoveryScenarioConfig result;
		result.initial_timestamp_ms = 6000;
		result.center.east_m = 10.0;
		result.center.north_m = -7.0;
		result.center.up_m = 80.0;
		result.start_distance_m = 50.0;
		result.goal_distance_m = 60.0;
		result.cruise_speed_mps = 5.0;
		return result;
	}

	std::vector<core::UavId> ids(ScenarioType type)
	{
		if (type == ScenarioType::ThreeUavConvergence)
		{
			return {42, 7, 9001};
		}
		return {42, 7};
	}

	void metadataAndGeometry()
	{
		const auto settings = config();
		for (const auto type : {ScenarioType::HeadOn, ScenarioType::Crossing,
			ScenarioType::Overtaking, ScenarioType::ThreeUavConvergence})
		{
			const auto states = ScenarioFactory::create(type, ids(type), settings);
			require(states.size() == ids(type).size(), "UAV count");
			for (std::size_t i = 0; i < states.size(); ++i)
			{
				require(states[i].uav_id == ids(type)[i], "ID order must be preserved");
				require(states[i].timestamp_ms == 5000, "shared initial timestamp");
				require(near(states[i].position.up_m, 80.0), "ENU altitude");
				require(near(states[i].velocity.up_mps, 0.0), "horizontal initial velocity");
			}
			require(near(states[0].position.east_m, -10.0), "first UAV starts west");
			require(near(states[0].velocity.east_mps, 2.0), "first UAV flies east");
		}
		const auto head = ScenarioFactory::create(ScenarioType::HeadOn, {42, 7}, settings);
		require(near(head[1].position.east_m, 30.0) &&
			near(head[1].velocity.east_mps, -2.0), "head-on direction");
		const auto cross = ScenarioFactory::create(ScenarioType::Crossing, {42, 7}, settings);
		require(near(cross[1].position.north_m, -27.0) &&
			near(cross[1].velocity.north_mps, 2.0), "crossing direction");
		const auto over = ScenarioFactory::create(ScenarioType::Overtaking, {42, 7}, settings);
		require(near(over[1].position.east_m - over[0].position.east_m, 20.0) &&
			near(over[1].velocity.east_mps, 1.0), "overtaking leader and follower");
		const auto three = ScenarioFactory::create(
			ScenarioType::ThreeUavConvergence, {42, 7, 9001}, settings);
		for (const auto& state : three)
		{
			const double east = state.position.east_m - settings.center.east_m;
			const double north = state.position.north_m - settings.center.north_m;
			require(near(std::hypot(east, north), 20.0), "convergence radius");
			require(near(std::hypot(state.velocity.east_mps,
				state.velocity.north_mps), 2.0), "equal convergence speed");
			require(near(east + state.velocity.east_mps * 10.0, 0.0) &&
				near(north + state.velocity.north_mps * 10.0, 0.0), "velocity points to center");
		}
	}

	void unchangedMotionReachesEncounter()
	{
		// 这是无避障轨迹，用来验证冲突场景确实相遇，不是安全避碰测试。
		const auto settings = config();
		for (const auto type : {ScenarioType::HeadOn, ScenarioType::Crossing,
			ScenarioType::Overtaking, ScenarioType::ThreeUavConvergence})
		{
			const auto first = ScenarioFactory::create(type, ids(type), settings);
			const auto second = ScenarioFactory::create(type, ids(type), settings);
			const int steps = type == ScenarioType::Overtaking ? 200 : 100;
			const double encounter_east = type == ScenarioType::Overtaking ? 30.0 : 10.0;
			for (std::size_t i = 0; i < first.size(); ++i)
			{
				require(sameState(first[i], second[i]), "repeatable factory output");
				simulation::KinematicSimulator a(first[i], {100, 10.0});
				simulation::KinematicSimulator b(second[i], {100, 10.0});
				simulation::SimulationUavAdapter adapter_a(a);
				simulation::SimulationUavAdapter adapter_b(b);
				for (int step = 0; step < steps; ++step)
				{
					require(adapter_a.step() && adapter_b.step(), "adapter advances initial velocity");
					require(sameState(a.state(), b.state()), "repeatable complete trajectory");
				}
				require(a.state().timestamp_ms == 5000 + static_cast<core::TimestampMs>(steps) * 100,
					"only simulator advances timestamp");
				require(near(a.state().position.east_m, encounter_east) &&
					near(a.state().position.north_m, -7.0) &&
					near(a.state().position.up_m, 80.0), "expected encounter position");
			}
		}
	}

	void simulatorStillOwnsSpeedLimit()
	{
		const auto states = ScenarioFactory::create(ScenarioType::Crossing, {9, 8}, config());
		for (const auto& state : states)
		{
			simulation::KinematicSimulator simulator(state, {100, 1.0});
			simulation::SimulationUavAdapter adapter(simulator);
			require(adapter.step(), "limited step");
			require(near(std::hypot(simulator.state().velocity.east_mps,
				simulator.state().velocity.north_mps), 1.0), "simulator applies limit");
			require(near(std::hypot(simulator.state().position.east_m - state.position.east_m,
				simulator.state().position.north_m - state.position.north_m), 0.1),
				"limited displacement uses fixed dt");
		}
	}

	void recoveryScenarioGeometryAndDeterminism()
	{
		const auto defaults = ScenarioFactory::createPostAvoidanceRecovery({1, 2});
		require(defaults.uavs.size() == 2, "default recovery UAV count");
		require(near(defaults.uavs[0].initial_state.position.east_m, -50.0) &&
			near(defaults.uavs[0].goal_position.east_m, 50.0) &&
			near(defaults.uavs[0].preferred_velocity.east_mps, 5.0),
			"default west-to-east recovery route");
		require(near(defaults.uavs[1].initial_state.position.east_m, 50.0) &&
			near(defaults.uavs[1].goal_position.east_m, -50.0) &&
			near(defaults.uavs[1].preferred_velocity.east_mps, -5.0),
			"default east-to-west recovery route");

		const auto settings = recoveryConfig();
		auto first = ScenarioFactory::createPostAvoidanceRecovery(
			{42, 7}, settings);
		const auto second = ScenarioFactory::createPostAvoidanceRecovery(
			{42, 7}, settings);
		require(first.uavs.size() == 2, "offset recovery UAV count");
		for (std::size_t index = 0; index < first.uavs.size(); ++index)
		{
			require(sameRecoveryUav(first.uavs[index], second.uavs[index]),
				"repeatable recovery scenario");
			require(first.uavs[index].initial_state.uav_id ==
				(index == 0 ? 42u : 7u), "recovery ID order");
			require(first.uavs[index].initial_state.timestamp_ms == 6000,
				"recovery initial timestamp");
			require(near(first.uavs[index].initial_state.position.north_m, -7.0) &&
				near(first.uavs[index].initial_state.position.up_m, 80.0) &&
				near(first.uavs[index].goal_position.north_m, -7.0) &&
				near(first.uavs[index].goal_position.up_m, 80.0),
				"recovery ENU center plane");
			require(sameVelocity(
				first.uavs[index].initial_state.velocity,
				first.uavs[index].preferred_velocity),
				"initial and preferred recovery velocity");
		}
		require(near(first.uavs[0].initial_state.position.east_m, -40.0) &&
			near(first.uavs[0].goal_position.east_m, 70.0) &&
			near(first.uavs[0].preferred_velocity.east_mps, 5.0),
			"offset first recovery route");
		require(near(first.uavs[1].initial_state.position.east_m, 60.0) &&
			near(first.uavs[1].goal_position.east_m, -50.0) &&
			near(first.uavs[1].preferred_velocity.east_mps, -5.0),
			"offset second recovery route");

		first.uavs[0].goal_position.east_m = 999.0;
		require(near(second.uavs[0].goal_position.east_m, 70.0),
			"recovery outputs do not share mutable state");
		require(near(settings.center.east_m, 10.0),
			"recovery config is not modified");
	}

	template<class Exception, class Action>
	void expectThrow(Action action, const char* message)
	{
		bool caught = false;
		try { action(); }
		catch (const Exception&) { caught = true; }
		require(caught, message);
	}

	void invalidInputs()
	{
		for (const auto type : {ScenarioType::HeadOn, ScenarioType::Crossing,
			ScenarioType::Overtaking, ScenarioType::ThreeUavConvergence})
		{
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::create(type, {}, config());
			}, "empty IDs must fail");
			for (const auto& bad_ids : {std::vector<core::UavId>{1},
				std::vector<core::UavId>{1, 2, 3, 4}})
			{
				expectThrow<std::invalid_argument>([&] {
					ScenarioFactory::create(type, bad_ids, config());
				}, "wrong count must fail");
			}
			auto duplicate = ids(type);
			duplicate.back() = duplicate.front();
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::create(type, duplicate, config());
			}, "duplicate ID must fail");
			auto zero = ids(type);
			zero[0] = 0;
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::create(type, zero, config());
			}, "zero ID must fail");
		}
		expectThrow<std::invalid_argument>([] {
			ScenarioFactory::create(static_cast<ScenarioType>(99), {1, 2}, config());
		}, "unknown type must fail");
		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double inf = std::numeric_limits<double>::infinity();
		for (const double value : {0.0, -1.0, nan, inf})
		{
			auto bad = config();
			bad.initial_distance_m = value;
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::create(ScenarioType::HeadOn, {1, 2}, bad);
			}, "invalid distance must fail");
			bad = config();
			bad.speed_mps = value;
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::create(ScenarioType::Crossing, {1, 2}, bad);
			}, "invalid speed must fail");
		}
		for (const double value : {0.0, -1.0, 2.0, 3.0, nan, inf})
		{
			auto bad = config();
			bad.lead_speed_mps = value;
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::create(ScenarioType::Overtaking, {1, 2}, bad);
			}, "invalid leader speed must fail");
		}
		for (int axis = 0; axis < 3; ++axis)
		{
			auto bad = config();
			if (axis == 0) bad.center.east_m = nan;
			if (axis == 1) bad.center.north_m = inf;
			if (axis == 2) bad.center.up_m = nan;
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::create(ScenarioType::HeadOn, {1, 2}, bad);
			}, "non-finite center must fail");
		}
		auto huge = config();
		huge.center.east_m = std::numeric_limits<double>::max();
		huge.initial_distance_m = std::numeric_limits<double>::max();
		expectThrow<std::overflow_error>([&] {
			ScenarioFactory::create(ScenarioType::HeadOn, {1, 2}, huge);
		}, "coordinate overflow must fail");
		huge.initial_distance_m = 1.0;
		expectThrow<std::invalid_argument>([&] {
			ScenarioFactory::create(ScenarioType::HeadOn, {1, 2}, huge);
		}, "lost coordinate precision must fail");
	}

	void invalidRecoveryInputs()
	{
		for (const auto& bad_ids : {
			std::vector<core::UavId>{},
			std::vector<core::UavId>{1},
			std::vector<core::UavId>{1, 2, 3},
			std::vector<core::UavId>{0, 2},
			std::vector<core::UavId>{1, 0},
			std::vector<core::UavId>{1, 1}})
		{
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::createPostAvoidanceRecovery(
					bad_ids, recoveryConfig());
			}, "invalid recovery IDs must fail");
		}

		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double inf = std::numeric_limits<double>::infinity();
		for (const double value : {0.0, -1.0, nan, inf})
		{
			auto bad = recoveryConfig();
			bad.start_distance_m = value;
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::createPostAvoidanceRecovery({1, 2}, bad);
			}, "invalid recovery start distance must fail");
			bad = recoveryConfig();
			bad.goal_distance_m = value;
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::createPostAvoidanceRecovery({1, 2}, bad);
			}, "invalid recovery goal distance must fail");
			bad = recoveryConfig();
			bad.cruise_speed_mps = value;
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::createPostAvoidanceRecovery({1, 2}, bad);
			}, "invalid recovery speed must fail");
		}

		for (int axis = 0; axis < 3; ++axis)
		{
			auto bad = recoveryConfig();
			if (axis == 0) bad.center.east_m = nan;
			if (axis == 1) bad.center.north_m = inf;
			if (axis == 2) bad.center.up_m = nan;
			expectThrow<std::invalid_argument>([&] {
				ScenarioFactory::createPostAvoidanceRecovery({1, 2}, bad);
			}, "non-finite recovery center must fail");
		}

		auto huge = recoveryConfig();
		huge.center.east_m = std::numeric_limits<double>::max();
		huge.start_distance_m = std::numeric_limits<double>::max();
		expectThrow<std::overflow_error>([&] {
			ScenarioFactory::createPostAvoidanceRecovery({1, 2}, huge);
		}, "recovery coordinate overflow must fail");
		huge.start_distance_m = 1.0;
		huge.goal_distance_m = 1.0;
		expectThrow<std::invalid_argument>([&] {
			ScenarioFactory::createPostAvoidanceRecovery({1, 2}, huge);
		}, "lost recovery coordinate precision must fail");
	}

	void independentValuesAndBoundaryMetadata()
	{
		auto settings = config();
		settings.initial_timestamp_ms = std::numeric_limits<core::TimestampMs>::max();
		// 工厂不推进时间，因此无需在这里拒绝最大时间戳。
		const auto last_id = std::numeric_limits<core::UavId>::max();
		auto a = ScenarioFactory::create(ScenarioType::HeadOn, {last_id, 1}, settings);
		const auto b = ScenarioFactory::create(ScenarioType::HeadOn, {last_id, 1}, settings);
		require(a[0].uav_id == last_id && a[0].timestamp_ms == settings.initial_timestamp_ms,
			"full public ID and timestamp range");
		a[0].position.east_m = 999.0;
		require(near(b[0].position.east_m, -10.0), "outputs do not share mutable state");
		require(near(settings.center.east_m, 10.0), "config is not modified");
	}
} // namespace

int main()
{
	try
	{
		metadataAndGeometry();
		unchangedMotionReachesEncounter();
		simulatorStillOwnsSpeedLimit();
		recoveryScenarioGeometryAndDeterminism();
		invalidInputs();
		invalidRecoveryInputs();
		independentValuesAndBoundaryMetadata();
	}
	catch (const std::exception& error)
	{
		std::cerr << "[FAIL] ScenarioFactory: " << error.what() << std::endl;
		return EXIT_FAILURE;
	}
	std::cout << "[PASS] ScenarioFactory: 7 test groups, 4 geometries + recovery"
		<< std::endl;
	return EXIT_SUCCESS;
}
