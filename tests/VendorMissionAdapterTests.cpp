#include "multi_uav/platform/VendorMissionAdapter.hpp"

#include <cstdlib>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

namespace
{
using namespace multi_uav;
using namespace multi_uav::platform;

void require(bool condition, const char* message)
{
	if (!condition) { std::cerr << "[FAIL] " << message << std::endl; std::exit(1); }
}

class FakeStateProvider final : public IVendorVehicleStateProvider
{
public:
	VendorVehicleStateStatus status = VendorVehicleStateStatus::Valid;
	CurrentVehicleState state;
	VendorVehicleStateStatus currentState(
		core::TimestampMs, core::TimestampMs, CurrentVehicleState& output) const override
	{
		output = state;
		return status;
	}
};

class RecordingSink final : public IVendorMissionCommandSink
{
public:
	int calls = 0;
	std::string topic;
	VendorMissionCommand command;
	bool publish(const std::string& received_topic,
		const VendorMissionCommand& received_command) override
	{
		++calls; topic = received_topic; command = received_command; return true;
	}
};

class SyntheticResolver
{
public:
	RealUavCommandResolution operator()(core::TimestampMs, core::Velocity3D& output) const
	{
		output.east_mps = 1.0; output.north_mps = 2.0; output.up_mps = 0.5;
		return RealUavCommandResolution::FreshCommand;
	}
};

class NonzeroStopResolver
{
public:
	RealUavCommandResolution operator()(
		core::TimestampMs, core::Velocity3D& output) const
	{
		output.east_mps = 9.0;
		output.north_mps = 8.0;
		output.up_mps = 7.0;
		return RealUavCommandResolution::ConservativeStop;
	}
};

VendorMissionAdapterConfig enabledConfig()
{
	VendorMissionAdapterConfig config;
	config.output_enabled = true;
	config.allow_nonzero_velocity = true;
	config.mission_topic = "/pr10/test_mission";
	config.publish_rate_hz = 20.0;
	config.max_state_age_ms = 300;
	return config;
}

CurrentVehicleState validState(double x, double y, double z, double yaw)
{
	CurrentVehicleState state;
	state.valid = true; state.position_x_m = x; state.position_y_m = y;
	state.position_z_m = z; state.yaw_rad = yaw; state.timestamp_ms = 1000;
	return state;
}

void testStateClassification()
{
	CurrentVehicleState state = validState(1, 2, 3, 0.4);
	require(classifyVehicleState(state, 1000, 300) == VendorVehicleStateStatus::Valid,
		"fresh state is valid");
	state.timestamp_ms = 1301;
	require(classifyVehicleState(state, 1000, 300) == VendorVehicleStateStatus::Stale,
		"future state is stale");
	state = validState(1, 2, 3, 0.4); state.timestamp_ms = 699;
	require(classifyVehicleState(state, 1000, 300) == VendorVehicleStateStatus::Stale,
		"old state is stale");
	state.valid = false;
	require(classifyVehicleState(state, 1000, 300) == VendorVehicleStateStatus::Invalid,
		"invalid state is unavailable");
}

void testHoldReferenceCapturesAndHolds()
{
	HoldReferencePosition policy;
	PositionYawReference reference;
	CurrentVehicleState state = validState(10, 20, 30, 0.7);
	require(policy.referenceFor(state, reference), "first valid state captures reference");
	state.position_x_m = 99; state.position_y_m = 98; state.yaw_rad = -0.2;
	require(policy.referenceFor(state, reference), "later valid state has reference");
	require(reference.position_x_m == 10 && reference.position_y_m == 20 &&
		reference.position_z_m == 30 && reference.yaw_rad == 0.7,
		"hold reference remains stable");
	policy.reset();
	require(!policy.hasReference(), "reset clears reference");
	require(policy.referenceFor(state, reference) && reference.position_x_m == 99,
		"reset permits recapture");
}

void testMixedIdentityTransformFieldOrder()
{
	IdentityTestVendorMissionFrameTransform transform;
	MixedPositionVelocityMissionMapper mapper(transform);
	VendorMissionCommand command;
	CurrentVehicleState state = validState(10, 20, 30, 0.7);
	PositionYawReference reference;
	reference.position_x_m = 10;
	reference.position_y_m = 20;
	reference.position_z_m = 30;
	reference.yaw_rad = 0.7;
	core::Velocity3D velocity; velocity.east_mps = 1; velocity.north_mps = 2; velocity.up_mps = 0.5;
	require(mapper.mapVelocity(velocity, state, reference, command) == VendorMissionMappingStatus::Mapped,
		"test identity transform maps");
	require(command.px == 10 && command.py == 20 && command.pz == 30 &&
		command.vx == 1 && command.vy == 2 && command.vz == 0.5 &&
		std::fabs(command.yaw - 0.7F) < 1e-6F &&
		command.yaw_rate == 0 && command.ax == 0 && command.ay == 0 && command.az == 0,
		"mixed command preserves position yaw velocity and deterministic acceleration");
}

void testProductionEnuToNeuTransform()
{
	EnuToVendorNeuFrameTransform transform;
	VendorMissionCommand command;
	CurrentVehicleState state = validState(1, 2, 3, 0.4);
	PositionYawReference reference;
	reference.position_x_m = 1;
	reference.position_y_m = 2;
	reference.position_z_m = 3;
	reference.yaw_rad = 0.4;
	core::Velocity3D velocity;
	velocity.east_mps = 0.1;
	velocity.north_mps = 0.2;
	velocity.up_mps = 0.3;

	require(transform.transform(state, reference, velocity, command) ==
		VendorMissionMappingStatus::Mapped,
		"confirmed ENU to vendor NEU transform maps");
	require(command.px == 1.0F && command.py == 2.0F &&
		command.pz == 3.0F, "production transform preserves vendor position");
	require(command.vx == 0.2F && command.vy == 0.1F &&
		command.vz == 0.3F, "production transform swaps velocity X/Y");
	require(command.ax == 0.0F && command.ay == 0.0F &&
		command.az == 0.0F, "production transform emits zero acceleration");
}

void testAdapterGatesAndWatchdog()
{
	FakeStateProvider provider; provider.state = validState(10, 20, 30, 0.7);
	HoldReferencePosition policy;
	IdentityTestVendorMissionFrameTransform transform;
	MixedPositionVelocityMissionMapper mapper(transform);
	RecordingSink sink;
	VendorMissionAdapter disabled(VendorMissionAdapterConfig(), SyntheticResolver(), provider, policy, mapper, sink);
	require(disabled.tick(1000).status == VendorMissionAdapterStatus::OutputDisabled,
		"default output disabled");
	require(sink.calls == 0, "disabled adapter publishes nothing");

	VendorMissionAdapter adapter(enabledConfig(), SyntheticResolver(), provider, policy, mapper, sink);
	require(adapter.tick(1000).status == VendorMissionAdapterStatus::Published,
		"valid state and test mapping publish");
	require(sink.calls == 1 && sink.command.px == 10 &&
		std::fabs(sink.command.yaw - 0.7F) < 1e-6F,
		"first command uses captured position and yaw");
	provider.state.position_x_m = 99; provider.state.timestamp_ms = 1000;
	require(adapter.tick(1000).status == VendorMissionAdapterStatus::Published && sink.command.px == 10,
		"later command holds position reference");
	provider.status = VendorVehicleStateStatus::Stale;
	const VendorMissionAdapterResult stale_stop = adapter.tick(1000);
	require(stale_stop.status == VendorMissionAdapterStatus::Published &&
		stale_stop.state_status == VendorVehicleStateStatus::Stale,
		"stale state publishes a conservative stop after reference capture");
	require(sink.calls == 3 && sink.command.vx == 0.0F &&
		sink.command.vy == 0.0F && sink.command.vz == 0.0F,
		"stale state cannot leave a previous nonzero target latched");
	adapter.reset();
	provider.status = VendorVehicleStateStatus::Valid;
	provider.state.position_x_m = 77;
	require(adapter.tick(1000).status == VendorMissionAdapterStatus::Published &&
		sink.command.px == 77,
		"adapter reset clears held reference for recapture");

	UnresolvedVendorMissionFrameTransform unresolved_transform;
	MixedPositionVelocityMissionMapper unresolved_mapper(unresolved_transform);
	VendorMissionAdapter blocked(enabledConfig(), SyntheticResolver(), provider, policy, unresolved_mapper, sink);
	provider.status = VendorVehicleStateStatus::Valid;
	require(blocked.tick(1000).status == VendorMissionAdapterStatus::MappingUnresolved,
		"unresolved frame blocks output");
}

void testZeroOnlyGateAndConservativeStopEnforcement()
{
	FakeStateProvider provider;
	provider.state = validState(10, 20, 30, 0.7);
	HoldReferencePosition policy;
	IdentityTestVendorMissionFrameTransform transform;
	MixedPositionVelocityMissionMapper mapper(transform);
	RecordingSink sink;

	VendorMissionAdapterConfig zero_only = enabledConfig();
	zero_only.allow_nonzero_velocity = false;
	VendorMissionAdapter blocked(
		zero_only, SyntheticResolver(), provider, policy, mapper, sink);
	require(blocked.tick(1000).status ==
		VendorMissionAdapterStatus::NonzeroVelocityBlocked,
		"nonzero velocity is blocked unless separately enabled");
	require(sink.calls == 0, "zero-only gate publishes nothing for nonzero input");

	VendorMissionAdapter stop_adapter(
		zero_only, NonzeroStopResolver(), provider, policy, mapper, sink);
	const VendorMissionAdapterResult stopped = stop_adapter.tick(1000);
	require(stopped.status == VendorMissionAdapterStatus::Published,
		"conservative stop remains publishable in zero-only mode");
	require(stopped.command.vx == 0.0F && stopped.command.vy == 0.0F &&
		stopped.command.vz == 0.0F,
		"adapter forcibly zeros a conservative-stop resolver result");
}

void testInvalidStateAndNoZeroFallback()
{
	FakeStateProvider provider; provider.status = VendorVehicleStateStatus::Invalid;
	HoldReferencePosition policy;
	IdentityTestVendorMissionFrameTransform transform;
	MixedPositionVelocityMissionMapper mapper(transform);
	RecordingSink sink;
	VendorMissionAdapter adapter(enabledConfig(), SyntheticResolver(), provider, policy, mapper, sink);
	require(adapter.tick(1000).status == VendorMissionAdapterStatus::StateUnavailable,
		"invalid state blocks output");
	require(sink.calls == 0, "invalid state never publishes zero fallback");

	VendorMissionCommand invalid;
	invalid.vx = std::numeric_limits<float>::quiet_NaN();
	require(invalid.fields()[5] != invalid.fields()[5], "test contains NaN sentinel");
}

} // namespace

int main()
{
	testStateClassification();
	testHoldReferenceCapturesAndHolds();
	testMixedIdentityTransformFieldOrder();
	testProductionEnuToNeuTransform();
	testAdapterGatesAndWatchdog();
	testZeroOnlyGateAndConservativeStopEnforcement();
	testInvalidStateAndNoZeroFallback();
	std::cout << "[PASS] vendor mission adapter tests" << std::endl;
	return 0;
}
