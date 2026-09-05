#include "multi_uav/platform/VendorMissionAdapter.hpp"

#include <cmath>

namespace multi_uav
{
namespace platform
{
namespace
{

bool finiteState(const CurrentVehicleState& state)
{
	return std::isfinite(state.position_x_m) &&
		std::isfinite(state.position_y_m) && std::isfinite(state.position_z_m) &&
		std::isfinite(state.velocity_x_mps) &&
		std::isfinite(state.velocity_y_mps) &&
		std::isfinite(state.velocity_z_mps) && std::isfinite(state.yaw_rad);
}

bool finiteReference(const PositionYawReference& reference)
{
	return std::isfinite(reference.position_x_m) &&
		std::isfinite(reference.position_y_m) &&
		std::isfinite(reference.position_z_m) &&
		std::isfinite(reference.yaw_rad);
}

bool finiteVelocity(const core::Velocity3D& velocity)
{
	return std::isfinite(velocity.east_mps) &&
		std::isfinite(velocity.north_mps) &&
		std::isfinite(velocity.up_mps);
}

bool isZeroVelocity(const core::Velocity3D& velocity)
{
	return velocity.east_mps == 0.0 && velocity.north_mps == 0.0 &&
		velocity.up_mps == 0.0;
}

bool finiteCommand(const VendorMissionCommand& command)
{
	const std::array<float, 11> values = command.fields();
	for (float value : values)
	{
		if (!std::isfinite(value))
		{
			return false;
		}
	}
	return true;
}

} // namespace

VendorVehicleStateStatus classifyVehicleState(
	const CurrentVehicleState& state,
	core::TimestampMs now_ms,
	core::TimestampMs max_state_age_ms)
{
	if (!state.valid || state.timestamp_ms == 0 || !finiteState(state) ||
		max_state_age_ms == 0)
	{
		return VendorVehicleStateStatus::Invalid;
	}
	if (state.timestamp_ms > now_ms ||
		now_ms - state.timestamp_ms > max_state_age_ms)
	{
		return VendorVehicleStateStatus::Stale;
	}
	return VendorVehicleStateStatus::Valid;
}

bool HoldReferencePosition::referenceFor(
	const CurrentVehicleState& state,
	PositionYawReference& output)
{
	if (!state.valid || !finiteState(state))
	{
		return false;
	}
	if (!has_reference_)
	{
		reference_.position_x_m = state.position_x_m;
		reference_.position_y_m = state.position_y_m;
		reference_.position_z_m = state.position_z_m;
		reference_.yaw_rad = state.yaw_rad;
		has_reference_ = true;
	}
	output = reference_;
	return true;
}

bool HoldReferencePosition::currentReference(
	PositionYawReference& output) const
{
	if (!has_reference_)
	{
		return false;
	}
	output = reference_;
	return true;
}

void HoldReferencePosition::reset()
{
	has_reference_ = false;
	reference_ = PositionYawReference();
}

bool HoldReferencePosition::hasReference() const
{
	return has_reference_;
}

std::array<float, 11> VendorMissionCommand::fields() const
{
	return {{yaw, yaw_rate, px, py, pz, vx, vy, vz, ax, ay, az}};
}

VendorMissionMappingStatus UnresolvedVendorMissionFrameTransform::transform(
	const CurrentVehicleState&, const PositionYawReference&,
	const core::Velocity3D&, VendorMissionCommand& output) const
{
	output = VendorMissionCommand();
	return VendorMissionMappingStatus::Unresolved;
}

VendorMissionMappingStatus EnuToVendorNeuFrameTransform::transform(
	const CurrentVehicleState&, const PositionYawReference& reference,
	const core::Velocity3D& velocity_enu, VendorMissionCommand& output) const
{
	output = VendorMissionCommand();
	if (!finiteReference(reference) || !finiteVelocity(velocity_enu))
	{
		return VendorMissionMappingStatus::Unresolved;
	}

	// Odometry and the held reference already use the vendor mission frame:
	// X=North, Y=East, Z=Up. Preserve the position and yaw exactly. PR6
	// velocity alone is ENU and therefore needs the X/Y permutation.
	output.px = static_cast<float>(reference.position_x_m);
	output.py = static_cast<float>(reference.position_y_m);
	output.pz = static_cast<float>(reference.position_z_m);
	output.vx = static_cast<float>(velocity_enu.north_mps);
	output.vy = static_cast<float>(velocity_enu.east_mps);
	output.vz = static_cast<float>(velocity_enu.up_mps);
	output.yaw = static_cast<float>(reference.yaw_rad);
	output.yaw_rate = 0.0F;
	output.ax = 0.0F;
	output.ay = 0.0F;
	output.az = 0.0F;
	return finiteCommand(output)
		? VendorMissionMappingStatus::Mapped
		: VendorMissionMappingStatus::Unresolved;
}

VendorMissionMappingStatus IdentityTestVendorMissionFrameTransform::transform(
	const CurrentVehicleState&, const PositionYawReference& reference,
	const core::Velocity3D& velocity_enu,
	VendorMissionCommand& output) const
{
	output = VendorMissionCommand();
	output.px = static_cast<float>(reference.position_x_m);
	output.py = static_cast<float>(reference.position_y_m);
	output.pz = static_cast<float>(reference.position_z_m);
	output.vx = static_cast<float>(velocity_enu.east_mps);
	output.vy = static_cast<float>(velocity_enu.north_mps);
	output.vz = static_cast<float>(velocity_enu.up_mps);
	output.yaw = static_cast<float>(reference.yaw_rad);
	// Vendor mav_send_target() ultimately forces yaw_rate to zero.
	output.yaw_rate = 0.0F;
	output.ax = 0.0F;
	output.ay = 0.0F;
	output.az = 0.0F;
	return finiteReference(reference) && finiteCommand(output)
		? VendorMissionMappingStatus::Mapped
		: VendorMissionMappingStatus::Unresolved;
}

MixedPositionVelocityMissionMapper::MixedPositionVelocityMissionMapper(
	const IVendorMissionFrameTransform& transform)
	: transform_(transform)
{
}

VendorMissionMappingStatus MixedPositionVelocityMissionMapper::mapVelocity(
	const core::Velocity3D& velocity_enu,
	const CurrentVehicleState& state,
	const PositionYawReference& reference,
	VendorMissionCommand& output) const
{
	return transform_.transform(state, reference, velocity_enu, output);
}

VendorMissionMappingStatus UnresolvedVendorMissionVelocityMapper::mapVelocity(
	const core::Velocity3D&, const CurrentVehicleState&,
	const PositionYawReference&, VendorMissionCommand& output) const
{
	output = VendorMissionCommand();
	return VendorMissionMappingStatus::Unresolved;
}

const char* toString(VendorMissionAdapterStatus status)
{
	switch (status)
	{
	case VendorMissionAdapterStatus::OutputDisabled: return "output_disabled";
	case VendorMissionAdapterStatus::InvalidConfiguration: return "invalid_configuration";
	case VendorMissionAdapterStatus::StateUnavailable: return "state_unavailable";
	case VendorMissionAdapterStatus::StateStale: return "state_stale";
	case VendorMissionAdapterStatus::ReferenceUnavailable: return "reference_unavailable";
	case VendorMissionAdapterStatus::NonzeroVelocityBlocked: return "nonzero_velocity_blocked";
	case VendorMissionAdapterStatus::MappingUnresolved: return "mapping_unresolved";
	case VendorMissionAdapterStatus::InvalidMappedCommand: return "invalid_mapped_command";
	case VendorMissionAdapterStatus::Published: return "published";
	case VendorMissionAdapterStatus::PublishFailed: return "publish_failed";
	default: return "unknown";
	}
}

VendorMissionAdapter::VendorMissionAdapter(
	const VendorMissionAdapterConfig& config,
	RealUavVelocityResolver resolver,
	IVendorVehicleStateProvider& state_provider,
	IPositionReferencePolicy& reference_policy,
	const IVendorMissionVelocityMapper& mapper,
	IVendorMissionCommandSink& sink)
	: config_(config), resolver_(resolver), state_provider_(state_provider),
	  reference_policy_(reference_policy), mapper_(mapper), sink_(sink)
{
}

VendorMissionAdapterResult VendorMissionAdapter::tick(core::TimestampMs now_ms)
{
	VendorMissionAdapterResult result;
	if (!config_.output_enabled)
	{
		return result;
	}
	if (!isOutputConfigurationValid() || !resolver_)
	{
		result.status = VendorMissionAdapterStatus::InvalidConfiguration;
		return result;
	}

	CurrentVehicleState state;
	result.state_status = state_provider_.currentState(
		now_ms, config_.max_state_age_ms, state);
	if (result.state_status != VendorVehicleStateStatus::Valid)
	{
		result.status = result.state_status == VendorVehicleStateStatus::Invalid
			? VendorMissionAdapterStatus::StateUnavailable
			: VendorMissionAdapterStatus::StateStale;
		PositionYawReference held_reference;
		if (!reference_policy_.currentReference(held_reference))
		{
			return result;
		}

		// Once output has started, loss of fresh Odometry must not merely
		// stop publications and leave a previous nonzero vendor target
		// latched. Reuse the already validated hold reference and publish a
		// zero-velocity conservative stop. Never capture a stale reference.
		result.resolution = RealUavCommandResolution::ConservativeStop;
		const core::Velocity3D zero_velocity;
		result.mapping_status = mapper_.mapVelocity(
			zero_velocity, state, held_reference, result.command);
		if (result.mapping_status != VendorMissionMappingStatus::Mapped)
		{
			result.status = VendorMissionAdapterStatus::MappingUnresolved;
			return result;
		}
		if (!finiteCommand(result.command))
		{
			result.status = VendorMissionAdapterStatus::InvalidMappedCommand;
			return result;
		}
		result.status = sink_.publish(config_.mission_topic, result.command)
			? VendorMissionAdapterStatus::Published
			: VendorMissionAdapterStatus::PublishFailed;
		return result;
	}

	PositionYawReference reference;
	if (!reference_policy_.referenceFor(state, reference))
	{
		result.status = VendorMissionAdapterStatus::ReferenceUnavailable;
		return result;
	}
	core::Velocity3D velocity;
	result.resolution = resolver_(now_ms, velocity);
	if (result.resolution == RealUavCommandResolution::ConservativeStop)
	{
		// Enforce the watchdog contract at this final output boundary even if
		// a faulty resolver returns nonzero data together with Stop.
		velocity = core::Velocity3D();
	}
	else if (!config_.allow_nonzero_velocity && !isZeroVelocity(velocity))
	{
		result.status = VendorMissionAdapterStatus::NonzeroVelocityBlocked;
		return result;
	}
	result.mapping_status = mapper_.mapVelocity(
		velocity, state, reference, result.command);
	if (result.mapping_status != VendorMissionMappingStatus::Mapped)
	{
		result.status = VendorMissionAdapterStatus::MappingUnresolved;
		return result;
	}
	if (!finiteCommand(result.command))
	{
		result.status = VendorMissionAdapterStatus::InvalidMappedCommand;
		return result;
	}
	result.status = sink_.publish(config_.mission_topic, result.command)
		? VendorMissionAdapterStatus::Published
		: VendorMissionAdapterStatus::PublishFailed;
	return result;
}

void VendorMissionAdapter::reset()
{
	reference_policy_.reset();
}

bool VendorMissionAdapter::isOutputConfigurationValid() const
{
	return config_.output_enabled && !config_.mission_topic.empty() &&
		config_.mission_topic.front() == '/' &&
		std::isfinite(config_.publish_rate_hz) && config_.publish_rate_hz > 0.0 &&
		config_.max_state_age_ms > 0;
}

double VendorMissionAdapter::publishPeriodSeconds() const
{
	return isOutputConfigurationValid() ? 1.0 / config_.publish_rate_hz : 0.0;
}

} // namespace platform
} // namespace multi_uav
