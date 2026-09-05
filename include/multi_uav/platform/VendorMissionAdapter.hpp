#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

#include "multi_uav/core/Types.hpp"
#include "multi_uav/platform/RealUavUdpCommandIngress.hpp"

namespace multi_uav
{
namespace platform
{

struct CurrentVehicleState
{
	// Raw vendor Odometry frame: X=North, Y=East, Z=Up for FanciSwarm/UWB.
	bool valid = false;
	double position_x_m = 0.0;
	double position_y_m = 0.0;
	double position_z_m = 0.0;
	double velocity_x_mps = 0.0;
	double velocity_y_mps = 0.0;
	double velocity_z_mps = 0.0;
	double yaw_rad = 0.0;
	core::TimestampMs timestamp_ms = 0;
};

enum class VendorVehicleStateStatus : std::uint8_t { Valid = 0, Invalid, Stale };

VendorVehicleStateStatus classifyVehicleState(
	const CurrentVehicleState& state,
	core::TimestampMs now_ms,
	core::TimestampMs max_state_age_ms);

class IVendorVehicleStateProvider
{
public:
	virtual ~IVendorVehicleStateProvider() = default;
	virtual VendorVehicleStateStatus currentState(
		core::TimestampMs now_ms, core::TimestampMs max_state_age_ms,
		CurrentVehicleState& output) const = 0;
};

struct PositionYawReference
{
	// Held in the raw vendor Odometry frame and sent back without permutation.
	double position_x_m = 0.0;
	double position_y_m = 0.0;
	double position_z_m = 0.0;
	double yaw_rad = 0.0;
};

class IPositionReferencePolicy
{
public:
	virtual ~IPositionReferencePolicy() = default;
	virtual bool referenceFor(const CurrentVehicleState& state,
		PositionYawReference& output) = 0;
	virtual bool currentReference(PositionYawReference& output) const = 0;
	virtual void reset() = 0;
};

class HoldReferencePosition final : public IPositionReferencePolicy
{
public:
	bool referenceFor(const CurrentVehicleState& state,
		PositionYawReference& output) override;
	bool currentReference(PositionYawReference& output) const override;
	void reset() override;
	bool hasReference() const;

private:
	bool has_reference_ = false;
	PositionYawReference reference_;
};

/** Confirmed Float32MultiArray field order used by vendor missionHandler. */
struct VendorMissionCommand
{
	float yaw = 0.0F;
	float yaw_rate = 0.0F;
	float px = 0.0F;
	float py = 0.0F;
	float pz = 0.0F;
	float vx = 0.0F;
	float vy = 0.0F;
	float vz = 0.0F;
	float ax = 0.0F;
	float ay = 0.0F;
	float az = 0.0F;
	std::array<float, 11> fields() const;
};

enum class VendorMissionMappingStatus : std::uint8_t { Mapped = 0, Unresolved };

class IVendorMissionFrameTransform
{
public:
	virtual ~IVendorMissionFrameTransform() = default;
	virtual VendorMissionMappingStatus transform(
		const CurrentVehicleState& state,
		const PositionYawReference& reference,
		const core::Velocity3D& velocity_enu,
		VendorMissionCommand& output) const = 0;
};

class UnresolvedVendorMissionFrameTransform final
	: public IVendorMissionFrameTransform
{
public:
	VendorMissionMappingStatus transform(
		const CurrentVehicleState& state,
		const PositionYawReference& reference,
		const core::Velocity3D& velocity_enu,
		VendorMissionCommand& output) const override;
};

/**
 * Production command transform confirmed for the current UAV3 mission
 * interface. The held position/yaw already use the vendor NEU frame and are
 * preserved. Only the incoming PR6 velocity is converted from ENU to NEU.
 */
class EnuToVendorNeuFrameTransform final
	: public IVendorMissionFrameTransform
{
public:
	VendorMissionMappingStatus transform(
		const CurrentVehicleState& state,
		const PositionYawReference& reference,
		const core::Velocity3D& velocity_enu,
		VendorMissionCommand& output) const override;
};

/** Test-only identity transform; not a production frame claim. */
class IdentityTestVendorMissionFrameTransform final
	: public IVendorMissionFrameTransform
{
public:
	VendorMissionMappingStatus transform(
		const CurrentVehicleState& state,
		const PositionYawReference& reference,
		const core::Velocity3D& velocity_enu,
		VendorMissionCommand& output) const override;
};

class IVendorMissionVelocityMapper
{
public:
	virtual ~IVendorMissionVelocityMapper() = default;
	virtual VendorMissionMappingStatus mapVelocity(
		const core::Velocity3D& velocity_enu,
		const CurrentVehicleState& state,
		const PositionYawReference& reference,
		VendorMissionCommand& output) const = 0;
};

class MixedPositionVelocityMissionMapper final
	: public IVendorMissionVelocityMapper
{
public:
	explicit MixedPositionVelocityMissionMapper(
		const IVendorMissionFrameTransform& transform);
	VendorMissionMappingStatus mapVelocity(
		const core::Velocity3D& velocity_enu,
		const CurrentVehicleState& state,
		const PositionYawReference& reference,
		VendorMissionCommand& output) const override;

private:
	const IVendorMissionFrameTransform& transform_;
};

class UnresolvedVendorMissionVelocityMapper final
	: public IVendorMissionVelocityMapper
{
public:
	VendorMissionMappingStatus mapVelocity(
		const core::Velocity3D& velocity_enu,
		const CurrentVehicleState& state,
		const PositionYawReference& reference,
		VendorMissionCommand& output) const override;
};

class IVendorMissionCommandSink
{
public:
	virtual ~IVendorMissionCommandSink() = default;
	virtual bool publish(const std::string& topic,
		const VendorMissionCommand& command) = 0;
};

using RealUavVelocityResolver = std::function<RealUavCommandResolution(
	core::TimestampMs, core::Velocity3D&)>;

struct VendorMissionAdapterConfig
{
	bool output_enabled = false;
	bool allow_nonzero_velocity = false;
	std::string mission_topic;
	double publish_rate_hz = 0.0;
	core::TimestampMs max_state_age_ms = 300;
};

enum class VendorMissionAdapterStatus : std::uint8_t
{
	OutputDisabled = 0,
	InvalidConfiguration,
	StateUnavailable,
	StateStale,
	ReferenceUnavailable,
	NonzeroVelocityBlocked,
	MappingUnresolved,
	InvalidMappedCommand,
	Published,
	PublishFailed
};

const char* toString(VendorMissionAdapterStatus status);

struct VendorMissionAdapterResult
{
	VendorMissionAdapterStatus status = VendorMissionAdapterStatus::OutputDisabled;
	RealUavCommandResolution resolution = RealUavCommandResolution::ConservativeStop;
	VendorVehicleStateStatus state_status = VendorVehicleStateStatus::Invalid;
	VendorMissionMappingStatus mapping_status = VendorMissionMappingStatus::Unresolved;
	VendorMissionCommand command;
};

class VendorMissionAdapter
{
public:
	VendorMissionAdapter(
		const VendorMissionAdapterConfig& config,
		RealUavVelocityResolver resolver,
		IVendorVehicleStateProvider& state_provider,
		IPositionReferencePolicy& reference_policy,
		const IVendorMissionVelocityMapper& mapper,
		IVendorMissionCommandSink& sink);
	VendorMissionAdapterResult tick(core::TimestampMs now_ms);
	void reset();
	bool isOutputConfigurationValid() const;
	double publishPeriodSeconds() const;

private:
	VendorMissionAdapterConfig config_;
	RealUavVelocityResolver resolver_;
	IVendorVehicleStateProvider& state_provider_;
	IPositionReferencePolicy& reference_policy_;
	const IVendorMissionVelocityMapper& mapper_;
	IVendorMissionCommandSink& sink_;
};

} // namespace platform
} // namespace multi_uav
