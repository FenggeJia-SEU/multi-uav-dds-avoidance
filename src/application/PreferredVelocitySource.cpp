#include "multi_uav/application/AvoidanceApplication.hpp"

namespace multi_uav
{
	namespace application
	{
	FixedPreferredVelocitySource::FixedPreferredVelocitySource(
		const core::Velocity3D& velocity)
		: velocity_(velocity)
	{
	}

	core::Velocity3D FixedPreferredVelocitySource::getPreferredVelocity()
	{
		return velocity_;
	}
	} // namespace application
} // namespace multi_uav
