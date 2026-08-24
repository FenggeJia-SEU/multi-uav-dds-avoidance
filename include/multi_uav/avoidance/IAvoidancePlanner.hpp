#pragma once

#include <vector>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace avoidance
	{

		namespace core = ::multi_uav::core;

		/**
		 * @brief Avoidance-local communication freshness and quality metadata.
		 *
		 * When available is false, planners must treat age/loss/stale as unknown
		 * and apply their documented unavailable-data policy. No DDS type is
		 * exposed through this pure algorithm input.
		 */
		struct CommunicationQuality
		{
			bool available = false;
			double state_age_s = 0.0;
			double packet_loss_ratio = 0.0;
			bool stale = false;
		};

		/**
		 * @brief State and conflict information for one neighboring UAV.
		 *
		 * Contract:
		 * - conflict.self_id == context.self_state.uav_id
		 * - conflict.peer_id == state.uav_id
		 *
		 * The first interface version records this invariant only; runtime
		 * validation remains the responsibility of tests or higher layers.
		 */
		struct NeighborAvoidanceInput
		{
			core::UavState state;
			core::ConflictResult conflict;
			CommunicationQuality communication;
		};

		/**
		 * @brief Pure algorithm input for avoidance planning.
		 *
		 * This context keeps task-level desired velocity inside the avoidance
		 * module until the shared core types are extended by team agreement.
		 */
		struct AvoidancePlanningContext
		{
			core::UavState self_state;
			core::Velocity3D preferred_velocity;
			std::vector<NeighborAvoidanceInput> neighbors;
			core::TimestampMs now_ms = 0;
		};

		/**
		 * @brief Common interface for all avoidance planning algorithms.
		 *
		 * Implementations must stay in the pure algorithm layer. They must not
		 * depend on DDS, DataReader/DataWriter, Simulator, PX4, or UI code.
		 */
		class IAvoidancePlanner
		{
		public:
			virtual ~IAvoidancePlanner() = default;

			virtual core::AvoidanceCommand plan(
				const AvoidancePlanningContext& context) = 0;

			virtual const char* name() const = 0;
		};

	} // namespace avoidance
} // namespace multi_uav
