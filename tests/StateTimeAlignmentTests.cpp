#include <cmath>
#include <iostream>

#include "multi_uav/detection/ConstantVelocityStateProjector.hpp"

using multi_uav::core::TimestampMs;
using multi_uav::core::UavState;
using multi_uav::detection::ConstantVelocityStateProjector;
using multi_uav::detection::StateProjectionStatus;

namespace
{

	/**
	 * @brief 创建时间对齐测试使用的无人机状态。
	 */
	UavState makeState(
		unsigned int uav_id,
		TimestampMs timestamp_ms,
		double east_m,
		double north_m,
		double up_m,
		double east_mps,
		double north_mps,
		double up_mps
	)
	{
		UavState state;

		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;

		state.position.east_m = east_m;
		state.position.north_m = north_m;
		state.position.up_m = up_m;

		state.velocity.east_mps = east_mps;
		state.velocity.north_mps = north_mps;
		state.velocity.up_mps = up_mps;

		return state;
	}

	/**
	 * @brief 判断两个浮点数是否近似相等。
	 */
	bool nearlyEqual(
		double first,
		double second,
		double tolerance = 1.0e-9
	)
	{
		return std::abs(first - second) <= tolerance;
	}

	/**
	 * @brief 输出单个测试场景结果。
	 */
	bool checkCase(
		const char* case_name,
		bool passed,
		int& passed_count
	)
	{
		std::cout
			<< (passed ? "[PASS] " : "[FAIL] ")
			<< case_name
			<< std::endl;

		if (passed)
		{
			++passed_count;
		}

		return passed;
	}

} // namespace

int main()
{
	ConstantVelocityStateProjector projector;

	bool all_passed = true;
	int passed_count = 0;

	/*
	 * 场景1：原状态已经位于目标时刻。
	 * 输出应与输入完全一致。
	 */
	{
		const UavState source = makeState(
			1, 1000,
			10.0, 20.0, 30.0,
			1.0, 2.0, 3.0
		);

		UavState projected;

		const StateProjectionStatus status =
			projector.projectTo(
				source,
				1000,
				projected
			);

		const bool passed =
			status ==
			StateProjectionStatus::AlreadyAligned &&
			projected.uav_id == 1 &&
			projected.timestamp_ms == 1000 &&
			nearlyEqual(
				projected.position.east_m,
				10.0
			) &&
			nearlyEqual(
				projected.position.north_m,
				20.0
			) &&
			nearlyEqual(
				projected.position.up_m,
				30.0
			);

		all_passed =
			checkCase(
				"Already aligned state remains unchanged",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景2：将状态向前投影0.5秒。
	 *
	 * 初始位置为(1, 2, 3)，速度为(10, -4, 2)，
	 * 所以目标位置应为(6, 0, 4)。
	 */
	{
		const UavState source = makeState(
			2, 1000,
			1.0, 2.0, 3.0,
			10.0, -4.0, 2.0
		);

		UavState projected;

		const StateProjectionStatus status =
			projector.projectTo(
				source,
				1500,
				projected
			);

		const bool passed =
			status ==
			StateProjectionStatus::Projected &&
			projected.uav_id == 2 &&
			projected.timestamp_ms == 1500 &&
			nearlyEqual(
				projected.position.east_m,
				6.0
			) &&
			nearlyEqual(
				projected.position.north_m,
				0.0
			) &&
			nearlyEqual(
				projected.position.up_m,
				4.0
			) &&
			nearlyEqual(
				projected.velocity.east_mps,
				10.0
			) &&
			nearlyEqual(
				projected.velocity.north_mps,
				-4.0
			) &&
			nearlyEqual(
				projected.velocity.up_mps,
				2.0
			);

		all_passed =
			checkCase(
				"Three-dimensional forward projection",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景3：静止无人机向未来投影。
	 * 时间戳应更新，但位置不能发生变化。
	 */
	{
		const UavState source = makeState(
			3, 1000,
			50.0, 60.0, 70.0,
			0.0, 0.0, 0.0
		);

		UavState projected;

		const StateProjectionStatus status =
			projector.projectTo(
				source,
				4000,
				projected
			);

		const bool passed =
			status ==
			StateProjectionStatus::Projected &&
			projected.timestamp_ms == 4000 &&
			nearlyEqual(
				projected.position.east_m,
				50.0
			) &&
			nearlyEqual(
				projected.position.north_m,
				60.0
			) &&
			nearlyEqual(
				projected.position.up_m,
				70.0
			);

		all_passed =
			checkCase(
				"Stationary state keeps its position",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景4：目标时间早于原状态时间。
	 * 应拒绝反向投影，并保持输出参数不变。
	 */
	{
		const UavState source = makeState(
			4, 2000,
			10.0, 20.0, 30.0,
			1.0, 1.0, 1.0
		);

		UavState projected = makeState(
			99, 9999,
			-1.0, -2.0, -3.0,
			0.0, 0.0, 0.0
		);

		const StateProjectionStatus status =
			projector.projectTo(
				source,
				1999,
				projected
			);

		const bool passed =
			status ==
			StateProjectionStatus::TargetBeforeState &&
			projected.uav_id == 99 &&
			projected.timestamp_ms == 9999 &&
			nearlyEqual(
				projected.position.east_m,
				-1.0
			) &&
			nearlyEqual(
				projected.position.north_m,
				-2.0
			) &&
			nearlyEqual(
				projected.position.up_m,
				-3.0
			);

		all_passed =
			checkCase(
				"Backward projection is rejected",
				passed,
				passed_count
			) &&
			all_passed;
	}

	if (all_passed)
	{
		std::cout
			<< "All "
			<< passed_count
			<< " state time alignment tests passed."
			<< std::endl;

		return 0;
	}

	std::cerr
		<< "One or more state time alignment tests failed."
		<< std::endl;

	return 1;
}