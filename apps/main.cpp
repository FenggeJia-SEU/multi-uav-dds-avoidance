#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/core/Types.hpp"
#include "multi_uav/detection/CpaConflictDetector.hpp"

using multi_uav::communication::MockCommunication;
using multi_uav::core::ConflictResult;
using multi_uav::core::UavState;
using multi_uav::detection::CpaConflictDetector;

namespace
{

	/**
	 * @brief 创建测试用无人机状态。
	 */
	UavState makeState(
		unsigned int uav_id,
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
		state.timestamp_ms = 1000;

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
		double tolerance = 1.0e-6
	)
	{
		return std::abs(first - second) <= tolerance;
	}

	/**
	 * @brief 检查并打印单个测试场景结果。
	 */
	bool checkCase(
		const std::string& case_name,
		const ConflictResult& result,
		bool expected_conflict,
		double expected_tcpa_s,
		double expected_horizontal_m,
		double expected_vertical_m
	)
	{
		const bool passed =
			result.conflict == expected_conflict &&
			nearlyEqual(result.tcpa_s, expected_tcpa_s) &&
			nearlyEqual(
				result.horizontal_separation_m,
				expected_horizontal_m
			) &&
			nearlyEqual(
				result.vertical_separation_m,
				expected_vertical_m
			);

		std::cout
			<< (passed ? "[PASS] " : "[FAIL] ")
			<< case_name
			<< std::endl;

		std::cout
			<< "  Conflict: "
			<< (result.conflict ? "YES" : "NO")
			<< std::endl;

		std::cout
			<< "  TCPA: "
			<< result.tcpa_s
			<< " s"
			<< std::endl;

		std::cout
			<< "  3D DCPA: "
			<< result.dcpa_3d_m
			<< " m"
			<< std::endl;

		std::cout
			<< "  Horizontal separation: "
			<< result.horizontal_separation_m
			<< " m"
			<< std::endl;

		std::cout
			<< "  Vertical separation: "
			<< result.vertical_separation_m
			<< " m"
			<< std::endl
			<< std::endl;

		return passed;
	}

} // namespace

/**
 * @brief 验证Mock通信和CPA冲突检测的多个典型场景。
 *
 * @return 所有测试通过返回0，否则返回非0。
 */
int main()
{
	MockCommunication uav1_communication;
	MockCommunication uav2_communication;

	if (!uav1_communication.start(1) ||
		!uav2_communication.start(2))
	{
		std::cerr
			<< "Failed to start Mock communication."
			<< std::endl;

		std::cout << "Press Enter to exit..." << std::endl;
		std::cin.get();
		return 1;
	}

	CpaConflictDetector detector;
	bool all_passed = true;

	/*
	 * 场景1：相向飞行并正面相遇。
	 *
	 * 初始距离200米，相对接近速度20米每秒，
	 * 所以TCPA应为10秒，最近间隔应为0米。
	 */
	const UavState self_state = makeState(
		1,
		0.0, 0.0, 100.0,
		10.0, 0.0, 0.0
	);

	const UavState head_on_peer = makeState(
		2,
		200.0, 0.0, 100.0,
		-10.0, 0.0, 0.0
	);

	if (!uav2_communication.publishState(head_on_peer))
	{
		std::cerr
			<< "Failed to publish UAV 2 state."
			<< std::endl;

		all_passed = false;
	}
	else
	{
		const std::vector<UavState> received_states =
			uav1_communication.takeReceivedStates();

		if (received_states.size() != 1)
		{
			std::cerr
				<< "[FAIL] Unexpected received state count: "
				<< received_states.size()
				<< std::endl
				<< std::endl;

			all_passed = false;
		}
		else
		{
			const ConflictResult result =
				detector.detect(
					self_state,
					received_states.front()
				);

			all_passed =
				checkCase(
					"Head-on conflict",
					result,
					true,
					10.0,
					0.0,
					0.0
				) &&
				all_passed;
		}
	}

	/*
	 * 场景2：相向飞行，但在北向错开50米。
	 *
	 * TCPA仍为10秒，但水平间隔为50米，
	 * 超过20米阈值，因此不应判定为冲突。
	 */
	const UavState horizontal_miss_peer = makeState(
		2,
		200.0, 50.0, 100.0,
		-10.0, 0.0, 0.0
	);

	const ConflictResult horizontal_miss_result =
		detector.detect(
			self_state,
			horizontal_miss_peer
		);

	all_passed =
		checkCase(
			"Horizontal miss",
			horizontal_miss_result,
			false,
			10.0,
			50.0,
			0.0
		) &&
		all_passed;

	/*
	 * 场景3：两架无人机位置不同，但速度完全相同。
	 *
	 * 相对速度为0，间隔不会继续缩小。
	 */
	const UavState same_velocity_peer = makeState(
		2,
		100.0, 0.0, 100.0,
		10.0, 0.0, 0.0
	);

	const ConflictResult same_velocity_result =
		detector.detect(
			self_state,
			same_velocity_peer
		);

	all_passed =
		checkCase(
			"Same velocity",
			same_velocity_result,
			false,
			0.0,
			100.0,
			0.0
		) &&
		all_passed;

	/*
	 * 场景4：理论相遇时间为50秒，
	 * 但检测器只预测未来30秒。
	 *
	 * 到30秒时仍相距400米，因此当前窗口内无冲突。
	 * 当前实现中的TCPA表示预测窗口内的最近时刻，
	 * 所以输出30秒，而不是原始理论相遇时间50秒。
	 */
	const UavState outside_window_peer = makeState(
		2,
		1000.0, 0.0, 100.0,
		-10.0, 0.0, 0.0
	);

	const ConflictResult outside_window_result =
		detector.detect(
			self_state,
			outside_window_peer
		);

	all_passed =
		checkCase(
			"Outside lookahead window",
			outside_window_result,
			false,
			30.0,
			400.0,
			0.0
		) &&
		all_passed;

	uav1_communication.stop();
	uav2_communication.stop();

	if (all_passed)
	{
		std::cout
			<< "All communication and conflict detection tests passed."
			<< std::endl;
	}
	else
	{
		std::cerr
			<< "One or more tests failed."
			<< std::endl;
	}

	std::cout << "Press Enter to exit..." << std::endl;
	std::cin.get();

	return all_passed ? 0 : 2;
}