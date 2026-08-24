#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "multi_uav/core/Types.hpp"
#include "multi_uav/detection/CpaConflictDetector.hpp"

using multi_uav::core::ConflictResult;
using multi_uav::core::UavState;
using multi_uav::detection::CpaConflictDetector;

namespace
{

	/**
	 * @brief 创建冲突检测测试所需的无人机状态。
	 *
	 * 测试统一使用局部 ENU 坐标系：
	 * - east_m：向东位置，单位为米；
	 * - north_m：向北位置，单位为米；
	 * - up_m：向上位置，单位为米；
	 * - 三个速度分量的单位均为米每秒。
	 *
	 * @param uav_id 无人机唯一编号。
	 * @param east_m 东向位置。
	 * @param north_m 北向位置。
	 * @param up_m 垂直位置。
	 * @param east_mps 东向速度。
	 * @param north_mps 北向速度。
	 * @param up_mps 垂直速度。
	 * @return 构造完成的无人机状态。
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

		// 当前测试暂不验证状态新鲜度，统一使用相同时间戳。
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
	 * @brief 判断两个浮点数是否在允许误差范围内近似相等。
	 *
	 * CPA计算中包含平方根和浮点除法，不宜直接使用等号比较。
	 *
	 * @param actual 算法实际输出值。
	 * @param expected 测试预期值。
	 * @param tolerance 最大允许绝对误差。
	 * @return 在误差范围内返回true，否则返回false。
	 */
	bool nearlyEqual(
		double actual,
		double expected,
		double tolerance = 1.0e-6
	)
	{
		return std::abs(actual - expected) <= tolerance;
	}

	/**
	 * @brief 单个CPA冲突检测测试场景。
	 *
	 * 每个场景包括两架无人机的状态，以及算法应当输出的
	 * 冲突结论、TCPA、水平间隔和垂直间隔。
	 */
	struct TestCase
	{
		// 测试场景名称。
		std::string name;

		// 本机状态。
		UavState self;

		// 对方无人机状态。
		UavState peer;

		// 是否预期发生冲突。
		bool expected_conflict;

		// 预期到达最近点的时间，单位为秒。
		double expected_tcpa_s;

		// 预期最近点水平间隔，单位为米。
		double expected_horizontal_m;

		// 预期最近点垂直间隔，单位为米。
		double expected_vertical_m;
	};

	/**
	 * @brief 执行并检查一个CPA冲突检测测试场景。
	 *
	 * 除了检查冲突标志外，还同时检查无人机编号、TCPA、
	 * 水平间隔、垂直间隔和三维DCPA，防止算法只得到
	 * 正确的布尔结果但中间物理量计算错误。
	 *
	 * @param detector 待测试的CPA冲突检测器。
	 * @param test 测试场景及预期结果。
	 * @return 所有检查项均正确时返回true。
	 */
	bool runCase(
		const CpaConflictDetector& detector,
		const TestCase& test
	)
	{
		const ConflictResult result =
			detector.detect(test.self, test.peer);

		// 根据预期水平和垂直间隔计算预期三维DCPA。
		const double expected_dcpa_3d_m = std::sqrt(
			test.expected_horizontal_m *
			test.expected_horizontal_m +
			test.expected_vertical_m *
			test.expected_vertical_m
		);

		const bool passed =
			result.self_id == test.self.uav_id &&
			result.peer_id == test.peer.uav_id &&
			result.conflict == test.expected_conflict &&
			nearlyEqual(
				result.tcpa_s,
				test.expected_tcpa_s
			) &&
			nearlyEqual(
				result.horizontal_separation_m,
				test.expected_horizontal_m
			) &&
			nearlyEqual(
				result.vertical_separation_m,
				test.expected_vertical_m
			) &&
			nearlyEqual(
				result.dcpa_3d_m,
				expected_dcpa_3d_m
			);

		std::cout
			<< (passed ? "[PASS] " : "[FAIL] ")
			<< test.name
			<< std::endl;

		// 失败时打印完整计算结果，方便定位具体错误项。
		if (!passed)
		{
			std::cout
				<< "  self_id: "
				<< result.self_id
				<< std::endl
				<< "  peer_id: "
				<< result.peer_id
				<< std::endl
				<< "  conflict: "
				<< result.conflict
				<< std::endl
				<< "  tcpa_s: "
				<< result.tcpa_s
				<< std::endl
				<< "  horizontal_m: "
				<< result.horizontal_separation_m
				<< std::endl
				<< "  vertical_m: "
				<< result.vertical_separation_m
				<< std::endl
				<< "  dcpa_3d_m: "
				<< result.dcpa_3d_m
				<< std::endl;
		}

		return passed;
	}

} // namespace

/**
 * @brief 自动执行CPA冲突检测器的七个基础测试场景。
 *
 * 当前覆盖：
 * 1. 正面相向冲突；
 * 2. 水平错开、不发生冲突；
 * 3. 相同速度、相对位置不变；
 * 4. 理论冲突点位于预测时间窗口之外；
 * 5. 两架无人机交叉飞行；
 * 6. 后方无人机追越前方无人机；
 * 7. 水平相遇但垂直间隔满足安全要求。
 *
 * @return 所有场景通过返回0，否则返回1。
 */
int main()
{
	const CpaConflictDetector detector;

	/*
	 * 统一的本机状态：
	 * 位于(0, 0, 100)，以10 m/s沿东向飞行。
	 */
	const UavState self = makeState(
		1,
		0.0, 0.0, 100.0,
		10.0, 0.0, 0.0
	);

	const std::vector<TestCase> cases = {

		/*
		 * 场景1：正面相向冲突。
		 *
		 * 两机初始水平距离为200米，相对接近速度为20 m/s，
		 * 因此10秒后到达同一位置：
		 * TCPA=10秒，水平间隔=0米，垂直间隔=0米。
		 */
		{
				"Head-on conflict",
				self,
				makeState(
						2,
						200.0, 0.0, 100.0,
						-10.0, 0.0, 0.0
				),
				true,
				10.0,
				0.0,
				0.0
		},

		/*
		 * 场景2：水平方向错开。
		 *
		 * 两机东向位置和速度与场景1相同，但在北向相差50米。
		 * TCPA仍为10秒，最近水平间隔为50米，
		 * 超过20米安全阈值，因此不应判定为冲突。
		 */
		{
				"Horizontal miss",
				self,
				makeState(
						2,
						200.0, 50.0, 100.0,
						-10.0, 0.0, 0.0
				),
				false,
				10.0,
				50.0,
				0.0
		},

		/*
		 * 场景3：两机速度完全相同。
		 *
		 * 两机相对速度为0，初始水平间隔为100米，
		 * 后续间隔不会变化，因此TCPA取当前时刻0秒，
		 * 且不应判定为冲突。
		 */
		{
				"Same velocity",
				self,
				makeState(
						2,
						100.0, 0.0, 100.0,
						10.0, 0.0, 0.0
				),
				false,
				0.0,
				100.0,
				0.0
		},

		/*
		 * 场景4：冲突点位于预测窗口之外。
		 *
		 * 理论相遇时间为50秒，但检测器只预测未来30秒。
		 * 在30秒时两机仍相距400米，因此当前预测窗口内
		 * 不应判定为冲突，输出的TCPA应截断为30秒。
		 */
		{
				"Outside lookahead window",
				self,
				makeState(
						2,
						1000.0, 0.0, 100.0,
						-10.0, 0.0, 0.0
				),
				false,
				30.0,
				400.0,
				0.0
						},

		/*
		 * 场景5：两架无人机垂直交叉航路。
		 *
		 * 本机从南向北飞行，对方从西向东飞行。
		 * 两架无人机都将在10秒后到达坐标原点，
		 * 因此TCPA=10秒，水平和垂直间隔均为0米，
		 * 应判定为冲突。
		 */
		{
				"Crossing conflict",
				makeState(
						1,
						0.0, -100.0, 100.0,
						0.0, 10.0, 0.0
				),
				makeState(
						2,
						-100.0, 0.0, 100.0,
						10.0, 0.0, 0.0
				),
				true,
				10.0,
				0.0,
				0.0
		},

		/*
		 * 场景6：后方无人机追越前方无人机。
		 *
		 * 本机位于前方并以5 m/s向东飞行，
		 * 对方位于后方50米处并以10 m/s向东飞行。
		 * 相对接近速度为5 m/s，因此10秒后追上，
		 * 应判定为冲突。
		 */
		{
				"Overtaking conflict",
				makeState(
						1,
						0.0, 0.0, 100.0,
						5.0, 0.0, 0.0
				),
				makeState(
						2,
						-50.0, 0.0, 100.0,
						10.0, 0.0, 0.0
				),
				true,
				10.0,
				0.0,
				0.0
		},

		/*
		 * 场景7：水平相遇但垂直间隔安全。
		 *
		 * 两机将在10秒后到达相同的水平位置，
		 * 但双方始终保持25米垂直间隔。
		 * 该间隔超过10米垂直安全阈值，
		 * 因此不应判定为冲突。
		 */
		{
				"Safe vertical separation",
				makeState(
						1,
						0.0, 0.0, 100.0,
						10.0, 0.0, 0.0
				),
				makeState(
						2,
						200.0, 0.0, 125.0,
						-10.0, 0.0, 0.0
				),
				false,
				10.0,
				0.0,
				25.0
		}
	};

	int failed_count = 0;

	// 依次执行所有测试场景，并统计失败数量。
	for (const TestCase& test : cases)
	{
		if (!runCase(detector, test))
		{
			++failed_count;
		}
	}

	if (failed_count == 0)
	{
		std::cout
			<< "All 7 CPA detector tests passed."
			<< std::endl;

		return 0;
	}

	std::cerr
		<< failed_count
		<< " CPA detector test(s) failed."
		<< std::endl;

	return 1;
}