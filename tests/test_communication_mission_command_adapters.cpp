#include "multi_uav/application/CommunicationMissionCommandSink.hpp"
#include "multi_uav/application/CommunicationMissionCommandSource.hpp"
#include "multi_uav/communication/ICommunication.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;

	/**
	 * @brief 检查测试条件，并在失败时输出对应测试名称。
	 */
	bool check(bool condition, const std::string& name)
	{
		if (!condition)
		{
			std::cerr
				<< "[FAIL] "
				<< name
				<< std::endl;

			return false;
		}

		return true;
	}

	/**
	 * @brief 构造字段完整的任务生命周期控制指令。
	 */
	core::MissionCommand makeCommand(
		core::MissionCommandType command_type)
	{
		core::MissionCommand command;

		command.target_uav_id = 37;
		command.mission_id = 9001;
		command.sequence_number = 12;
		command.timestamp_ms = 1000;
		command.valid_until_ms = 5000;
		command.command_type = command_type;

		return command;
	}

	/**
	 * @brief 比较两条任务指令的全部业务字段。
	 */
	bool sameCommand(
		const core::MissionCommand& lhs,
		const core::MissionCommand& rhs)
	{
		return
			lhs.target_uav_id == rhs.target_uav_id &&
			lhs.mission_id == rhs.mission_id &&
			lhs.sequence_number == rhs.sequence_number &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.valid_until_ms == rhs.valid_until_ms &&
			lhs.command_type == rhs.command_type;
	}

	/**
	 * @brief 记录适配器调用参数的通信测试替身。
	 *
	 * 本测试只验证应用层适配器是否原样转发参数和返回值，
	 * 因此其他通信接口提供最小实现。
	 */
	class RecordingCommunication final :
		public communication::ICommunication
	{
	public:
		bool start(core::UavId) override
		{
			return true;
		}

		void stop() override
		{
		}

		bool publishState(
			const core::UavState&) override
		{
			return true;
		}

		std::vector<core::UavState>
			takeReceivedStates() override
		{
			return std::vector<core::UavState>();
		}

		bool publishCollisionAlert(
			const core::CollisionAlert&) override
		{
			return true;
		}

		std::vector<core::CollisionAlert>
			takeReceivedCollisionAlerts() override
		{
			return std::vector<core::CollisionAlert>();
		}

		// 记录发布次数、指令副本和原始引用地址。
		bool publishMissionCommand(
			const core::MissionCommand& command) override
		{
			++publish_calls;
			published_command = command;
			published_command_address = &command;
			return publish_result;
		}

		// 记录业务时钟和输出引用，并按测试配置返回结果。
		bool takeLatestMissionCommand(
			core::TimestampMs now_ms,
			core::MissionCommand& output_command) override
		{
			++take_calls;
			last_now_ms = now_ms;
			output_command_address = &output_command;

			if (!take_result)
			{
				return false;
			}

			output_command = command_to_return;
			return true;
		}

		bool publishSystemStatus(
			const core::SystemStatus&) override
		{
			return false;
		}

		std::vector<core::SystemStatus>
			takeReceivedSystemStatuses() override
		{
			return std::vector<core::SystemStatus>();
		}

		bool publishAvoidanceCommand(
			const core::AvoidanceCommand&) override
		{
			return true;
		}

		bool takeLatestAvoidanceCommand(
			core::AvoidanceCommand&) override
		{
			return false;
		}

		bool publish_result = true;
		bool take_result = false;

		int publish_calls = 0;
		int take_calls = 0;

		core::TimestampMs last_now_ms = 0;

		core::MissionCommand published_command;
		core::MissionCommand command_to_return;

		const core::MissionCommand*
			published_command_address = nullptr;

		core::MissionCommand*
			output_command_address = nullptr;
	};

	/**
	 * @brief 验证发布适配器原样转发成功结果和全部字段。
	 */
	bool testSinkForwardsSuccessfulPublish()
	{
		RecordingCommunication communication;
		application::CommunicationMissionCommandSink sink(
			communication);

		const core::MissionCommand command =
			makeCommand(core::MissionCommandType::START);

		const bool result = sink.publish(command);

		return
			check(result,
				"sink propagates successful publish result") &&
			check(communication.publish_calls == 1,
				"sink calls communication exactly once") &&
			check(sameCommand(
				communication.published_command,
				command),
				"sink forwards every command field") &&
			check(
				communication.published_command_address ==
				&command,
				"sink forwards the original command reference");
	}

	/**
	 * @brief 验证发布适配器原样返回通信层失败结果。
	 */
	bool testSinkPropagatesFailure()
	{
		RecordingCommunication communication;
		communication.publish_result = false;

		application::CommunicationMissionCommandSink sink(
			communication);

		const core::MissionCommand command =
			makeCommand(core::MissionCommandType::ABORT);

		return
			check(!sink.publish(command),
				"sink propagates failed publish result") &&
			check(communication.publish_calls == 1,
				"failed publish still calls communication once");
	}

	/**
	 * @brief 验证接收适配器原样转发时钟、输出引用和指令字段。
	 */
	bool testSourceForwardsSuccessfulTake()
	{
		RecordingCommunication communication;
		communication.take_result = true;
		communication.command_to_return =
			makeCommand(core::MissionCommandType::RESUME);

		application::CommunicationMissionCommandSource source(
			communication);

		core::MissionCommand output;
		const core::TimestampMs now_ms = 3456;

		const bool result =
			source.takeLatest(now_ms, output);

		return
			check(result,
				"source propagates successful take result") &&
			check(communication.take_calls == 1,
				"source calls communication exactly once") &&
			check(communication.last_now_ms == now_ms,
				"source forwards now_ms unchanged") &&
			check(
				communication.output_command_address ==
				&output,
				"source forwards the original output reference") &&
			check(sameCommand(
				output,
				communication.command_to_return),
				"source returns every command field");
	}

	/**
	 * @brief 验证没有可用指令时返回 false，且不修改输出对象。
	 */
	bool testSourcePropagatesNoCommand()
	{
		RecordingCommunication communication;
		communication.take_result = false;

		application::CommunicationMissionCommandSource source(
			communication);

		core::MissionCommand output =
			makeCommand(core::MissionCommandType::PAUSE);

		const core::MissionCommand output_before = output;
		const core::TimestampMs now_ms = 4567;

		const bool result =
			source.takeLatest(now_ms, output);

		return
			check(!result,
				"source propagates no-command result") &&
			check(communication.take_calls == 1,
				"empty take calls communication exactly once") &&
			check(communication.last_now_ms == now_ms,
				"empty take forwards now_ms unchanged") &&
			check(sameCommand(output, output_before),
				"empty take leaves output unchanged");
	}

} // namespace


/**
 * @brief 运行任务指令发布与接收适配器单元测试。
 */
int main()
{
	bool ok = true;

	ok = testSinkForwardsSuccessfulPublish() && ok;
	ok = testSinkPropagatesFailure() && ok;
	ok = testSourceForwardsSuccessfulTake() && ok;
	ok = testSourcePropagatesNoCommand() && ok;

	if (!ok)
	{
		return 1;
	}

	std::cout
		<< "[PASS] Communication mission command adapter tests"
		<< std::endl;

	return 0;
}