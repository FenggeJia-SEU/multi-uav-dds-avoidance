#include "multi_uav/communication/ZrddsCommunication.hpp"

#include <mutex>
#include <utility>
#include <map>
#include <cstdint>
#include <cmath>
#include <limits>

#include "DomainParticipantFactory.h"
#include "DomainParticipant.h"
#include "DefaultQos.h"
#include "Publisher.h"
#include "Subscriber.h"
#include "Topic.h"
#include "DataWriter.h"
#include "DataReader.h"
#include "ZRDDSCppWrapper.h"
#include "DataReaderListener.h"

#include "UavState.h"
#include "UavStateTypeSupport.h"
#include "UavStateDataWriter.h"
#include "UavStateDataReader.h"

#include "AvoidanceCommand.h"
#include "AvoidanceCommandTypeSupport.h"
#include "AvoidanceCommandDataWriter.h"
#include "AvoidanceCommandDataReader.h"

#include "CollisionAlert.h"
#include "CollisionAlertTypeSupport.h"
#include "CollisionAlertDataWriter.h"
#include "CollisionAlertDataReader.h"

#include "MissionCommand.h"
#include "MissionCommandTypeSupport.h"
#include "MissionCommandDataWriter.h"
#include "MissionCommandDataReader.h"

#include "FormationCommand.h"
#include "FormationCommandTypeSupport.h"
#include "FormationCommandDataWriter.h"
#include "FormationCommandDataReader.h"
#include "multi_uav/communication/FormationCommandInbox.hpp"

#include "EnvironmentMap.h"
#include "EnvironmentMapTypeSupport.h"
#include "EnvironmentMapDataWriter.h"
#include "EnvironmentMapDataReader.h"
#include "multi_uav/communication/EnvironmentMapInbox.hpp"

#include "ObjectDetection.h"
#include "ObjectDetectionTypeSupport.h"
#include "ObjectDetectionDataWriter.h"
#include "ObjectDetectionDataReader.h"
#include "multi_uav/communication/ObjectDetectionInbox.hpp"

#include "SystemStatus.h"
#include "SystemStatusTypeSupport.h"
#include "SystemStatusDataWriter.h"
#include "SystemStatusDataReader.h"

namespace
{
	// 当前阶段暂时使用独立的 DDS Domain。
	// 后续应迁移到统一配置，而不是永久硬编码。
	const DDS::DomainId_t kDomainId = 80;

	// 项目统一 UAV_STATE Topic。
	const char* const kUavStateTopic = "UAV_STATE";
	// Project-wide DDS Topic for avoidance velocity commands.
	const char* const kAvoidanceCommandTopic = "AVOIDANCE_COMMAND";

	// AVOIDANCE_COMMAND 按 10 Hz 控制周期持续更新。
	const int kAvoidanceCommandUpdatePeriodMs = 100;

	// 连续三个控制周期没有新指令时触发 Deadline 超时。
	const int kAvoidanceCommandDeadlineMs =
		3 * kAvoidanceCommandUpdatePeriodMs;

	// 指令超过三个控制周期后不再具有执行价值。
	const int kAvoidanceCommandLifespanMs =
		3 * kAvoidanceCommandUpdatePeriodMs;

	// 连续十五个控制周期无法确认发布者存活时判定节点失联。
	const int kAvoidanceCommandLivelinessLeaseMs =
		15 * kAvoidanceCommandUpdatePeriodMs;

	// 项目统一使用的碰撞告警 Topic。
	const char* const kCollisionAlertTopic = "COLLISION_ALERT";

	// 项目统一使用的任务生命周期控制 Topic。
	const char* const kMissionCommandTopic = "MISSION_COMMAND";

	// 项目统一使用的系统运行状态 Topic。
	const char* const kSystemStatusTopic = "SYSTEM_STATUS";

	// 任务指令最长保留五秒，过期后由 DDS 和应用层共同过滤。
	const int kMissionCommandLifespanMs = 5000;

	// 五秒内无法确认发布者存活时判定任务指令发布节点失联。
	const int kMissionCommandLivelinessLeaseMs = 5000;

	// UAV_STATE normal update period is 100 ms (10 Hz).
	const int kUavStateUpdatePeriodMs = 100;

	// SYSTEM_STATUS 按 1 Hz 周期发布系统健康快照。
	const int kSystemStatusUpdatePeriodMs = 1000;

	// 连续三个发布周期未更新时触发 Deadline 超时。
	const int kSystemStatusDeadlineMs =
		3 * kSystemStatusUpdatePeriodMs;

	// 超过五个发布周期的旧状态不再交付给接收端。
	const int kSystemStatusLifespanMs =
		5 * kSystemStatusUpdatePeriodMs;

	// 五秒内没有发布者活跃迹象时认为监控发布节点离线。
	const int kSystemStatusLivelinessLeaseMs =
		5 * kSystemStatusUpdatePeriodMs;

	// Trigger Deadline anomaly after about 3 normal update periods
	// without a new state.
	const int kUavStateDeadlineMs =
		3 * kUavStateUpdatePeriodMs;

	// States older than about 5 normal update periods are considered expired.
	const int kUavStateLifespanMs =
		5 * kUavStateUpdatePeriodMs;

	// Consider Writer liveliness lost after about 15 normal update periods
	// without confirmed liveliness.
	const int kUavStateLivelinessLeaseMs =
		15 * kUavStateUpdatePeriodMs;

	// COLLISION_ALERT 按 10 Hz 检测周期持续更新。
	const int kCollisionAlertUpdatePeriodMs = 100;

	// 连续三个更新周期未收到告警时触发 Deadline 超时。
	const int kCollisionAlertDeadlineMs =
		3 * kCollisionAlertUpdatePeriodMs;

	// 超过五个更新周期的旧告警不再参与业务处理。
	const int kCollisionAlertLifespanMs =
		5 * kCollisionAlertUpdatePeriodMs;

	// 用于检测碰撞告警发布节点失联。
	const int kCollisionAlertLivelinessLeaseMs =
		15 * kCollisionAlertUpdatePeriodMs;

	/**
	 * @brief Convert milliseconds to DDS Duration_t.
	 */

    std::int64_t diagnosticDurationMs(const DDS::Duration_t& duration)
    {
        if (duration.sec < 0 || duration.sec >= 0x7fffffff || duration.nanosec >= 1000000000)
            return -1;
        return static_cast<std::int64_t>(duration.sec) * 1000 + duration.nanosec / 1000000;
    }

    template<class Qos>
    multi_uav::communication::EndpointQosProfile diagnosticProfile(const Qos& qos)
    {
        multi_uav::communication::EndpointQosProfile profile;
        profile.reliability = qos.reliability.kind == DDS::RELIABLE_RELIABILITY_QOS
            ? "RELIABLE" : "BEST_EFFORT";
        profile.durability = qos.durability.kind == DDS::VOLATILE_DURABILITY_QOS
            ? "VOLATILE" : "NON_VOLATILE";
        profile.history = qos.history.kind == DDS::KEEP_LAST_HISTORY_QOS ? "KEEP_LAST" : "KEEP_ALL";
        profile.history_depth = qos.history.depth;
        profile.deadline_ms = diagnosticDurationMs(qos.deadline.period);
        profile.liveliness = qos.liveliness.kind == DDS::AUTOMATIC_LIVELINESS_QOS
            ? "AUTOMATIC" : "MANUAL";
        profile.lease_ms = diagnosticDurationMs(qos.liveliness.lease_duration);
        return profile;
    }

    multi_uav::communication::EndpointQosProfile diagnosticWriterProfile(const DDS::DataWriterQos& qos)
    {
        auto profile = diagnosticProfile(qos);
        profile.lifespan_ms = diagnosticDurationMs(qos.lifespan.duration);
        return profile;
    }

	DDS::Duration_t durationFromMs(int milliseconds)
	{
		DDS::Duration_t duration;
		duration.sec = milliseconds / 1000;
		duration.nanosec =
			(milliseconds % 1000) * 1000000;
		return duration;
	}

	void incrementSaturated(std::uint64_t& value)
	{
		if (value < std::numeric_limits<std::uint64_t>::max())
		{
			++value;
		}
	}

	void addSaturated(
		std::uint64_t& value,
		std::uint64_t increment)
	{
		const std::uint64_t maximum =
			std::numeric_limits<std::uint64_t>::max();

		if (increment > maximum - value)
		{
			value = maximum;
		}
		else
		{
			value += increment;
		}
	}

	std::uint64_t changeMagnitude(int value)
	{
		const std::int64_t wide_value = value;
		return static_cast<std::uint64_t>(
			wide_value < 0 ? -wide_value : wide_value);
	}

	bool isValidReceivedState(const multi_uav::core::UavState& state)
	{
		return state.uav_id != 0 &&
			std::isfinite(state.position.east_m) &&
			std::isfinite(state.position.north_m) &&
			std::isfinite(state.position.up_m) &&
			std::isfinite(state.velocity.east_mps) &&
			std::isfinite(state.velocity.north_mps) &&
			std::isfinite(state.velocity.up_mps);
	}
}

namespace multi_uav
{
	namespace communication
	{

		/**
		 * @brief ZrddsCommunication 的 PImpl。
		 *
		 * 所有 ZRDDS 对象均隐藏在该实现中，
		 * 避免公共头文件直接依赖 ZRDDS SDK。
		 */
		struct ZrddsCommunication::Impl
		{
			/**
			 * @brief UAV_STATE 数据接收监听器。
			 *
			 * ZRDDS DataReader 收到数据后调用：
			 *
			 * on_data_available()
			 *     ↓
			 * take()
			 *     ↓
			 * 转换为 core::UavState
			 *     ↓
			 * 放入 received_states
			 */
			struct Listener : public DDS::DataReaderListener
			{
				Impl* owner;

				explicit Listener(Impl* owner_ptr)
					: owner(owner_ptr)
				{
				}

				void on_requested_deadline_missed(
					DDS::DataReader*,
					const DDS::RequestedDeadlineMissedStatus& status) override
				{
					if (owner == nullptr)
					{
						return;
					}

					std::lock_guard<std::mutex> callback_lock(
						owner->state_callback_mutex);

					if (owner->state_callbacks_stopping)
					{
						return;
					}

					owner->recordDeadlineMiss(
						CommunicationTopic::UAV_STATE,
						status.total_count_change);
				}

				void on_liveliness_changed(
					DDS::DataReader*,
					const DDS::LivelinessChangedStatus& status) override
				{
					if (owner == nullptr)
					{
						return;
					}

					std::lock_guard<std::mutex> callback_lock(
						owner->state_callback_mutex);

					if (owner->state_callbacks_stopping)
					{
						return;
					}

					owner->recordLivelinessChange(
						CommunicationTopic::UAV_STATE,
						status.alive_count,
						status.not_alive_count,
						status.alive_count_change,
						status.not_alive_count_change);
				}

				void on_data_available(
					DDS::DataReader* reader) override
				{
					if (owner == nullptr)
					{
						return;
					}

					std::lock_guard<std::mutex> callback_lock(
						owner->state_callback_mutex);

					if (owner->state_callbacks_stopping)
					{
						return;
					}

					// 将通用 DataReader 转换成 UavState 专用 Reader。
					::UavStateDataReader* state_reader =
						dynamic_cast<::UavStateDataReader*>(reader);

					if (state_reader == nullptr)
					{
						return;
					}

					::UavStateSeq data_values;
					DDS::SampleInfoSeq sample_infos;

					DDS::ReturnCode_t rtn =
						state_reader->take(
							data_values,
							sample_infos,
							LENGTH_UNLIMITED,
							DDS::ANY_SAMPLE_STATE,
							DDS::ANY_VIEW_STATE,
							DDS::ANY_INSTANCE_STATE);

					if (rtn != DDS::RETCODE_OK)
					{
						return;
					}

					{
						std::lock_guard<std::mutex> lock(
							owner->queue_mutex);

						for (unsigned int i = 0;
							i < sample_infos.length();
							++i)
						{
							// 只处理有效数据。
							if (!sample_infos[i].valid_data)
							{
								continue;
							}

							const ::UavState& dds_state =
								data_values[i];
							owner->diagnostics.sample(CommunicationTopic::UAV_STATE,
								dds_state.timestamp_ms, diagnosticsWallClockMs());

							// 当前节点只接收其他无人机的状态，
                            // 避免 DDS 将本机 Writer 发布的数据回送给本机 Reader。
							if (dds_state.uav_id == owner->local_uav_id)
							{
								continue;
							}

							// ZRDDS UavState
							//        ↓
							// multi_uav::core::UavState
							core::UavState state;

							state.uav_id =
								dds_state.uav_id;

							state.timestamp_ms =
								dds_state.timestamp_ms;

							state.position.east_m =
								dds_state.position.east_m;

							state.position.north_m =
								dds_state.position.north_m;

							state.position.up_m =
								dds_state.position.up_m;

							state.velocity.east_mps =
								dds_state.velocity.east_mps;

							state.velocity.north_mps =
								dds_state.velocity.north_mps;

							state.velocity.up_mps =
								dds_state.velocity.up_mps;

							if (!isValidReceivedState(state))
							{
								incrementSaturated(owner->
									pending_state_receive_statistics.invalid_state_count);
								continue;
							}

							auto last_timestamp =
								owner->last_received_timestamps.find(state.uav_id);

							if (last_timestamp == owner->last_received_timestamps.end() ||
								state.timestamp_ms > last_timestamp->second)
							{
								owner->last_received_timestamps[state.uav_id] =
									state.timestamp_ms;

								owner->latest_received_states[state.uav_id] = state;
								incrementSaturated(owner->
									pending_state_receive_statistics.accepted_state_count);
							}
							else if (state.timestamp_ms == last_timestamp->second)
							{
								incrementSaturated(owner->
									pending_state_receive_statistics.duplicate_state_count);
							}
							else
							{
								incrementSaturated(owner->
									pending_state_receive_statistics.out_of_order_state_count);
							}
						}
					}

					// ZRDDS take() 使用 loan 机制时，
					// 必须归还 loan。
					state_reader->return_loan(
						data_values,
						sample_infos);
				}
			};

			/**
             * @brief 接收并缓存本节点最新的碰撞告警。
             */
			struct CollisionAlertListener :
				public DDS::DataReaderListener
			{
				Impl* owner;

				explicit CollisionAlertListener(Impl* owner_ptr)
					: owner(owner_ptr)
				{
				}

				void on_data_available(
					DDS::DataReader* reader) override
				{
					if (owner == nullptr)
					{
						return;
					}

					std::lock_guard<std::mutex> callback_lock(
						owner->collision_alert_callback_mutex);

					if (owner->collision_alert_callbacks_stopping)
					{
						return;
					}

					::CollisionAlertDataReader* alert_reader =
						dynamic_cast<::CollisionAlertDataReader*>(
							reader);

					if (alert_reader == nullptr)
					{
						return;
					}

					::CollisionAlertSeq data_values;
					DDS::SampleInfoSeq sample_infos;

					const DDS::ReturnCode_t rtn =
						alert_reader->take(
							data_values,
							sample_infos,
							LENGTH_UNLIMITED,
							DDS::ANY_SAMPLE_STATE,
							DDS::ANY_VIEW_STATE,
							DDS::ANY_INSTANCE_STATE);

					if (rtn != DDS::RETCODE_OK)
					{
						return;
					}

					{
						std::lock_guard<std::mutex> lock(
							owner->collision_alert_mutex);

						for (unsigned int i = 0;
							i < sample_infos.length();
							++i)
						{
							if (!sample_infos[i].valid_data)
							{
								continue;
							}

							const ::CollisionAlert& dds_alert =
								data_values[i];
							owner->diagnostics.sample(CommunicationTopic::COLLISION_ALERT,
								dds_alert.alert_timestamp_ms, diagnosticsWallClockMs());

							if (dds_alert.self_id == 0 ||
								dds_alert.peer_id == 0 ||
								dds_alert.self_id ==
								dds_alert.peer_id)
							{
								continue;
							}

							core::CollisionRiskLevel risk_level;

							switch (dds_alert.risk_level)
							{
							case COLLISION_RISK_NONE:
								risk_level =
									core::CollisionRiskLevel::NONE;
								break;

							case COLLISION_RISK_WARNING:
								risk_level =
									core::CollisionRiskLevel::WARNING;
								break;

							case COLLISION_RISK_CRITICAL:
								risk_level =
									core::CollisionRiskLevel::CRITICAL;
								break;

							default:
								continue;
							}

							// active 与风险等级必须保持一致。
							if ((!dds_alert.active &&
								risk_level !=
								core::CollisionRiskLevel::NONE) ||
								(dds_alert.active &&
									risk_level ==
									core::CollisionRiskLevel::NONE))
							{
								continue;
							}

							core::CollisionAlert alert;

							alert.self_id = dds_alert.self_id;
							alert.peer_id = dds_alert.peer_id;
							alert.sequence_number =
								dds_alert.sequence_number;
							alert.alert_timestamp_ms =
								dds_alert.alert_timestamp_ms;
							alert.self_state_timestamp_ms =
								dds_alert.self_state_timestamp_ms;
							alert.peer_state_timestamp_ms =
								dds_alert.peer_state_timestamp_ms;
							alert.active =
								dds_alert.active != 0;
							alert.risk_level = risk_level;
							alert.tcpa_s = dds_alert.tcpa_s;
							alert.dcpa_3d_m =
								dds_alert.dcpa_3d_m;
							alert.horizontal_separation_m =
								dds_alert.horizontal_separation_m;
							alert.vertical_separation_m =
								dds_alert.vertical_separation_m;

							const std::pair<core::UavId, core::UavId>
								observed_key(
								alert.self_id,
								alert.peer_id);

							auto observed_sequence =
								owner->last_observed_collision_alert_sequences.find(
									observed_key);

							if (observed_sequence ==
								owner->last_observed_collision_alert_sequences.end() ||
								alert.sequence_number >
								observed_sequence->second)
							{
								owner->last_observed_collision_alert_sequences[
									observed_key] = alert.sequence_number;
								owner->latest_observed_collision_alerts[
									observed_key] = alert;
							}

							// 普通飞行节点仍只消费以本机为 self_id 的告警。
							if (alert.self_id != owner->local_uav_id)
							{
								continue;
							}

							auto last_sequence =
								owner->last_collision_alert_sequences.find(
									alert.peer_id);

							if (last_sequence !=
								owner->last_collision_alert_sequences.end() &&
								alert.sequence_number <=
								last_sequence->second)
							{
								continue;
							}

							owner->last_collision_alert_sequences[
								alert.peer_id] =
								alert.sequence_number;

								owner->latest_collision_alerts[
									alert.peer_id] = alert;
						}
					}

					alert_reader->return_loan(
						data_values,
						sample_infos);
				}
			};

			/**
             * @brief 接收并缓存适用于本节点的最新任务指令。
             */
			struct MissionCommandListener :
				public DDS::DataReaderListener
			{
				Impl* owner;

				explicit MissionCommandListener(Impl* owner_ptr)
					: owner(owner_ptr)
				{
				}

				void on_data_available(
					DDS::DataReader* reader) override
				{
					if (owner == nullptr)
					{
						return;
					}

					// 保证回调结束后才能销毁对应 DataReader。
					std::lock_guard<std::mutex> callback_lock(
						owner->mission_command_callback_mutex);

					if (owner->mission_command_callbacks_stopping)
					{
						return;
					}

					::MissionCommandDataReader* command_reader =
						dynamic_cast<::MissionCommandDataReader*>(
							reader);

					if (command_reader == nullptr)
					{
						return;
					}

					::MissionCommandSeq data_values;
					DDS::SampleInfoSeq sample_infos;

					const DDS::ReturnCode_t rtn =
						command_reader->take(
							data_values,
							sample_infos,
							LENGTH_UNLIMITED,
							DDS::ANY_SAMPLE_STATE,
							DDS::ANY_VIEW_STATE,
							DDS::ANY_INSTANCE_STATE);

					if (rtn != DDS::RETCODE_OK)
					{
						return;
					}

					{
						std::lock_guard<std::mutex> lock(
							owner->mission_command_mutex);

						for (unsigned int i = 0;
							i < sample_infos.length();
							++i)
						{
							if (!sample_infos[i].valid_data)
							{
								continue;
							}

							const ::MissionCommand& dds_command =
								data_values[i];
							owner->diagnostics.sample(CommunicationTopic::MISSION_COMMAND,
								dds_command.timestamp_ms, diagnosticsWallClockMs());

							// target_uav_id 为 0 表示广播，
							// 否则必须明确发送给本机。
							if (dds_command.target_uav_id != 0 &&
								dds_command.target_uav_id !=
								owner->local_uav_id)
							{
								continue;
							}

							if (dds_command.mission_id == 0 ||
								dds_command.sequence_number == 0 ||
								dds_command.valid_until_ms <=
								dds_command.timestamp_ms)
							{
								continue;
							}

							core::MissionCommandType command_type;

							switch (dds_command.command_type)
							{
							case MISSION_COMMAND_START:
								command_type =
									core::MissionCommandType::START;
								break;

							case MISSION_COMMAND_PAUSE:
								command_type =
									core::MissionCommandType::PAUSE;
								break;

							case MISSION_COMMAND_RESUME:
								command_type =
									core::MissionCommandType::RESUME;
								break;

							case MISSION_COMMAND_ABORT:
								command_type =
									core::MissionCommandType::ABORT;
								break;

							case MISSION_COMMAND_RETURN_HOME:
								command_type =
									core::MissionCommandType::RETURN_HOME;
								break;

							case MISSION_COMMAND_NONE:
							default:
								continue;
							}

							if (owner->has_mission_command_sequence &&
								dds_command.sequence_number <=
								owner->last_mission_command_sequence)
							{
								continue;
							}

							core::MissionCommand command;

							command.target_uav_id =
								dds_command.target_uav_id;
							command.mission_id =
								dds_command.mission_id;
							command.sequence_number =
								dds_command.sequence_number;
							command.timestamp_ms =
								dds_command.timestamp_ms;
							command.valid_until_ms =
								dds_command.valid_until_ms;
							command.command_type = command_type;

							owner->latest_mission_command = command;
							owner->last_mission_command_sequence =
								command.sequence_number;
							owner->has_mission_command_sequence = true;
							owner->has_pending_mission_command = true;
						}
					}

					command_reader->return_loan(
						data_values,
						sample_infos);
				}
			};

			/**
             * @brief 接收并缓存每个发布节点的最新系统运行状态。
             */
			struct SystemStatusListener :
				public DDS::DataReaderListener
			{
				Impl* owner;

				explicit SystemStatusListener(Impl* owner_ptr)
					: owner(owner_ptr)
				{
				}

				void on_requested_deadline_missed(
					DDS::DataReader*,
					const DDS::RequestedDeadlineMissedStatus& status) override
				{
					if (owner == nullptr)
					{
						return;
					}

					std::lock_guard<std::mutex> callback_lock(
						owner->system_status_callback_mutex);

					if (owner->system_status_callbacks_stopping)
					{
						return;
					}

					owner->recordDeadlineMiss(
						CommunicationTopic::SYSTEM_STATUS,
						status.total_count_change);
				}

				void on_liveliness_changed(
					DDS::DataReader*,
					const DDS::LivelinessChangedStatus& status) override
				{
					if (owner == nullptr)
					{
						return;
					}

					std::lock_guard<std::mutex> callback_lock(
						owner->system_status_callback_mutex);

					if (owner->system_status_callbacks_stopping)
					{
						return;
					}

					owner->recordLivelinessChange(
						CommunicationTopic::SYSTEM_STATUS,
						status.alive_count,
						status.not_alive_count,
						status.alive_count_change,
						status.not_alive_count_change);
				}

				void on_data_available(
					DDS::DataReader* reader) override
				{
					if (owner == nullptr)
					{
						return;
					}

					// 保证回调结束后才能销毁对应 DataReader。
					std::lock_guard<std::mutex> callback_lock(
						owner->system_status_callback_mutex);

					if (owner->system_status_callbacks_stopping)
					{
						return;
					}

					::SystemStatusDataReader* status_reader =
						dynamic_cast<::SystemStatusDataReader*>(
							reader);

					if (status_reader == nullptr)
					{
						return;
					}

					::SystemStatusSeq data_values;
					DDS::SampleInfoSeq sample_infos;

					const DDS::ReturnCode_t rtn =
						status_reader->take(
							data_values,
							sample_infos,
							LENGTH_UNLIMITED,
							DDS::ANY_SAMPLE_STATE,
							DDS::ANY_VIEW_STATE,
							DDS::ANY_INSTANCE_STATE);

					if (rtn != DDS::RETCODE_OK)
					{
						return;
					}

					{
						std::lock_guard<std::mutex> lock(
							owner->system_status_mutex);

						for (unsigned int i = 0;
							i < sample_infos.length();
							++i)
						{
							if (!sample_infos[i].valid_data)
							{
								continue;
							}

							const ::SystemStatus& dds_status =
								data_values[i];
							owner->diagnostics.sample(CommunicationTopic::SYSTEM_STATUS,
								dds_status.timestamp_ms, diagnosticsWallClockMs());

							if (dds_status.reporter_id == 0)
							{
								continue;
							}

							core::SystemHealthLevel health_level;

							switch (dds_status.health_level)
							{
							case SYSTEM_HEALTH_UNKNOWN:
								health_level =
									core::SystemHealthLevel::UNKNOWN;
								break;

							case SYSTEM_HEALTH_HEALTHY:
								health_level =
									core::SystemHealthLevel::HEALTHY;
								break;

							case SYSTEM_HEALTH_DEGRADED:
								health_level =
									core::SystemHealthLevel::DEGRADED;
								break;

							case SYSTEM_HEALTH_CRITICAL:
								health_level =
									core::SystemHealthLevel::CRITICAL;
								break;

							default:
								continue;
							}

							if (!std::isfinite(
								dds_status.max_compute_time_ms) ||
								dds_status.max_compute_time_ms < 0.0)
							{
								continue;
							}

							auto last_sequence =
								owner->last_system_status_sequences.find(
									dds_status.reporter_id);

							if (last_sequence !=
								owner->last_system_status_sequences.end() &&
								dds_status.sequence_number <=
								last_sequence->second)
							{
								continue;
							}

							core::SystemStatus status;

							status.reporter_id =
								dds_status.reporter_id;
							status.sequence_number =
								dds_status.sequence_number;
							status.timestamp_ms =
								dds_status.timestamp_ms;
							status.health_level =
								health_level;
							status.experiment_running =
								dds_status.experiment_running != 0;
							status.communication_healthy =
								dds_status.communication_healthy != 0;
							status.active_uav_count =
								dds_status.active_uav_count;
							status.stale_uav_count =
								dds_status.stale_uav_count;
							status.dropped_state_count =
								dds_status.dropped_state_count;
							status.max_state_age_ms =
								dds_status.max_state_age_ms;
							status.max_compute_time_ms =
								dds_status.max_compute_time_ms;

							owner->last_system_status_sequences[
								status.reporter_id] =
								status.sequence_number;

								owner->latest_system_statuses[
									status.reporter_id] = status;
						}
					}

					status_reader->return_loan(
						data_values,
						sample_infos);
				}
			};

			/**
             * @brief 接收 AVOIDANCE_COMMAND 并更新本机最新指令缓存。
             */
			struct AvoidanceCommandListener :
				public DDS::DataReaderListener
			{
				Impl* owner;

				explicit AvoidanceCommandListener(Impl* owner_ptr)
					: owner(owner_ptr)
				{
				}

				void on_data_available(
					DDS::DataReader* reader) override
				{
					// 转换为 ZRDDSGen 生成的强类型 DataReader。
					::AvoidanceCommandDataReader* command_reader =
						dynamic_cast<::AvoidanceCommandDataReader*>(
							reader);

					if (command_reader == nullptr)
					{
						return;
					}

					::AvoidanceCommandSeq data_values;
					DDS::SampleInfoSeq sample_infos;

					const DDS::ReturnCode_t rtn =
						command_reader->take(
							data_values,
							sample_infos,
							LENGTH_UNLIMITED,
							DDS::ANY_SAMPLE_STATE,
							DDS::ANY_VIEW_STATE,
							DDS::ANY_INSTANCE_STATE);

					if (rtn != DDS::RETCODE_OK)
					{
						return;
					}

					{
						std::lock_guard<std::mutex> lock(
							owner->avoidance_command_mutex);

						for (unsigned int i = 0;
							i < sample_infos.length();
							++i)
						{
							// 跳过实例状态通知等无效样本。
							if (!sample_infos[i].valid_data)
							{
								continue;
							}

							const ::AvoidanceCommand& dds_command =
								data_values[i];
							owner->diagnostics.sample(CommunicationTopic::AVOIDANCE_COMMAND,
								dds_command.timestamp_ms, diagnosticsWallClockMs());

							if (dds_command.uav_id == 0)
							{
								continue;
							}

							// 将 DDS 类型转换为公共业务类型。
							core::AvoidanceCommand command;

							command.uav_id =
								dds_command.uav_id;

							command.timestamp_ms =
								dds_command.timestamp_ms;

							command.active =
								dds_command.active != 0;

							command.desired_velocity.east_mps =
								dds_command.desired_velocity.east_mps;

							command.desired_velocity.north_mps =
								dds_command.desired_velocity.north_mps;

							command.desired_velocity.up_mps =
								dds_command.desired_velocity.up_mps;

							auto observed_timestamp =
								owner->last_observed_avoidance_command_timestamps.find(
									command.uav_id);

							if (observed_timestamp ==
								owner->last_observed_avoidance_command_timestamps.end() ||
								command.timestamp_ms >
								observed_timestamp->second)
							{
								owner->last_observed_avoidance_command_timestamps[
									command.uav_id] = command.timestamp_ms;
								owner->latest_observed_avoidance_commands[
									command.uav_id] = command;
							}

							// 普通飞行节点仍只消费发给本机 UAV 的指令。
							if (command.uav_id != owner->local_uav_id)
							{
								continue;
							}

							// 已消费后的时间戳上界仍然保留，
							// 防止延迟旧指令重新成为有效指令。
							if (owner->has_avoidance_command_timestamp &&
								command.timestamp_ms <=
								owner->last_avoidance_command_timestamp)
							{
								continue;
							}

							owner->latest_avoidance_command =
								command;

							owner->last_avoidance_command_timestamp =
								command.timestamp_ms;

							owner->has_avoidance_command_timestamp =
								true;

							owner->has_pending_avoidance_command =
								true;
						}
					}

					// take() 获得的 loan 必须归还给 ZRDDS。
					command_reader->return_loan(
						data_values,
						sample_infos);
				}
			};

            struct FormationCommandListener : public DDS::DataReaderListener {
                Impl* owner;
                explicit FormationCommandListener(Impl* p) : owner(p) {}
                void on_data_available(DDS::DataReader* reader) override {
                    std::lock_guard<std::mutex> callback_lock(owner->formation_callback_mutex);
                    if (owner->formation_stopping) return;
                    auto* typed = dynamic_cast<::FormationCommandDataReader*>(reader);
                    if (!typed) return;
                    ::FormationCommandSeq samples;
                    DDS::SampleInfoSeq infos;
                    if (typed->take(samples,infos,LENGTH_UNLIMITED,DDS::ANY_SAMPLE_STATE,
                        DDS::ANY_VIEW_STATE,DDS::ANY_INSTANCE_STATE) != DDS::RETCODE_OK) return;
                    {
                        std::lock_guard<std::mutex> lock(owner->formation_mutex);
                        for (unsigned int i=0; i<infos.length(); ++i) {
                            if (!infos[i].valid_data) continue;
                            const auto& d = samples[i];
                            owner->diagnostics.sample(CommunicationTopic::FORMATION_COMMAND,
                                d.timestamp_ms,diagnosticsWallClockMs());
                            core::FormationCommand c;
                            c.target_uav_id = d.target_uav_id; c.leader_uav_id = d.leader_uav_id;
                            c.sequence_number = d.sequence_number; c.timestamp_ms = d.timestamp_ms;
                            c.valid_until_ms = d.valid_until_ms; c.active = d.active != 0;
                            c.offset.east_m = d.offset_east_m; c.offset.north_m = d.offset_north_m;
                            c.offset.up_m = d.offset_up_m; c.max_speed_mps = d.max_speed_mps;
                            owner->formation_inbox.enqueue(c);
                        }
                    }
                    typed->return_loan(samples,infos);
                }
            };
            DDS::Topic* formation_topic = nullptr;
            DDS::DataReader* formation_reader = nullptr;
            ::FormationCommandDataWriter* formation_writer = nullptr;
            std::mutex formation_callback_mutex;
            std::mutex formation_mutex;
            bool formation_stopping = false;
            FormationCommandInbox formation_inbox;
            FormationCommandListener formation_listener;

            struct EnvironmentMapListener : public DDS::DataReaderListener
            {
                Impl* owner;
                explicit EnvironmentMapListener(Impl* value) : owner(value) {}

                void on_data_available(DDS::DataReader* reader) override
                {
                    std::lock_guard<std::mutex> callback_lock(
                        owner->environment_map_callback_mutex);
                    if (owner->environment_map_stopping) return;

                    ::EnvironmentMapDataReader* typed =
                        dynamic_cast<::EnvironmentMapDataReader*>(reader);
                    if (typed == nullptr) return;

                    ::EnvironmentMapSeq samples;
                    DDS::SampleInfoSeq infos;
                    if (typed->take(samples, infos, LENGTH_UNLIMITED,
                        DDS::ANY_SAMPLE_STATE, DDS::ANY_VIEW_STATE,
                        DDS::ANY_INSTANCE_STATE) != DDS::RETCODE_OK)
                    {
                        return;
                    }

                    {
                        std::lock_guard<std::mutex> lock(owner->environment_map_mutex);
                        for (unsigned int index = 0; index < infos.length(); ++index)
                        {
                            if (!infos[index].valid_data) continue;
                            const ::EnvironmentMap& sample = samples[index];
                            owner->diagnostics.sample(CommunicationTopic::ENVIRONMENT_MAP,
                                sample.timestamp_ms, diagnosticsWallClockMs());

                            core::EnvironmentMapFeature feature;
                            feature.source_id = sample.source_id;
                            feature.map_id = sample.map_id;
                            feature.feature_id = sample.feature_id;
                            feature.revision = sample.revision;
                            feature.feature_count = sample.feature_count;
                            feature.type = static_cast<core::EnvironmentFeatureType>(
                                sample.feature_type);
                            feature.timestamp_ms = sample.timestamp_ms;
                            feature.active = sample.active != 0;
                            feature.center_east_m = sample.center_east_m;
                            feature.center_north_m = sample.center_north_m;
                            feature.base_up_m = sample.base_up_m;
                            feature.heading_rad = sample.heading_rad;
                            feature.length_m = sample.length_m;
                            feature.width_m = sample.width_m;
                            feature.height_m = sample.height_m;
                            owner->environment_map_inbox.enqueue(feature);
                        }
                    }
                    typed->return_loan(samples, infos);
                }
            };

            struct ObjectDetectionListener : public DDS::DataReaderListener
            {
                Impl* owner;
                explicit ObjectDetectionListener(Impl* value) : owner(value) {}

                void on_data_available(DDS::DataReader* reader) override
                {
                    std::lock_guard<std::mutex> callback_lock(
                        owner->object_detection_callback_mutex);
                    if (owner->object_detection_stopping) return;

                    ::ObjectDetectionDataReader* typed =
                        dynamic_cast<::ObjectDetectionDataReader*>(reader);
                    if (typed == nullptr) return;

                    ::ObjectDetectionSeq samples;
                    DDS::SampleInfoSeq infos;
                    if (typed->take(samples, infos, LENGTH_UNLIMITED,
                        DDS::ANY_SAMPLE_STATE, DDS::ANY_VIEW_STATE,
                        DDS::ANY_INSTANCE_STATE) != DDS::RETCODE_OK)
                    {
                        return;
                    }

                    {
                        std::lock_guard<std::mutex> lock(
                            owner->object_detection_mutex);
                        for (unsigned int index = 0; index < infos.length(); ++index)
                        {
                            if (!infos[index].valid_data) continue;
                            const ::ObjectDetection& sample = samples[index];
                            owner->diagnostics.sample(
                                CommunicationTopic::OBJECT_DETECTION,
                                sample.capture_timestamp_ms,
                                diagnosticsWallClockMs());

                            core::ObjectDetection detection;
                            detection.source_id = sample.source_id;
                            detection.detection_index = sample.detection_index;
                            detection.frame_id = sample.frame_id;
                            detection.detection_count = sample.detection_count;
                            detection.capture_timestamp_ms =
                                sample.capture_timestamp_ms;
                            detection.valid_until_ms = sample.valid_until_ms;
                            detection.class_id = sample.class_id;
                            detection.confidence = sample.confidence;
                            detection.center_x_norm = sample.center_x_norm;
                            detection.center_y_norm = sample.center_y_norm;
                            detection.width_norm = sample.width_norm;
                            detection.height_norm = sample.height_norm;
                            detection.range_m = sample.range_m;
                            owner->object_detection_inbox.enqueue(detection);
                        }
                    }
                    typed->return_loan(samples, infos);
                }
            };

            DDS::Topic* object_detection_topic = nullptr;
            DDS::DataReader* object_detection_reader = nullptr;
            ::ObjectDetectionDataWriter* object_detection_writer = nullptr;
            std::mutex object_detection_callback_mutex;
            std::mutex object_detection_mutex;
            bool object_detection_stopping = false;
            ObjectDetectionInbox object_detection_inbox;
            ObjectDetectionListener object_detection_listener;

            DDS::Topic* environment_map_topic = nullptr;
            DDS::DataReader* environment_map_reader = nullptr;
            ::EnvironmentMapDataWriter* environment_map_writer = nullptr;
            std::mutex environment_map_callback_mutex;
            std::mutex environment_map_mutex;
            bool environment_map_stopping = false;
            EnvironmentMapInbox environment_map_inbox;
            EnvironmentMapListener environment_map_listener;

			std::uint32_t domain_id = 80;
			CommunicationDiagnosticsStore diagnostics;

			// Protects DDS entity lifecycle and Writer access.
			std::mutex lifecycle_mutex;

			// ZRDDS Factory。
			DDS::DomainParticipantFactory* factory = nullptr;

			// DDS Participant。
			DDS::DomainParticipant* participant = nullptr;

			// UAV_STATE Topic。
			DDS::Topic* topic = nullptr;

			// AVOIDANCE_COMMAND Topic.
			DDS::Topic* avoidance_command_topic = nullptr;

			// COLLISION_ALERT Topic。
			DDS::Topic* collision_alert_topic = nullptr;

			// MISSION_COMMAND Topic。
			DDS::Topic* mission_command_topic = nullptr;

			// SYSTEM_STATUS Topic。
			DDS::Topic* system_status_topic = nullptr;

			// DDS Publisher / Subscriber。
			DDS::Publisher* publisher = nullptr;
			DDS::Subscriber* subscriber = nullptr;

			// 通用 Writer / Reader。
			DDS::DataWriter* datawriter = nullptr;
			DDS::DataReader* datareader = nullptr;

			// Generic DataWriter owned by the Publisher.
			DDS::DataWriter* avoidance_command_datawriter = nullptr;

			// COLLISION_ALERT 通用 DataWriter。
			DDS::DataWriter* collision_alert_datawriter = nullptr;

			// MISSION_COMMAND 通用 DataWriter。
			DDS::DataWriter* mission_command_datawriter = nullptr;

			// SYSTEM_STATUS 通用 DataWriter。
			DDS::DataWriter* system_status_datawriter = nullptr;

			// AVOIDANCE_COMMAND 通用 DataReader。
			DDS::DataReader* avoidance_command_datareader = nullptr;

			// MISSION_COMMAND 通用 DataReader。
			DDS::DataReader* mission_command_datareader = nullptr;

			// SYSTEM_STATUS 通用 DataReader。
			DDS::DataReader* system_status_datareader = nullptr;

			// COLLISION_ALERT 通用 DataReader。
			DDS::DataReader* collision_alert_datareader = nullptr;

			// UavState 专用 Writer / Reader。
			::UavStateDataWriter* state_writer = nullptr;
			::UavStateDataReader* state_reader = nullptr;

			// Typed writer generated from AvoidanceCommand.idl.
			::AvoidanceCommandDataWriter* avoidance_command_writer = nullptr;

			// 由 CollisionAlert.idl 生成的强类型 DataWriter。
			::CollisionAlertDataWriter* collision_alert_writer = nullptr;

			// 由 MissionCommand.idl 生成的强类型 DataWriter。
			::MissionCommandDataWriter* mission_command_writer = nullptr;

			// 由 SystemStatus.idl 生成的强类型 DataWriter。
			::SystemStatusDataWriter* system_status_writer = nullptr;

			// 由 AvoidanceCommand.idl 生成的强类型 DataReader。
			::AvoidanceCommandDataReader* avoidance_command_reader = nullptr;

			// 由 CollisionAlert.idl 生成的强类型 DataReader。
			::CollisionAlertDataReader* collision_alert_reader = nullptr;

			// 由 MissionCommand.idl 生成的强类型 DataReader。
			::MissionCommandDataReader* mission_command_reader = nullptr;

			// 由 SystemStatus.idl 生成的强类型 DataReader。
			::SystemStatusDataReader* system_status_reader = nullptr;

			// 当前节点的无人机编号。
			core::UavId local_uav_id = 0;

			// 当前通信服务是否已经启动。
			bool running = false;

			// 保证 UAV_STATE 回调完成后才能销毁对应 DataReader。
			std::mutex state_callback_mutex;

			// stop() 开始后拒绝新的 UAV_STATE 回调继续读取数据。
			bool state_callbacks_stopping = false;

			// 接收队列锁。
			std::mutex queue_mutex;

			// ZRDDS Listener 收到的状态队列。
			std::map<core::UavId, core::UavState> latest_received_states;
			std::map<core::UavId, core::TimestampMs> last_received_timestamps;
			StateReceiveStatistics pending_state_receive_statistics;

			// 保证 COLLISION_ALERT 回调完成后才能销毁 DataReader。
			std::mutex collision_alert_callback_mutex;

			// stop() 开始后拒绝新的碰撞告警回调访问 Reader。
			bool collision_alert_callbacks_stopping = false;

			// COLLISION_ALERT 接收缓存。
			std::mutex collision_alert_mutex;

			// 每个 peer_id 当前尚未被上层取走的最新告警。
			std::map<core::UavId, core::CollisionAlert>
				latest_collision_alerts;

			// 每个 peer_id 已接收的最大序列号，用于拒绝重复和乱序告警。
			std::map<core::UavId, std::uint64_t>
				last_collision_alert_sequences;

			using AlertKey = std::pair<core::UavId, core::UavId>;

			std::map<AlertKey, core::CollisionAlert>
				latest_observed_collision_alerts;

			std::map<AlertKey, std::uint64_t>
				last_observed_collision_alert_sequences;

			// 保证 MISSION_COMMAND 回调结束后才能销毁 DataReader。
			std::mutex mission_command_callback_mutex;

			// stop() 开始后拒绝新的任务指令回调访问 Reader。
			bool mission_command_callbacks_stopping = false;

			// 保护任务指令接收缓存。
			std::mutex mission_command_mutex;

			// 尚未被上层取走的最新任务指令。
			core::MissionCommand latest_mission_command;

			// 是否存在待消费的任务指令。
			bool has_pending_mission_command = false;

			// 当前发布会话已经接收的最大任务指令序列号。
			std::uint64_t last_mission_command_sequence = 0;

			// 区分“尚未收到任务指令”和“序列号恰好为 0”。
			bool has_mission_command_sequence = false;

			// 保证 SYSTEM_STATUS 回调结束后才能销毁 DataReader。
			std::mutex system_status_callback_mutex;

			// stop() 开始后拒绝新的系统状态回调访问 Reader。
			bool system_status_callbacks_stopping = false;

			// 保护系统状态接收缓存。
			std::mutex system_status_mutex;

			// 每个发布节点尚未被上层取走的一条最新系统状态。
			std::map<std::uint32_t, core::SystemStatus>
				latest_system_statuses;

			// 每个发布节点已经接收的最大系统状态序列号。
			std::map<std::uint32_t, std::uint64_t>
				last_system_status_sequences;

			// DDS Reader callbacks update this transport-neutral health state.
			std::mutex health_mutex;
			CommunicationHealthSnapshot pending_health_snapshot;

			// 保护避障指令接收缓存。
			std::mutex avoidance_command_mutex;

			// 尚未被上层取走的最新避障指令。
			core::AvoidanceCommand latest_avoidance_command;

			// 是否存在待消费的避障指令。
			bool has_pending_avoidance_command = false;

			// 当前节点已经接受的最大指令时间戳。
			core::TimestampMs last_avoidance_command_timestamp = 0;

			// 区分“尚未收到指令”和“时间戳恰好为 0”。
			bool has_avoidance_command_timestamp = false;

			std::map<core::UavId, core::AvoidanceCommand>
				latest_observed_avoidance_commands;

			std::map<core::UavId, core::TimestampMs>
				last_observed_avoidance_command_timestamps;

			// Listener 必须在 DataReader 生命周期内保持有效。
			Listener listener;

			// COLLISION_ALERT DataReader 使用的监听器。
			CollisionAlertListener collision_alert_listener;

			// MISSION_COMMAND DataReader 使用的监听器。
			MissionCommandListener mission_command_listener;

			// SYSTEM_STATUS DataReader 使用的监听器。
			SystemStatusListener system_status_listener;

			// AVOIDANCE_COMMAND DataReader 使用的监听器。
			AvoidanceCommandListener avoidance_command_listener;

			Impl()
				: formation_listener(this),
                object_detection_listener(this),
                environment_map_listener(this),
                listener(this),
				collision_alert_listener(this),
				mission_command_listener(this),
				system_status_listener(this),
				avoidance_command_listener(this)
			{
			}

			void recordDeadlineMiss(
				CommunicationTopic topic_kind,
				int total_count_change)
			{
				if (total_count_change <= 0)
				{
					return;
				}

				diagnostics.deadline(topic_kind, static_cast<std::uint64_t>(total_count_change),
					diagnosticsWallClockMs());

				std::lock_guard<std::mutex> lock(health_mutex);

				for (auto& status : pending_health_snapshot.deadline_status)
				{
					if (status.topic == topic_kind)
					{
						addSaturated(
							status.missed_count,
							static_cast<std::uint64_t>(total_count_change));
						// DDS callbacks do not own the application's business clock.
						status.last_missed_timestamp = 0;
						return;
					}
				}

				DeadlineStatus status;
				status.topic = topic_kind;
				status.missed_count =
					static_cast<std::uint64_t>(total_count_change);
				status.last_missed_timestamp = 0;
				pending_health_snapshot.deadline_status.push_back(status);
			}

			void recordLivelinessChange(
				CommunicationTopic topic_kind,
				int alive_count,
				int not_alive_count,
				int alive_count_change,
				int not_alive_count_change)
			{
				// ZRDDS may either move a departed Writer into the not-alive
				// set or remove it from the alive set during discovery cleanup.
				// Both deltas are evidence that a previously alive peer was lost.
				const bool loss_reported =
					not_alive_count_change > 0 ||
					alive_count_change < 0;
				const bool recovery_reported =
					alive_count_change > 0;
				const bool initial_alive_state =
					alive_count > 0 && not_alive_count == 0;

				const std::uint64_t alive_change =
					changeMagnitude(alive_count_change);
				const std::uint64_t not_alive_change =
					changeMagnitude(not_alive_count_change);

				std::uint64_t transition_count =
					alive_change > not_alive_change
					? alive_change
					: not_alive_change;

				if (transition_count == 0)
				{
					transition_count = 1;
				}

				std::lock_guard<std::mutex> lock(health_mutex);

				for (auto& status : pending_health_snapshot.liveliness_status)
				{
					if (status.topic == topic_kind)
					{
						// A newly lost writer wins if DDS reports loss and
						// recovery in the same aggregate callback.
						if (loss_reported)
						{
							status.alive = false;
						}
						else if (recovery_reported)
						{
							// A positive alive delta represents either a
							// recovered writer or a new writer session. ZRDDS
							// may retain the old writer in not_alive_count, so
							// the aggregate count must not block recovery.
							status.alive = true;
						}
						else if (alive_count == 0)
						{
							status.alive = false;
						}
						// A negative not_alive delta only removes an old
						// DDS record; it is not evidence of writer recovery.
						addSaturated(status.change_count, transition_count);
						// The application stamps the observation with its own now_ms.
						status.last_change_timestamp = 0;
						diagnostics.liveliness(topic_kind, status.alive, alive_count, not_alive_count,
							transition_count, diagnosticsWallClockMs());
						return;
					}
				}

				LivelinessStatus status;
				status.topic = topic_kind;
				status.alive = loss_reported
					? false
					: recovery_reported
						? true
						: initial_alive_state;
				status.change_count = transition_count;
				status.last_change_timestamp = 0;
				pending_health_snapshot.liveliness_status.push_back(status);
				diagnostics.liveliness(topic_kind, status.alive, alive_count, not_alive_count,
					transition_count, diagnosticsWallClockMs());
			}

			/**
			 * @brief 清理当前 Participant 所包含的 DDS 实体。
			 *
			 * 采用 ZRDDS 官方示例使用的清理方式：
			 *
			 * delete_contained_entities()
			 *          ↓
			 * delete_participant()
			 */
			void cleanup()
			{
                {
                    std::lock_guard<std::mutex> lock(
                        object_detection_callback_mutex);
                    object_detection_stopping = true;
                }
                if (object_detection_reader != nullptr)
                {
                    object_detection_reader->set_listener(
                        nullptr, DDS::STATUS_MASK_NONE);
                }
                {
                        std::lock_guard<std::mutex> lock(environment_map_callback_mutex);
                        environment_map_stopping = true;
                    }
                    if (environment_map_reader != nullptr)
                    {
                        environment_map_reader->set_listener(nullptr, DDS::STATUS_MASK_NONE);
                    }
                {
                    std::lock_guard<std::mutex> lock(formation_callback_mutex);
                    formation_stopping = true;
                }
                if (formation_reader) {
                    formation_reader->set_listener(nullptr,DDS::STATUS_MASK_NONE);
                }

				// 等待正在执行的 UAV_STATE 回调结束，并阻止新的回调读取 Reader。
				{
					std::lock_guard<std::mutex> callback_lock(
						state_callback_mutex);

					state_callbacks_stopping = true;
				}

				// 设置停止标记，并等待已经进入的回调完成。
				{
					std::lock_guard<std::mutex> callback_lock(
						collision_alert_callback_mutex);

					collision_alert_callbacks_stopping = true;
				}

				// 设置停止标记，并等待已经进入的任务指令回调完成。
				{
					std::lock_guard<std::mutex> callback_lock(
						mission_command_callback_mutex);

					mission_command_callbacks_stopping = true;
				}

				{
					std::lock_guard<std::mutex> callback_lock(
						system_status_callback_mutex);

					system_status_callbacks_stopping = true;
				}

				if (participant != nullptr)
				{
					// 删除 DDS 实体前先解除所有 Reader Listener，
					// 防止异步回调与资源销毁同时发生。
					if (datareader != nullptr)
					{
						datareader->set_listener(
							nullptr,
							DDS::STATUS_MASK_NONE);
					}

					if (avoidance_command_datareader != nullptr)
					{
						avoidance_command_datareader->set_listener(
							nullptr,
							DDS::STATUS_MASK_NONE);
					}

					if (collision_alert_datareader != nullptr)
					{
						collision_alert_datareader->set_listener(
							nullptr,
							DDS::STATUS_MASK_NONE);
					}

					if (mission_command_datareader != nullptr)
					{
						mission_command_datareader->set_listener(
							nullptr,
							DDS::STATUS_MASK_NONE);
					}

					if (system_status_datareader != nullptr)
					{
						system_status_datareader->set_listener(
							nullptr,
							DDS::STATUS_MASK_NONE);
					}

					DDS::ReturnCode_t delete_result;

                    // OBJECT_DETECTION is created last and therefore released first.
                    if (subscriber != nullptr && object_detection_reader != nullptr)
                    {
                        delete_result = subscriber->delete_datareader(
                            object_detection_reader);
                        if (delete_result == DDS::RETCODE_OK)
                        {
                            object_detection_reader = nullptr;
                        }
                    }

                    // ENVIRONMENT_MAP is released before earlier topics.
                    if (subscriber != nullptr && environment_map_reader != nullptr)
                    {
                        delete_result = subscriber->delete_datareader(environment_map_reader);
                        if (delete_result == DDS::RETCODE_OK)
                        {
                            environment_map_reader = nullptr;
                        }
                    }

                    // Created last, deleted first: use the same explicit Reader teardown
                    // as the five existing topics before participant-wide cleanup.
                    if (subscriber != nullptr && formation_reader != nullptr)
                    {
                        delete_result = subscriber->delete_datareader(formation_reader);
                        if (delete_result == DDS::RETCODE_OK)
                        {
                            formation_reader = nullptr;
                        }
                    }

					// 按创建顺序的反方向优先删除系统状态 Reader。
					if (subscriber != nullptr &&
						system_status_datareader != nullptr)
					{
						delete_result =
							subscriber->delete_datareader(
								system_status_datareader);

						if (delete_result == DDS::RETCODE_OK)
						{
							system_status_datareader = nullptr;
							system_status_reader = nullptr;
						}
					}

					// 按照创建顺序的反序，逐个删除 DataReader。
					if (subscriber != nullptr &&
						mission_command_datareader != nullptr)
					{
						delete_result = subscriber->delete_datareader(
							mission_command_datareader);

						if (delete_result == DDS::RETCODE_OK)
						{
							mission_command_datareader = nullptr;
							mission_command_reader = nullptr;
						}
					}

					if (subscriber != nullptr &&
						collision_alert_datareader != nullptr)
					{
						delete_result = subscriber->delete_datareader(
							collision_alert_datareader);

						if (delete_result == DDS::RETCODE_OK)
						{
							collision_alert_datareader = nullptr;
							collision_alert_reader = nullptr;
						}
					}

					if (subscriber != nullptr &&
						avoidance_command_datareader != nullptr)
					{
						delete_result = subscriber->delete_datareader(
							avoidance_command_datareader);

						if (delete_result == DDS::RETCODE_OK)
						{
							avoidance_command_datareader = nullptr;
							avoidance_command_reader = nullptr;
						}
					}

					if (subscriber != nullptr &&
						datareader != nullptr)
					{
						delete_result = subscriber->delete_datareader(
							datareader);

						if (delete_result == DDS::RETCODE_OK)
						{
							datareader = nullptr;
							state_reader = nullptr;
						}
					}

					participant->delete_contained_entities();

					if (factory != nullptr)
					{
						factory->delete_participant(
							participant);
					}
				}

                object_detection_topic = nullptr;
                object_detection_reader = nullptr;
                object_detection_writer = nullptr;
                {
                    std::lock_guard<std::mutex> lock(object_detection_mutex);
                    object_detection_inbox.reset();
                }

                formation_topic = nullptr;
                formation_reader = nullptr;
                formation_writer = nullptr;
                { std::lock_guard<std::mutex> lock(formation_mutex); formation_inbox.reset(); }
                    environment_map_topic = nullptr;
                    environment_map_reader = nullptr;
                    environment_map_writer = nullptr;
                    {
                        std::lock_guard<std::mutex> lock(environment_map_mutex);
                        environment_map_inbox.reset();
                    }

				participant = nullptr;
				topic = nullptr;
				publisher = nullptr;
				subscriber = nullptr;
				datawriter = nullptr;
				datareader = nullptr;
				state_writer = nullptr;
				state_reader = nullptr;
				factory = nullptr;
				avoidance_command_topic = nullptr;
				avoidance_command_datawriter = nullptr;
				avoidance_command_writer = nullptr;
				avoidance_command_datareader = nullptr;
				avoidance_command_reader = nullptr;
				collision_alert_topic = nullptr;
				collision_alert_datawriter = nullptr;
				collision_alert_writer = nullptr;
				collision_alert_datareader = nullptr;
				collision_alert_reader = nullptr;
				mission_command_topic = nullptr;
				mission_command_datawriter = nullptr;
				mission_command_writer = nullptr;
				mission_command_datareader = nullptr;
				mission_command_reader = nullptr;
				system_status_topic = nullptr;
				system_status_datawriter = nullptr;
				system_status_writer = nullptr;
				system_status_datareader = nullptr;
				system_status_reader = nullptr;

				running = false;
				diagnostics.stop();
				local_uav_id = 0;

				// 清空 UAV_STATE 接收缓存。
				{
					std::lock_guard<std::mutex> state_lock(queue_mutex);

					latest_received_states.clear();
					last_received_timestamps.clear();
					pending_state_receive_statistics = StateReceiveStatistics();
				}

				// 清空 COLLISION_ALERT 接收缓存和序列号基线。
				{
					std::lock_guard<std::mutex> alert_lock(
						collision_alert_mutex);

					latest_collision_alerts.clear();
					last_collision_alert_sequences.clear();
					latest_observed_collision_alerts.clear();
					last_observed_collision_alert_sequences.clear();
				}

				// 清空 MISSION_COMMAND 接收缓存和序列号基线。
				{
					std::lock_guard<std::mutex> command_lock(
						mission_command_mutex);

					latest_mission_command =
						core::MissionCommand();

					has_pending_mission_command = false;
					last_mission_command_sequence = 0;
					has_mission_command_sequence = false;
				}

				// 清空 SYSTEM_STATUS 接收缓存和序列号基线。
				{
					std::lock_guard<std::mutex> status_lock(
						system_status_mutex);

					latest_system_statuses.clear();
					last_system_status_sequences.clear();
				}

				{
					std::lock_guard<std::mutex> health_lock(health_mutex);
					pending_health_snapshot = CommunicationHealthSnapshot();
				}

				// 清空 AVOIDANCE_COMMAND 接收缓存。
				{
					std::lock_guard<std::mutex> command_lock(
						avoidance_command_mutex);

					latest_avoidance_command =
						core::AvoidanceCommand();

					has_pending_avoidance_command = false;
					last_avoidance_command_timestamp = 0;
					has_avoidance_command_timestamp = false;
					latest_observed_avoidance_commands.clear();
					last_observed_avoidance_command_timestamps.clear();
				}
			}
		};

		ZrddsCommunication::ZrddsCommunication()
            : ZrddsCommunication(static_cast<std::uint32_t>(kDomainId))
        {
        }

        ZrddsCommunication::ZrddsCommunication(std::uint32_t domain_id)
            : impl_(new Impl())
        {
            impl_->domain_id = domain_id;
        }

        CommunicationDiagnosticsSnapshot ZrddsCommunication::getCommunicationDiagnostics() const
        {
            return impl_->diagnostics.snapshot(diagnosticsWallClockMs(), diagnosticsSteadyMs());
        }

		ZrddsCommunication::~ZrddsCommunication()
		{
			stop();
		}

		/**
		 * @brief 启动 ZRDDS UAV_STATE 通信。
		 *
		 * 当前启动流程：
		 *
		 * Participant
		 *     ↓
		 * TypeSupport
		 *     ↓
		 * Topic
		 *     ↓
		 * Publisher / Subscriber
		 *     ↓
		 * DataWriter / DataReader
		 */
		bool ZrddsCommunication::start(
			core::UavId local_uav_id)
		{
			// 0 为无效无人机编号。
			if (local_uav_id == 0 || impl_->domain_id > 230)
			{
				return false;
			}

			std::lock_guard<std::mutex> lifecycle_lock(
				impl_->lifecycle_mutex);

			// 同一个通信对象不能重复启动。
			if (impl_->running)
			{
				return false;
			}

			{
				std::lock_guard<std::mutex> callback_lock(
					impl_->collision_alert_callback_mutex);

				impl_->collision_alert_callbacks_stopping = false;
			}

			{
				std::lock_guard<std::mutex> callback_lock(
					impl_->state_callback_mutex);

				impl_->state_callbacks_stopping = false;
			}

			{
				std::lock_guard<std::mutex> callback_lock(
					impl_->mission_command_callback_mutex);

				impl_->mission_command_callbacks_stopping = false;
			}

			{
				std::lock_guard<std::mutex> callback_lock(
					impl_->system_status_callback_mutex);

				impl_->system_status_callbacks_stopping = false;
			}

                {
                    std::lock_guard<std::mutex> callback_lock(
                        impl_->environment_map_callback_mutex);
                    impl_->environment_map_stopping = false;
                }

                {
                    std::lock_guard<std::mutex> callback_lock(
                        impl_->object_detection_callback_mutex);
                    impl_->object_detection_stopping = false;
                }

			{
				std::lock_guard<std::mutex> health_lock(
					impl_->health_mutex);
				impl_->pending_health_snapshot =
					CommunicationHealthSnapshot();
			}

			impl_->local_uav_id = local_uav_id;
			impl_->diagnostics.reset(impl_->domain_id, local_uav_id, diagnosticsSteadyMs());

			impl_->factory =
				DDS::DomainParticipantFactory::get_instance();

			if (impl_->factory == nullptr)
			{
				impl_->cleanup();
				return false;
			}


			// 1. 创建 DomainParticipant。
			impl_->participant =
				impl_->factory->create_participant(
					static_cast<DDS::DomainId_t>(impl_->domain_id),
					DDS::DOMAINPARTICIPANT_QOS_DEFAULT,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->participant == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 2. 注册 UavState 类型。
			const DDS::Char* type_name =
				::UavStateTypeSupport::get_instance()
				->get_type_name();

			if (type_name == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			DDS::ReturnCode_t rtn =
				::UavStateTypeSupport::get_instance()
				->register_type(
					impl_->participant,
					type_name);

			if (rtn != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 注册 AvoidanceCommand DDS 类型。
			const DDS::Char* avoidance_command_type_name =
				::AvoidanceCommandTypeSupport::get_instance()
				->get_type_name();

			if (avoidance_command_type_name == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			rtn =
				::AvoidanceCommandTypeSupport::get_instance()
				->register_type(
					impl_->participant,
					avoidance_command_type_name);

			if (rtn != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 注册 CollisionAlert DDS 类型。
			const DDS::Char* collision_alert_type_name =
				::CollisionAlertTypeSupport::get_instance()
				->get_type_name();

			if (collision_alert_type_name == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			rtn =
				::CollisionAlertTypeSupport::get_instance()
				->register_type(
					impl_->participant,
					collision_alert_type_name);

			if (rtn != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 注册 MissionCommand DDS 类型。
            {
                std::lock_guard<std::mutex> lock(impl_->formation_callback_mutex);
                impl_->formation_stopping = false;
            }

			const DDS::Char* mission_command_type_name =
				::MissionCommandTypeSupport::get_instance()
				->get_type_name();

			if (mission_command_type_name == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			rtn =
				::MissionCommandTypeSupport::get_instance()
				->register_type(
					impl_->participant,
					mission_command_type_name);

			if (rtn != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 注册 SystemStatus DDS 类型。
			const DDS::Char* system_status_type_name =
				::SystemStatusTypeSupport::get_instance()
				->get_type_name();

			if (system_status_type_name == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			rtn =
				::SystemStatusTypeSupport::get_instance()
				->register_type(
					impl_->participant,
					system_status_type_name);

			if (rtn != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 3. 创建 UAV_STATE Topic。
			impl_->topic =
				impl_->participant->create_topic(
					kUavStateTopic,
					type_name,
					DDS::TOPIC_QOS_DEFAULT,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->topic == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 创建 AVOIDANCE_COMMAND Topic。
			impl_->avoidance_command_topic =
				impl_->participant->create_topic(
					kAvoidanceCommandTopic,
					avoidance_command_type_name,
					DDS::TOPIC_QOS_DEFAULT,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->avoidance_command_topic == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 创建 COLLISION_ALERT Topic。
			impl_->collision_alert_topic =
				impl_->participant->create_topic(
					kCollisionAlertTopic,
					collision_alert_type_name,
					DDS::TOPIC_QOS_DEFAULT,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->collision_alert_topic == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 创建 MISSION_COMMAND Topic。
			impl_->mission_command_topic =
				impl_->participant->create_topic(
					kMissionCommandTopic,
					mission_command_type_name,
					DDS::TOPIC_QOS_DEFAULT,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->mission_command_topic == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 创建 SYSTEM_STATUS Topic。
			impl_->system_status_topic =
				impl_->participant->create_topic(
					kSystemStatusTopic,
					system_status_type_name,
					DDS::TOPIC_QOS_DEFAULT,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->system_status_topic == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 4. 创建 Publisher。
			impl_->publisher =
				impl_->participant->create_publisher(
					DDS::PUBLISHER_QOS_DEFAULT,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->publisher == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 5. 创建 UavState DataWriter。
			DDS::DataWriterQos writer_qos;

			if (impl_->publisher->get_default_datawriter_qos(
				writer_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			/*
             * UAV_STATE 是 10 Hz（100 ms）周期更新的实时状态数据。
             * 避碰业务更关心最新状态，而不是补发已经过时的旧状态。
             */

            // BEST_EFFORT：优先保证状态实时性，不要求可靠重传旧状态。
			writer_qos.reliability.kind =
				DDS::BEST_EFFORT_RELIABILITY_QOS;

			// KEEP_LAST(1)：只保留最新一条 UAV_STATE，避免旧状态积压。
			writer_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			writer_qos.history.depth = 1;

			// Deadline = 300 ms：正常周期为 100 ms，
			// 连续约 3 个周期没有更新时认为状态流时序异常。
			writer_qos.deadline.period =
				durationFromMs(kUavStateDeadlineMs);

			// Lifespan = 500 ms：超过约 5 个周期的状态已经过旧，
			// 不再继续作为实时避碰计算输入。
			writer_qos.lifespan.duration =
				durationFromMs(kUavStateLifespanMs);

			// AUTOMATIC Liveliness：由 DDS 自动维护 Writer 活性。
			// Lease = 1500 ms：长时间无法确认活性时判定 Writer 失活。
			writer_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			writer_qos.liveliness.lease_duration =
				durationFromMs(kUavStateLivelinessLeaseMs);

			impl_->datawriter =
				impl_->publisher->create_datawriter(
					impl_->topic,
					writer_qos,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->datawriter == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			impl_->state_writer =
				dynamic_cast<::UavStateDataWriter*>(
					impl_->datawriter);

			if (impl_->state_writer == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 获取 AVOIDANCE_COMMAND DataWriter 的默认 QoS。
			DDS::DataWriterQos avoidance_writer_qos;

			if (impl_->publisher->get_default_datawriter_qos(
				avoidance_writer_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 控制指令必须可靠送达。
			avoidance_writer_qos.reliability.kind =
				DDS::RELIABLE_RELIABILITY_QOS;

			// 不向后加入的订阅者重放历史控制指令。
			avoidance_writer_qos.durability.kind =
				DDS::VOLATILE_DURABILITY_QOS;

			// 每个目标无人机只保留最新一条控制指令。
			avoidance_writer_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			avoidance_writer_qos.history.depth = 1;

			// 三个控制周期未更新时报告指令更新超时。
			avoidance_writer_qos.deadline.period =
				durationFromMs(kAvoidanceCommandDeadlineMs);

			// 超过三个控制周期的旧指令不得继续传输。
			avoidance_writer_qos.lifespan.duration =
				durationFromMs(kAvoidanceCommandLifespanMs);

			// 使用自动活跃性检测指令发布节点是否仍然在线。
			avoidance_writer_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			avoidance_writer_qos.liveliness.lease_duration =
				durationFromMs(kAvoidanceCommandLivelinessLeaseMs);

			// 创建 AVOIDANCE_COMMAND 通用 DataWriter。
			impl_->avoidance_command_datawriter =
				impl_->publisher->create_datawriter(
					impl_->avoidance_command_topic,
					avoidance_writer_qos,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->avoidance_command_datawriter == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 转换为 ZRDDSGen 生成的强类型 DataWriter。
			impl_->avoidance_command_writer =
				dynamic_cast<::AvoidanceCommandDataWriter*>(
					impl_->avoidance_command_datawriter);

			if (impl_->avoidance_command_writer == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 配置 COLLISION_ALERT DataWriter QoS。
			DDS::DataWriterQos collision_alert_writer_qos;

			if (impl_->publisher->get_default_datawriter_qos(
				collision_alert_writer_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 告警和解除消息都必须可靠送达。
			collision_alert_writer_qos.reliability.kind =
				DDS::RELIABLE_RELIABILITY_QOS;

			// 每个 self_id、peer_id 实例只保留最新告警。
			collision_alert_writer_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			collision_alert_writer_qos.history.depth = 1;

			// 持续告警超过三个更新周期未更新时触发 Deadline。
			collision_alert_writer_qos.deadline.period =
				durationFromMs(kCollisionAlertDeadlineMs);

			// 旧告警超过有效期后由 DDS 淘汰。
			collision_alert_writer_qos.lifespan.duration =
				durationFromMs(kCollisionAlertLifespanMs);

			// 使用自动活性检测发布节点是否失联。
			collision_alert_writer_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			collision_alert_writer_qos.liveliness.lease_duration =
				durationFromMs(kCollisionAlertLivelinessLeaseMs);

			impl_->collision_alert_datawriter =
				impl_->publisher->create_datawriter(
					impl_->collision_alert_topic,
					collision_alert_writer_qos,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->collision_alert_datawriter == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			impl_->collision_alert_writer =
				dynamic_cast<::CollisionAlertDataWriter*>(
					impl_->collision_alert_datawriter);

			if (impl_->collision_alert_writer == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 配置 MISSION_COMMAND DataWriter QoS。
			DDS::DataWriterQos mission_command_writer_qos;

			if (impl_->publisher->get_default_datawriter_qos(
				mission_command_writer_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 任务生命周期指令必须可靠送达。
			mission_command_writer_qos.reliability.kind =
				DDS::RELIABLE_RELIABILITY_QOS;

			// 不向后加入的订阅者重放历史任务指令。
			mission_command_writer_qos.durability.kind =
				DDS::VOLATILE_DURABILITY_QOS;

			// 每个目标实例只保留最新一条任务指令。
			mission_command_writer_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			mission_command_writer_qos.history.depth = 1;

			// 超过传输有效期的任务指令由 DDS 自动淘汰。
			mission_command_writer_qos.lifespan.duration =
				durationFromMs(kMissionCommandLifespanMs);

			// 使用自动活跃性检测任务指令发布节点是否在线。
			mission_command_writer_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			mission_command_writer_qos.liveliness.lease_duration =
				durationFromMs(kMissionCommandLivelinessLeaseMs);

			// 创建 MISSION_COMMAND 通用 DataWriter。
			impl_->mission_command_datawriter =
				impl_->publisher->create_datawriter(
					impl_->mission_command_topic,
					mission_command_writer_qos,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->mission_command_datawriter == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 转换为 ZRDDSGen 生成的强类型 DataWriter。
			impl_->mission_command_writer =
				dynamic_cast<::MissionCommandDataWriter*>(
					impl_->mission_command_datawriter);

			if (impl_->mission_command_writer == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 配置 SYSTEM_STATUS DataWriter QoS。
			DDS::DataWriterQos system_status_writer_qos;

			if (impl_->publisher->get_default_datawriter_qos(
				system_status_writer_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 系统健康状态需要可靠送达。
			system_status_writer_qos.reliability.kind =
				DDS::RELIABLE_RELIABILITY_QOS;

			// 后加入的节点不接收发布前的历史系统状态。
			system_status_writer_qos.durability.kind =
				DDS::VOLATILE_DURABILITY_QOS;

			// 每个 reporter_id 实例只保留一条最新状态。
			system_status_writer_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			system_status_writer_qos.history.depth = 1;

			// 连续三个发布周期未更新时触发 Deadline 超时。
			system_status_writer_qos.deadline.period =
				durationFromMs(kSystemStatusDeadlineMs);

			// 旧系统状态超过有效期后由 DDS 自动淘汰。
			system_status_writer_qos.lifespan.duration =
				durationFromMs(kSystemStatusLifespanMs);

			// 自动检测系统状态发布节点是否仍然在线。
			system_status_writer_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			system_status_writer_qos.liveliness.lease_duration =
				durationFromMs(kSystemStatusLivelinessLeaseMs);

			impl_->system_status_datawriter =
				impl_->publisher->create_datawriter(
					impl_->system_status_topic,
					system_status_writer_qos,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->system_status_datawriter == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			impl_->system_status_writer =
				dynamic_cast<::SystemStatusDataWriter*>(
					impl_->system_status_datawriter);

			if (impl_->system_status_writer == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 6. 创建 Subscriber。
			impl_->subscriber =
				impl_->participant->create_subscriber(
					DDS::SUBSCRIBER_QOS_DEFAULT,
					nullptr,
					DDS::STATUS_MASK_NONE);

			if (impl_->subscriber == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 7. 创建 UavState DataReader。
			DDS::DataReaderQos reader_qos;

			if (impl_->subscriber->get_default_datareader_qos(
				reader_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			/*
             * Reader 与 UAV_STATE Writer 使用兼容的 QoS。
             * Reliability、History、Deadline 和 Liveliness 与 Writer 保持一致。
             */

            // BEST_EFFORT：与 Writer 的可靠性策略一致。
			reader_qos.reliability.kind =
				DDS::BEST_EFFORT_RELIABILITY_QOS;

			// KEEP_LAST(1)：业务层只需要最新无人机状态。
			reader_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			reader_qos.history.depth = 1;

			// Deadline = 300 ms：用于检测 UAV_STATE 是否长时间未更新。
			reader_qos.deadline.period =
				durationFromMs(kUavStateDeadlineMs);

			// AUTOMATIC Liveliness + 1500 ms Lease：
			// 由 DDS 自动检测 Writer 的活性变化。
			reader_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			reader_qos.liveliness.lease_duration =
				durationFromMs(kUavStateLivelinessLeaseMs);

			impl_->datareader =
				impl_->subscriber->create_datareader(
					impl_->topic,
					reader_qos,
					&impl_->listener,
					DDS::DATA_AVAILABLE_STATUS |
					DDS::REQUESTED_DEADLINE_MISSED_STATUS |
					DDS::LIVELINESS_CHANGED_STATUS);

			if (impl_->datareader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			impl_->state_reader =
				dynamic_cast<::UavStateDataReader*>(
					impl_->datareader);

			if (impl_->state_reader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 获取 AVOIDANCE_COMMAND DataReader 的默认 QoS。
			DDS::DataReaderQos avoidance_reader_qos;

			if (impl_->subscriber->get_default_datareader_qos(
				avoidance_reader_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 与 Writer 保持可靠性兼容。
			avoidance_reader_qos.reliability.kind =
				DDS::RELIABLE_RELIABILITY_QOS;

			// 接收端不请求历史控制指令。
			avoidance_reader_qos.durability.kind =
				DDS::VOLATILE_DURABILITY_QOS;

			// 每个目标无人机只保留最新一条控制指令。
			avoidance_reader_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			avoidance_reader_qos.history.depth = 1;

			// 与 Writer 使用相同的指令更新周期约束。
			avoidance_reader_qos.deadline.period =
				durationFromMs(kAvoidanceCommandDeadlineMs);

			// 与 Writer 保持活跃性策略兼容。
			avoidance_reader_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			avoidance_reader_qos.liveliness.lease_duration =
				durationFromMs(kAvoidanceCommandLivelinessLeaseMs);

			// 创建 AVOIDANCE_COMMAND 通用 DataReader，
			// 数据到达时由专用 Listener 更新最新指令缓存。
			impl_->avoidance_command_datareader =
				impl_->subscriber->create_datareader(
					impl_->avoidance_command_topic,
					avoidance_reader_qos,
					&impl_->avoidance_command_listener,
					DDS::DATA_AVAILABLE_STATUS);

			if (impl_->avoidance_command_datareader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 转换为 ZRDDSGen 生成的强类型 DataReader。
			impl_->avoidance_command_reader =
				dynamic_cast<::AvoidanceCommandDataReader*>(
					impl_->avoidance_command_datareader);

			if (impl_->avoidance_command_reader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 配置 COLLISION_ALERT DataReader QoS。
			DDS::DataReaderQos collision_alert_reader_qos;

			if (impl_->subscriber->get_default_datareader_qos(
				collision_alert_reader_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 与 Writer 保持可靠性兼容。
			collision_alert_reader_qos.reliability.kind =
				DDS::RELIABLE_RELIABILITY_QOS;

			// 每个告警实例只保留最新样本。
			collision_alert_reader_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			collision_alert_reader_qos.history.depth = 1;

			// 与 Writer 使用相同的 Deadline。
			collision_alert_reader_qos.deadline.period =
				durationFromMs(kCollisionAlertDeadlineMs);

			// 与 Writer 使用相同的活性策略和租约。
			collision_alert_reader_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			collision_alert_reader_qos.liveliness.lease_duration =
				durationFromMs(kCollisionAlertLivelinessLeaseMs);

			impl_->collision_alert_datareader =
				impl_->subscriber->create_datareader(
					impl_->collision_alert_topic,
					collision_alert_reader_qos,
					&impl_->collision_alert_listener,
					DDS::DATA_AVAILABLE_STATUS);

			if (impl_->collision_alert_datareader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			impl_->collision_alert_reader =
				dynamic_cast<::CollisionAlertDataReader*>(
					impl_->collision_alert_datareader);

			if (impl_->collision_alert_reader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 配置 MISSION_COMMAND DataReader QoS。
			DDS::DataReaderQos mission_command_reader_qos;

			if (impl_->subscriber->get_default_datareader_qos(
				mission_command_reader_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			// 与 Writer 保持可靠性兼容。
			mission_command_reader_qos.reliability.kind =
				DDS::RELIABLE_RELIABILITY_QOS;

			// 接收端不请求发布前产生的历史任务指令。
			mission_command_reader_qos.durability.kind =
				DDS::VOLATILE_DURABILITY_QOS;

			// 每个目标实例只保留最新一条任务指令。
			mission_command_reader_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			mission_command_reader_qos.history.depth = 1;

			// 与 Writer 使用相同的自动活跃性策略。
			mission_command_reader_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			mission_command_reader_qos.liveliness.lease_duration =
				durationFromMs(kMissionCommandLivelinessLeaseMs);

			// 创建 MISSION_COMMAND 通用 DataReader，
			// 数据到达时由专用 Listener 更新最新指令缓存。
			impl_->mission_command_datareader =
				impl_->subscriber->create_datareader(
					impl_->mission_command_topic,
					mission_command_reader_qos,
					&impl_->mission_command_listener,
					DDS::DATA_AVAILABLE_STATUS);

			if (impl_->mission_command_datareader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 转换为 ZRDDSGen 生成的强类型 DataReader。
			impl_->mission_command_reader =
				dynamic_cast<::MissionCommandDataReader*>(
					impl_->mission_command_datareader);

			if (impl_->mission_command_reader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 配置 SYSTEM_STATUS DataReader QoS。
			DDS::DataReaderQos system_status_reader_qos;

			if (impl_->subscriber->get_default_datareader_qos(
				system_status_reader_qos) != DDS::RETCODE_OK)
			{
				impl_->cleanup();
				return false;
			}

			system_status_reader_qos.reliability.kind =
				DDS::RELIABLE_RELIABILITY_QOS;

			system_status_reader_qos.durability.kind =
				DDS::VOLATILE_DURABILITY_QOS;

			system_status_reader_qos.history.kind =
				DDS::KEEP_LAST_HISTORY_QOS;
			system_status_reader_qos.history.depth = 1;

			system_status_reader_qos.deadline.period =
				durationFromMs(kSystemStatusDeadlineMs);

			system_status_reader_qos.liveliness.kind =
				DDS::AUTOMATIC_LIVELINESS_QOS;
			system_status_reader_qos.liveliness.lease_duration =
				durationFromMs(kSystemStatusLivelinessLeaseMs);

			impl_->system_status_datareader =
				impl_->subscriber->create_datareader(
					impl_->system_status_topic,
					system_status_reader_qos,
					&impl_->system_status_listener,
					DDS::DATA_AVAILABLE_STATUS |
					DDS::REQUESTED_DEADLINE_MISSED_STATUS |
					DDS::LIVELINESS_CHANGED_STATUS);

			if (impl_->system_status_datareader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			impl_->system_status_reader =
				dynamic_cast<::SystemStatusDataReader*>(
					impl_->system_status_datareader);

			if (impl_->system_status_reader == nullptr)
			{
				impl_->cleanup();
				return false;
			}

			// 所有通信实体都创建成功。
			impl_->diagnostics.configure(CommunicationTopic::UAV_STATE,
				diagnosticProfile(reader_qos), diagnosticWriterProfile(writer_qos));
			impl_->diagnostics.configure(CommunicationTopic::COLLISION_ALERT,
				diagnosticProfile(collision_alert_reader_qos), diagnosticWriterProfile(collision_alert_writer_qos));
			impl_->diagnostics.configure(CommunicationTopic::AVOIDANCE_COMMAND,
				diagnosticProfile(avoidance_reader_qos), diagnosticWriterProfile(avoidance_writer_qos));
			impl_->diagnostics.configure(CommunicationTopic::MISSION_COMMAND,
				diagnosticProfile(mission_command_reader_qos), diagnosticWriterProfile(mission_command_writer_qos));
			impl_->diagnostics.configure(CommunicationTopic::SYSTEM_STATUS,
				diagnosticProfile(system_status_reader_qos), diagnosticWriterProfile(system_status_writer_qos));
            // FORMATION_COMMAND is a renewable lease, not a high-rate flight command.
            // RELIABLE + VOLATILE avoids replay on late join; business time checks remain mandatory.
            const DDS::Char* formation_type = ::FormationCommandTypeSupport::get_instance()->get_type_name();
            if (!formation_type || ::FormationCommandTypeSupport::get_instance()->register_type(
                impl_->participant,formation_type) != DDS::RETCODE_OK) { impl_->cleanup(); return false; }
            impl_->formation_topic = impl_->participant->create_topic("FORMATION_COMMAND",formation_type,
                DDS::TOPIC_QOS_DEFAULT,nullptr,DDS::STATUS_MASK_NONE);
            if (!impl_->formation_topic) { impl_->cleanup(); return false; }
            DDS::DataWriterQos formation_writer_qos;
            DDS::DataReaderQos formation_reader_qos;
            if (impl_->publisher->get_default_datawriter_qos(formation_writer_qos) != DDS::RETCODE_OK
                || impl_->subscriber->get_default_datareader_qos(formation_reader_qos) != DDS::RETCODE_OK) {
                impl_->cleanup(); return false;
            }
            formation_writer_qos.reliability.kind = DDS::RELIABLE_RELIABILITY_QOS;
            formation_reader_qos.reliability.kind = DDS::RELIABLE_RELIABILITY_QOS;
            formation_writer_qos.durability.kind = DDS::VOLATILE_DURABILITY_QOS;
            formation_reader_qos.durability.kind = DDS::VOLATILE_DURABILITY_QOS;
            formation_writer_qos.history.kind = DDS::KEEP_LAST_HISTORY_QOS;
            formation_reader_qos.history.kind = DDS::KEEP_LAST_HISTORY_QOS;
            formation_writer_qos.history.depth = 8;
            formation_reader_qos.history.depth = 8;
            formation_writer_qos.lifespan.duration = durationFromMs(5000);
            formation_writer_qos.liveliness.kind = DDS::AUTOMATIC_LIVELINESS_QOS;
            formation_reader_qos.liveliness.kind = DDS::AUTOMATIC_LIVELINESS_QOS;
            formation_writer_qos.liveliness.lease_duration = durationFromMs(5000);
            formation_reader_qos.liveliness.lease_duration = durationFromMs(5000);
            auto* formation_writer = impl_->publisher->create_datawriter(impl_->formation_topic,
                formation_writer_qos,nullptr,DDS::STATUS_MASK_NONE);
            impl_->formation_writer = dynamic_cast<::FormationCommandDataWriter*>(formation_writer);
            if (!impl_->formation_writer) { impl_->cleanup(); return false; }
            impl_->formation_reader = impl_->subscriber->create_datareader(impl_->formation_topic,
                formation_reader_qos,&impl_->formation_listener,DDS::DATA_AVAILABLE_STATUS);
            if (!dynamic_cast<::FormationCommandDataReader*>(impl_->formation_reader)) {
                impl_->cleanup(); return false;
            }
			impl_->diagnostics.configure(CommunicationTopic::FORMATION_COMMAND,
				diagnosticProfile(formation_reader_qos),diagnosticWriterProfile(formation_writer_qos));

                // ENVIRONMENT_MAP carries immutable versioned map features. The
                // publisher repeats a full revision, so VOLATILE avoids relying
                // on vendor-specific transient-local lifecycle behavior.
                const DDS::Char* environment_map_type =
                    ::EnvironmentMapTypeSupport::get_instance()->get_type_name();
                if (environment_map_type == nullptr ||
                    ::EnvironmentMapTypeSupport::get_instance()->register_type(
                        impl_->participant, environment_map_type) != DDS::RETCODE_OK)
                {
                    impl_->cleanup();
                    return false;
                }
                impl_->environment_map_topic = impl_->participant->create_topic(
                    "ENVIRONMENT_MAP", environment_map_type, DDS::TOPIC_QOS_DEFAULT,
                    nullptr, DDS::STATUS_MASK_NONE);
                if (impl_->environment_map_topic == nullptr)
                {
                    impl_->cleanup();
                    return false;
                }

                DDS::DataWriterQos environment_map_writer_qos;
                DDS::DataReaderQos environment_map_reader_qos;
                if (impl_->publisher->get_default_datawriter_qos(
                        environment_map_writer_qos) != DDS::RETCODE_OK ||
                    impl_->subscriber->get_default_datareader_qos(
                        environment_map_reader_qos) != DDS::RETCODE_OK)
                {
                    impl_->cleanup();
                    return false;
                }
                environment_map_writer_qos.reliability.kind = DDS::RELIABLE_RELIABILITY_QOS;
                environment_map_reader_qos.reliability.kind = DDS::RELIABLE_RELIABILITY_QOS;
                environment_map_writer_qos.durability.kind = DDS::VOLATILE_DURABILITY_QOS;
                environment_map_reader_qos.durability.kind = DDS::VOLATILE_DURABILITY_QOS;
                environment_map_writer_qos.history.kind = DDS::KEEP_LAST_HISTORY_QOS;
                environment_map_reader_qos.history.kind = DDS::KEEP_LAST_HISTORY_QOS;
                environment_map_writer_qos.history.depth = 1;
                environment_map_reader_qos.history.depth = 1;

                DDS::DataWriter* environment_map_writer =
                    impl_->publisher->create_datawriter(impl_->environment_map_topic,
                        environment_map_writer_qos, nullptr, DDS::STATUS_MASK_NONE);
                impl_->environment_map_writer =
                    dynamic_cast<::EnvironmentMapDataWriter*>(environment_map_writer);
                if (impl_->environment_map_writer == nullptr)
                {
                    impl_->cleanup();
                    return false;
                }
                impl_->environment_map_reader = impl_->subscriber->create_datareader(
                    impl_->environment_map_topic, environment_map_reader_qos,
                    &impl_->environment_map_listener, DDS::DATA_AVAILABLE_STATUS);
                if (dynamic_cast<::EnvironmentMapDataReader*>(
                        impl_->environment_map_reader) == nullptr)
                {
                    impl_->cleanup();
                    return false;
                }
                impl_->diagnostics.configure(CommunicationTopic::ENVIRONMENT_MAP,
                    diagnosticProfile(environment_map_reader_qos),
                    diagnosticWriterProfile(environment_map_writer_qos));

                // OBJECT_DETECTION transports bounded image-plane slots. It stays
                // VOLATILE because stale camera frames must never replay to a late joiner.
                const DDS::Char* object_detection_type =
                    ::ObjectDetectionTypeSupport::get_instance()->get_type_name();
                if (object_detection_type == nullptr ||
                    ::ObjectDetectionTypeSupport::get_instance()->register_type(
                        impl_->participant, object_detection_type) != DDS::RETCODE_OK)
                {
                    impl_->cleanup();
                    return false;
                }
                impl_->object_detection_topic = impl_->participant->create_topic(
                    "OBJECT_DETECTION", object_detection_type,
                    DDS::TOPIC_QOS_DEFAULT, nullptr, DDS::STATUS_MASK_NONE);
                if (impl_->object_detection_topic == nullptr)
                {
                    impl_->cleanup();
                    return false;
                }

                DDS::DataWriterQos object_detection_writer_qos;
                DDS::DataReaderQos object_detection_reader_qos;
                if (impl_->publisher->get_default_datawriter_qos(
                        object_detection_writer_qos) != DDS::RETCODE_OK ||
                    impl_->subscriber->get_default_datareader_qos(
                        object_detection_reader_qos) != DDS::RETCODE_OK)
                {
                    impl_->cleanup();
                    return false;
                }
                object_detection_writer_qos.reliability.kind =
                    DDS::RELIABLE_RELIABILITY_QOS;
                object_detection_reader_qos.reliability.kind =
                    DDS::RELIABLE_RELIABILITY_QOS;
                object_detection_writer_qos.durability.kind =
                    DDS::VOLATILE_DURABILITY_QOS;
                object_detection_reader_qos.durability.kind =
                    DDS::VOLATILE_DURABILITY_QOS;
                object_detection_writer_qos.history.kind = DDS::KEEP_LAST_HISTORY_QOS;
                object_detection_reader_qos.history.kind = DDS::KEEP_LAST_HISTORY_QOS;
                object_detection_writer_qos.history.depth = 4;
                object_detection_reader_qos.history.depth = 4;
                object_detection_writer_qos.lifespan.duration =
                    durationFromMs(static_cast<int>(
                        core::kMaxObjectDetectionLifetimeMs));

                DDS::DataWriter* object_detection_writer =
                    impl_->publisher->create_datawriter(
                        impl_->object_detection_topic, object_detection_writer_qos,
                        nullptr, DDS::STATUS_MASK_NONE);
                impl_->object_detection_writer =
                    dynamic_cast<::ObjectDetectionDataWriter*>(
                        object_detection_writer);
                if (impl_->object_detection_writer == nullptr)
                {
                    impl_->cleanup();
                    return false;
                }
                impl_->object_detection_reader = impl_->subscriber->create_datareader(
                    impl_->object_detection_topic, object_detection_reader_qos,
                    &impl_->object_detection_listener, DDS::DATA_AVAILABLE_STATUS);
                if (dynamic_cast<::ObjectDetectionDataReader*>(
                        impl_->object_detection_reader) == nullptr)
                {
                    impl_->cleanup();
                    return false;
                }
                impl_->diagnostics.configure(CommunicationTopic::OBJECT_DETECTION,
                    diagnosticProfile(object_detection_reader_qos),
                    diagnosticWriterProfile(object_detection_writer_qos));

				impl_->diagnostics.setReady();

			impl_->running = true;

			// 所有通信实体都创建成功。
			impl_->running = true;

			return true;
		}

		/**
		 * @brief 停止 ZRDDS 通信。
		 */
		void ZrddsCommunication::stop()
		{
			if (impl_ == nullptr)
			{
				return;
			}

			std::lock_guard<std::mutex> lifecycle_lock(
				impl_->lifecycle_mutex);

			impl_->cleanup();
		}

		/**
		 * @brief 发布本机 UAV_STATE。
		 */
		bool ZrddsCommunication::publishState(
			const core::UavState& state)
		{
			std::lock_guard<std::mutex> lifecycle_lock(
				impl_->lifecycle_mutex);

			if (!impl_->running ||
				impl_->state_writer == nullptr)
			{
				return false;
			}

			// 只能发布本机自己的状态。
			if (state.uav_id != impl_->local_uav_id)
			{
				return false;
			}

			// core::UavState → ZRDDS UavState。
			::UavState sample;

			sample.uav_id =
				state.uav_id;

			sample.timestamp_ms =
				state.timestamp_ms;

			sample.position.east_m =
				state.position.east_m;

			sample.position.north_m =
				state.position.north_m;

			sample.position.up_m =
				state.position.up_m;

			sample.velocity.east_mps =
				state.velocity.east_mps;

			sample.velocity.north_mps =
				state.velocity.north_mps;

			sample.velocity.up_mps =
				state.velocity.up_mps;

			// 通过 ZRDDS DataWriter 发布。
			DDS::ReturnCode_t rtn =
				impl_->state_writer->write(
					sample,
					DDS::HANDLE_NIL_NATIVE);

			return rtn == DDS::RETCODE_OK;
		}

		/**
		 * @brief 获取已经接收到的 UAV_STATE。
		 *
		 * Listener 负责接收和转换；
		 * 本函数只负责一次性把队列交给上层。
		 */
		std::vector<core::UavState>
			ZrddsCommunication::takeReceivedStates()
		{
			std::vector<core::UavState> result;

			if (impl_ == nullptr)
			{
				return result;
			}

			std::lock_guard<std::mutex> lock(
				impl_->queue_mutex);

			result.reserve(impl_->latest_received_states.size());

			for (const auto& entry : impl_->latest_received_states)
			{
				result.push_back(entry.second);
			}

			impl_->latest_received_states.clear();

			return result;
		}

		StateReceiveStatistics
			ZrddsCommunication::takeStateReceiveStatistics()
		{
			if (impl_ == nullptr)
			{
				return StateReceiveStatistics();
			}

			std::lock_guard<std::mutex> lock(impl_->queue_mutex);
			const StateReceiveStatistics result =
				impl_->pending_state_receive_statistics;
			impl_->pending_state_receive_statistics =
				StateReceiveStatistics();

			return result;
		}

		CommunicationHealthSnapshot
			ZrddsCommunication::takeCommunicationHealth()
		{
			if (impl_ == nullptr)
			{
				return CommunicationHealthSnapshot();
			}

			std::lock_guard<std::mutex> lock(impl_->health_mutex);

			const CommunicationHealthSnapshot result =
				impl_->pending_health_snapshot;

			impl_->pending_health_snapshot.deadline_status.clear();

			for (auto& status :
				impl_->pending_health_snapshot.liveliness_status)
			{
				status.change_count = 0;
			}

			return result;
		}

		/**
         * @brief 通过 ZRDDS 发布碰撞告警。
         */
		bool ZrddsCommunication::publishCollisionAlert(
			const core::CollisionAlert& alert)
		{
			std::lock_guard<std::mutex> lifecycle_lock(
				impl_->lifecycle_mutex);

			if (!impl_->running ||
				impl_->collision_alert_writer == nullptr)
			{
				return false;
			}

			// 只能发布以当前节点为 self_id 的合法告警。
			if (alert.self_id == 0 ||
				alert.peer_id == 0 ||
				alert.self_id != impl_->local_uav_id ||
				alert.self_id == alert.peer_id)
			{
				return false;
			}

			::CollisionRiskLevel dds_risk_level;

			switch (alert.risk_level)
			{
			case core::CollisionRiskLevel::NONE:
				dds_risk_level = COLLISION_RISK_NONE;
				break;

			case core::CollisionRiskLevel::WARNING:
				dds_risk_level = COLLISION_RISK_WARNING;
				break;

			case core::CollisionRiskLevel::CRITICAL:
				dds_risk_level = COLLISION_RISK_CRITICAL;
				break;

			default:
				return false;
			}

			// active 与风险等级必须保持一致。
			if ((!alert.active &&
				alert.risk_level !=
				core::CollisionRiskLevel::NONE) ||
				(alert.active &&
					alert.risk_level ==
					core::CollisionRiskLevel::NONE))
			{
				return false;
			}

			::CollisionAlert sample;

			sample.self_id = alert.self_id;
			sample.peer_id = alert.peer_id;
			sample.sequence_number = alert.sequence_number;
			sample.alert_timestamp_ms =
				alert.alert_timestamp_ms;
			sample.self_state_timestamp_ms =
				alert.self_state_timestamp_ms;
			sample.peer_state_timestamp_ms =
				alert.peer_state_timestamp_ms;
			sample.active = alert.active;
			sample.risk_level = dds_risk_level;
			sample.tcpa_s = alert.tcpa_s;
			sample.dcpa_3d_m = alert.dcpa_3d_m;
			sample.horizontal_separation_m =
				alert.horizontal_separation_m;
			sample.vertical_separation_m =
				alert.vertical_separation_m;

			const DDS::ReturnCode_t rtn =
				impl_->collision_alert_writer->write(
					sample,
					DDS::HANDLE_NIL_NATIVE);

			return rtn == DDS::RETCODE_OK;
		}

		/**
         * @brief 取出本节点尚未处理的最新碰撞告警。
         */
		std::vector<core::CollisionAlert>
			ZrddsCommunication::takeReceivedCollisionAlerts()
		{
			std::vector<core::CollisionAlert> result;

			if (impl_ == nullptr)
			{
				return result;
			}

			std::lock_guard<std::mutex> lock(
				impl_->collision_alert_mutex);

			result.reserve(
				impl_->latest_collision_alerts.size());

			for (const auto& entry :
				impl_->latest_collision_alerts)
			{
				result.push_back(entry.second);
			}

			// 只清空待处理告警，保留序列号高水位以拒绝旧消息。
			impl_->latest_collision_alerts.clear();

			return result;
		}

		std::vector<core::CollisionAlert>
			ZrddsCommunication::takeObservedCollisionAlerts()
		{
			std::vector<core::CollisionAlert> result;

			if (impl_ == nullptr)
			{
				return result;
			}

			std::lock_guard<std::mutex> lock(
				impl_->collision_alert_mutex);

			result.reserve(
				impl_->latest_observed_collision_alerts.size());

			for (const auto& entry :
				impl_->latest_observed_collision_alerts)
			{
				result.push_back(entry.second);
			}

			impl_->latest_observed_collision_alerts.clear();
			return result;
		}

		/**
		 * @brief 通过 ZRDDS 发布一个版本化环境地图要素。
		 */
        bool ZrddsCommunication::publishObjectDetection(
            const core::ObjectDetection& detection)
        {
            std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
            if (!impl_->running || impl_->object_detection_writer == nullptr ||
                detection.source_id != impl_->local_uav_id ||
                !core::validObjectDetection(detection))
            {
                return false;
            }

            ::ObjectDetection sample;
            sample.source_id = detection.source_id;
            sample.detection_index = detection.detection_index;
            sample.frame_id = detection.frame_id;
            sample.detection_count = detection.detection_count;
            sample.capture_timestamp_ms = detection.capture_timestamp_ms;
            sample.valid_until_ms = detection.valid_until_ms;
            sample.class_id = detection.class_id;
            sample.confidence = detection.confidence;
            sample.center_x_norm = detection.center_x_norm;
            sample.center_y_norm = detection.center_y_norm;
            sample.width_norm = detection.width_norm;
            sample.height_norm = detection.height_norm;
            sample.range_m = detection.range_m;
            return impl_->object_detection_writer->write(
                sample, DDS::HANDLE_NIL_NATIVE) == DDS::RETCODE_OK;
        }

        std::vector<core::ObjectDetection>
            ZrddsCommunication::takeObjectDetections()
        {
            std::lock_guard<std::mutex> lifecycle(impl_->lifecycle_mutex);
            if (!impl_->running)
            {
                return {};
            }
            std::lock_guard<std::mutex> lock(impl_->object_detection_mutex);
            return impl_->object_detection_inbox.take();
        }

		bool ZrddsCommunication::publishEnvironmentMapFeature(
            const core::EnvironmentMapFeature& feature)
        {
            std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
            if (!impl_->running || impl_->environment_map_writer == nullptr ||
                feature.source_id != impl_->local_uav_id ||
                !core::validEnvironmentMapFeature(feature))
            {
                return false;
            }

            ::EnvironmentMap sample;
            sample.source_id = feature.source_id;
            sample.map_id = feature.map_id;
            sample.feature_id = feature.feature_id;
            sample.revision = feature.revision;
            sample.feature_count = feature.feature_count;
            sample.feature_type = static_cast<DDS_ULong>(feature.type);
            sample.timestamp_ms = feature.timestamp_ms;
            sample.active = feature.active;
            sample.center_east_m = feature.center_east_m;
            sample.center_north_m = feature.center_north_m;
            sample.base_up_m = feature.base_up_m;
            sample.heading_rad = feature.heading_rad;
            sample.length_m = feature.length_m;
            sample.width_m = feature.width_m;
            sample.height_m = feature.height_m;
            return impl_->environment_map_writer->write(
                sample, DDS::HANDLE_NIL_NATIVE) == DDS::RETCODE_OK;
        }

        std::vector<core::EnvironmentMapFeature>
            ZrddsCommunication::takeEnvironmentMapFeatures()
        {
            std::lock_guard<std::mutex> lifecycle(impl_->lifecycle_mutex);
            if (!impl_->running)
            {
                return {};
            }
            std::lock_guard<std::mutex> lock(impl_->environment_map_mutex);
            return impl_->environment_map_inbox.take();
        }

		bool ZrddsCommunication::publishFormationCommand(const core::FormationCommand& c) {
            std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
            if (!impl_->running || !impl_->formation_writer || c.leader_uav_id != impl_->local_uav_id
                || !core::validFormationCommand(c)) return false;
            ::FormationCommand d;
            d.target_uav_id = c.target_uav_id; d.leader_uav_id = c.leader_uav_id;
            d.sequence_number = c.sequence_number; d.timestamp_ms = c.timestamp_ms;
            d.valid_until_ms = c.valid_until_ms; d.active = c.active;
            d.offset_east_m = c.offset.east_m; d.offset_north_m = c.offset.north_m;
            d.offset_up_m = c.offset.up_m; d.max_speed_mps = c.max_speed_mps;
            return impl_->formation_writer->write(d,DDS::HANDLE_NIL_NATIVE) == DDS::RETCODE_OK;
        }
        bool ZrddsCommunication::takeLatestFormationCommand(core::UavId leader, core::TimestampMs now,
                                                           core::FormationCommand& output) {
            std::lock_guard<std::mutex> lifecycle(impl_->lifecycle_mutex);
            if (!impl_->running) return false;
            std::lock_guard<std::mutex> lock(impl_->formation_mutex);
            return impl_->formation_inbox.takeFor(
                impl_->local_uav_id,leader,now,output);
        }
        bool ZrddsCommunication::takeLatestFormationCommandFor(
                core::UavId target, core::UavId leader, core::TimestampMs now,
                core::FormationCommand& output) {
            std::lock_guard<std::mutex> lifecycle(impl_->lifecycle_mutex);
            if (!impl_->running) return false;
            std::lock_guard<std::mutex> lock(impl_->formation_mutex);
            return impl_->formation_inbox.takeFor(target,leader,now,output);
        }

		bool ZrddsCommunication::publishMissionCommand(
			const core::MissionCommand& command)
		{
			std::lock_guard<std::mutex> lifecycle_lock(
				impl_->lifecycle_mutex);

			if (!impl_->running ||
				impl_->mission_command_writer == nullptr)
			{
				return false;
			}

			// mission_id 和 sequence_number 必须有效，
			// 且指令有效期必须晚于生成时间。
			if (command.mission_id == 0 ||
				command.sequence_number == 0 ||
				command.valid_until_ms <= command.timestamp_ms)
			{
				return false;
			}

			::MissionCommandType dds_command_type;

			switch (command.command_type)
			{
			case core::MissionCommandType::START:
				dds_command_type = MISSION_COMMAND_START;
				break;

			case core::MissionCommandType::PAUSE:
				dds_command_type = MISSION_COMMAND_PAUSE;
				break;

			case core::MissionCommandType::RESUME:
				dds_command_type = MISSION_COMMAND_RESUME;
				break;

			case core::MissionCommandType::ABORT:
				dds_command_type = MISSION_COMMAND_ABORT;
				break;

			case core::MissionCommandType::RETURN_HOME:
				dds_command_type =
					MISSION_COMMAND_RETURN_HOME;
				break;

			case core::MissionCommandType::NONE:
			default:
				return false;
			}

			::MissionCommand sample;

			sample.target_uav_id = command.target_uav_id;
			sample.mission_id = command.mission_id;
			sample.sequence_number = command.sequence_number;
			sample.timestamp_ms = command.timestamp_ms;
			sample.valid_until_ms = command.valid_until_ms;
			sample.command_type = dds_command_type;

			// DDS 写入成功不要求当前一定存在匹配的 Reader。
			const DDS::ReturnCode_t rtn =
				impl_->mission_command_writer->write(
					sample,
					DDS::HANDLE_NIL_NATIVE);

			return rtn == DDS::RETCODE_OK;
		}

		/**
		 * @brief 取出适用于本节点的最新有效任务指令。
		 */
		bool ZrddsCommunication::takeLatestMissionCommand(
			core::TimestampMs now_ms,
			core::MissionCommand& output_command)
		{
			if (impl_ == nullptr)
			{
				return false;
			}

			std::lock_guard<std::mutex> lock(
				impl_->mission_command_mutex);

			if (!impl_->has_pending_mission_command)
			{
				return false;
			}

			// take 采用一次性消费语义。
			const core::MissionCommand command =
				impl_->latest_mission_command;

			impl_->has_pending_mission_command = false;

			// 拒绝来自未来的指令以及已经超过有效期的指令。
			// now_ms == valid_until_ms 时仍视为有效。
			if (command.timestamp_ms > now_ms ||
				now_ms > command.valid_until_ms)
			{
				return false;
			}

			output_command = command;
			return true;
		}

		bool ZrddsCommunication::publishSystemStatus(
			const core::SystemStatus& status)
		{
			if (impl_ == nullptr)
			{
				return false;
			}

			std::lock_guard<std::mutex> lifecycle_lock(
				impl_->lifecycle_mutex);

			if (!impl_->running ||
				impl_->system_status_writer == nullptr)
			{
				return false;
			}

			if (status.reporter_id == 0 ||
				status.reporter_id != impl_->local_uav_id)
			{
				return false;
			}

			::SystemHealthLevel dds_health_level;

			switch (status.health_level)
			{
			case core::SystemHealthLevel::UNKNOWN:
				dds_health_level = SYSTEM_HEALTH_UNKNOWN;
				break;

			case core::SystemHealthLevel::HEALTHY:
				dds_health_level = SYSTEM_HEALTH_HEALTHY;
				break;

			case core::SystemHealthLevel::DEGRADED:
				dds_health_level = SYSTEM_HEALTH_DEGRADED;
				break;

			case core::SystemHealthLevel::CRITICAL:
				dds_health_level = SYSTEM_HEALTH_CRITICAL;
				break;

			default:
				return false;
			}

			if (!std::isfinite(status.max_compute_time_ms) ||
				status.max_compute_time_ms < 0.0)
			{
				return false;
			}

			::SystemStatus sample;

			sample.reporter_id =
				status.reporter_id;
			sample.sequence_number =
				status.sequence_number;
			sample.timestamp_ms =
				status.timestamp_ms;
			sample.health_level =
				dds_health_level;
			sample.experiment_running =
				status.experiment_running;
			sample.communication_healthy =
				status.communication_healthy;
			sample.active_uav_count =
				status.active_uav_count;
			sample.stale_uav_count =
				status.stale_uav_count;
			sample.dropped_state_count =
				status.dropped_state_count;
			sample.max_state_age_ms =
				status.max_state_age_ms;
			sample.max_compute_time_ms =
				status.max_compute_time_ms;

			const DDS::ReturnCode_t rtn =
				impl_->system_status_writer->write(
					sample,
					DDS::HANDLE_NIL_NATIVE);

			return rtn == DDS::RETCODE_OK;
		}

		std::vector<core::SystemStatus>
			ZrddsCommunication::takeReceivedSystemStatuses()
		{
			std::vector<core::SystemStatus> result;

			if (impl_ == nullptr)
			{
				return result;
			}

			std::lock_guard<std::mutex> lock(
				impl_->system_status_mutex);

			result.reserve(
				impl_->latest_system_statuses.size());

			for (const auto& entry :
				impl_->latest_system_statuses)
			{
				result.push_back(entry.second);
			}

			// 清空待处理缓存，但保留序列号基线，
			// 防止旧状态在 take 后重新进入缓存。
			impl_->latest_system_statuses.clear();

			return result;
		}

		/**
		 * @brief 发布避障控制指令。
		 *
		 * 当前尚未接入 AVOIDANCE_COMMAND。
		 */
		 /**
          * @brief 通过 ZRDDS 发布避障速度指令。
          */
		bool ZrddsCommunication::publishAvoidanceCommand(
			const core::AvoidanceCommand& command)
		{
			std::lock_guard<std::mutex> lifecycle_lock(
				impl_->lifecycle_mutex);

			if (!impl_->running ||
				impl_->avoidance_command_writer == nullptr)
			{
				return false;
			}

			// uav_id 表示目标无人机，0 为无效目标。
			if (command.uav_id == 0)
			{
				return false;
			}

			// 将公共业务类型转换为 ZRDDSGen 生成的 DDS 类型。
			::AvoidanceCommand sample;

			sample.uav_id = command.uav_id;
			sample.timestamp_ms = command.timestamp_ms;
			sample.active = command.active;

			sample.desired_velocity.east_mps =
				command.desired_velocity.east_mps;

			sample.desired_velocity.north_mps =
				command.desired_velocity.north_mps;

			sample.desired_velocity.up_mps =
				command.desired_velocity.up_mps;

			// DDS 写入成功不要求当前一定存在匹配的 Reader。
			const DDS::ReturnCode_t rtn =
				impl_->avoidance_command_writer->write(
					sample,
					DDS::HANDLE_NIL_NATIVE);

			return rtn == DDS::RETCODE_OK;
		}

		/**
         * @brief 取出当前节点尚未处理的最新避障指令。
         */
		bool ZrddsCommunication::takeLatestAvoidanceCommand(
			core::AvoidanceCommand& output_command)
		{
			if (impl_ == nullptr)
			{
				return false;
			}

			std::lock_guard<std::mutex> lock(
				impl_->avoidance_command_mutex);

			// 当前没有待处理的新指令。
			if (!impl_->has_pending_avoidance_command)
			{
				return false;
			}

			// 成功取出后仅清除“待消费”标记，
			// 最大时间戳仍然保留，用于拒绝延迟旧指令。
			output_command =
				impl_->latest_avoidance_command;

			impl_->has_pending_avoidance_command =
				false;

			return true;
		}

		std::vector<core::AvoidanceCommand>
			ZrddsCommunication::takeObservedAvoidanceCommands()
		{
			std::vector<core::AvoidanceCommand> result;

			if (impl_ == nullptr)
			{
				return result;
			}

			std::lock_guard<std::mutex> lock(
				impl_->avoidance_command_mutex);

			result.reserve(
				impl_->latest_observed_avoidance_commands.size());

			for (const auto& entry :
				impl_->latest_observed_avoidance_commands)
			{
				result.push_back(entry.second);
			}

			impl_->latest_observed_avoidance_commands.clear();
			return result;
		}
	} // namespace communication
} // namespace multi_uav
