#include "multi_uav/communication/ZrddsCommunication.hpp"

#include <mutex>
#include <utility>
#include <map>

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

namespace
{
	// 当前阶段暂时使用独立的 DDS Domain。
	// 后续应迁移到统一配置，而不是永久硬编码。
	const DDS::DomainId_t kDomainId = 80;

	// 项目统一 UAV_STATE Topic。
	const char* const kUavStateTopic = "UAV_STATE";

	// Project-wide DDS Topic for avoidance velocity commands.
	const char* const kAvoidanceCommandTopic = "AVOIDANCE_COMMAND";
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

				void on_data_available(
					DDS::DataReader* reader) override
				{
					if (owner == nullptr)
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

							auto last_timestamp =
								owner->last_received_timestamps.find(state.uav_id);

							if (last_timestamp == owner->last_received_timestamps.end() ||
								state.timestamp_ms > last_timestamp->second)
							{
								owner->last_received_timestamps[state.uav_id] =
									state.timestamp_ms;

								owner->latest_received_states[state.uav_id] = state;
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

			// DDS Publisher / Subscriber。
			DDS::Publisher* publisher = nullptr;
			DDS::Subscriber* subscriber = nullptr;

			// 通用 Writer / Reader。
			DDS::DataWriter* datawriter = nullptr;
			DDS::DataReader* datareader = nullptr;

			// Generic DataWriter owned by the Publisher.
			DDS::DataWriter* avoidance_command_datawriter = nullptr;

			// UavState 专用 Writer / Reader。
			::UavStateDataWriter* state_writer = nullptr;
			::UavStateDataReader* state_reader = nullptr;

			// Typed writer generated from AvoidanceCommand.idl.
			::AvoidanceCommandDataWriter* avoidance_command_writer = nullptr;

			// 当前节点的无人机编号。
			core::UavId local_uav_id = 0;

			// 当前通信服务是否已经启动。
			bool running = false;

			// 接收队列锁。
			std::mutex queue_mutex;

			// ZRDDS Listener 收到的状态队列。
			std::map<core::UavId, core::UavState> latest_received_states;
			std::map<core::UavId, core::TimestampMs> last_received_timestamps;

			// Listener 必须在 DataReader 生命周期内保持有效。
			Listener listener;

			Impl()
				: listener(this)
			{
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
				if (participant != nullptr)
				{
					participant->delete_contained_entities();

					if (factory != nullptr)
					{
						factory->delete_participant(
							participant);
					}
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

				running = false;
				local_uav_id = 0;

				std::lock_guard<std::mutex> lock(
					queue_mutex);

				latest_received_states.clear();
				last_received_timestamps.clear();
			}
		};

		ZrddsCommunication::ZrddsCommunication()
			: impl_(new Impl())
		{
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
			if (local_uav_id == 0)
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

			impl_->local_uav_id = local_uav_id;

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
					kDomainId,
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

			impl_->publisher->get_default_datawriter_qos(
				writer_qos);

			// UAV_STATE 当前先采用 KEEP_LAST(1)。
			writer_qos.history.depth = 1;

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

			impl_->publisher->get_default_datawriter_qos(
				avoidance_writer_qos);

			// 指令通道只需要保留最新的一条指令。
			// RELIABLE 和 Lifespan 参数将在正式 QoS 阶段统一设置。
			avoidance_writer_qos.history.depth = 1;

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

			impl_->subscriber->get_default_datareader_qos(
				reader_qos);

			// 与 Writer 保持一致。
			reader_qos.history.depth = 1;

			impl_->datareader =
				impl_->subscriber->create_datareader(
					impl_->topic,
					reader_qos,
					&impl_->listener,
					DDS::DATA_AVAILABLE_STATUS);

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

		bool ZrddsCommunication::takeLatestAvoidanceCommand(
			core::AvoidanceCommand& output_command)
		{
			(void)output_command;
			return false;
		}
	} // namespace communication
} // namespace multi_uav