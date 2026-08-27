#include "multi_uav/communication/MockCommunication.hpp"

#include <algorithm>
#include <utility>

namespace multi_uav
{
	namespace communication
	{

		// 定义进程内所有 Mock 节点共同使用的模拟通信总线。
		std::mutex MockCommunication::bus_mutex_;
		std::vector<MockCommunication*> MockCommunication::nodes_;

		MockCommunication::MockCommunication()
			: local_uav_id_(0),
			running_(false),
			has_pending_avoidance_command_(false),
			last_avoidance_command_timestamp_(0),
			has_avoidance_command_timestamp_(false)
		{
		}

		MockCommunication::~MockCommunication()
		{
			stop();
		}

		bool MockCommunication::start(core::UavId local_uav_id)
		{
			// 0 作为无效编号，不允许用于正式无人机节点。
			if (local_uav_id == 0)
			{
				return false;
			}

			std::lock_guard<std::mutex> lock(bus_mutex_);

			// 同一个对象不能重复启动。
			if (running_)
			{
				return false;
			}

			// 同一个模拟通信总线中不能出现重复的无人机编号。
			for (MockCommunication* node : nodes_)
			{
				if (node != nullptr &&
					node->running_ &&
					node->local_uav_id_ == local_uav_id)
				{
					return false;
				}
			}

			local_uav_id_ = local_uav_id;
			running_ = true;
			nodes_.push_back(this);

			return true;
		}

		void MockCommunication::stop()
		{
			std::lock_guard<std::mutex> bus_lock(bus_mutex_);

			if (!running_)
			{
				return;
			}

			nodes_.erase(
				std::remove(nodes_.begin(), nodes_.end(), this),
				nodes_.end()
			);

			running_ = false;
			local_uav_id_ = 0;

			// 停止后清空尚未处理的接收数据。
			std::lock_guard<std::mutex> queue_lock(queue_mutex_);
			received_states_.clear();

			std::lock_guard<std::mutex> command_lock(command_mutex_);

			latest_avoidance_command_ = core::AvoidanceCommand();
			has_pending_avoidance_command_ = false;
			last_avoidance_command_timestamp_ = 0;
			has_avoidance_command_timestamp_ = false;
		}

		bool MockCommunication::publishState(
			const core::UavState& state
		)
		{
			std::lock_guard<std::mutex> lock(bus_mutex_);

			// 只有已经启动的节点才能发布自己的状态。
			if (!running_ || state.uav_id != local_uav_id_)
			{
				return false;
			}

			// 将状态发送给除发布者之外的所有已启动节点。
			for (MockCommunication* node : nodes_)
			{
				if (node != nullptr &&
					node != this &&
					node->running_)
				{
					node->enqueueState(state);
				}
			}

			return true;
		}

		std::vector<core::UavState>
			MockCommunication::takeReceivedStates()
		{
			std::vector<core::UavState> result;

			std::lock_guard<std::mutex> lock(queue_mutex_);

			// swap 可以取出全部消息，并同时清空内部接收队列。
			result.swap(received_states_);

			return result;
		}

		bool MockCommunication::publishAvoidanceCommand(
			const core::AvoidanceCommand& command)
		{
			std::lock_guard<std::mutex> lock(bus_mutex_);

			if (!running_ || command.uav_id == 0)
			{
				return false;
			}

			for (MockCommunication* node : nodes_)
			{
				if (node != nullptr &&
					node->running_ &&
					node->local_uav_id_ == command.uav_id)
				{
					node->enqueueAvoidanceCommand(command);
				}
			}

			// DDS write may succeed even when no matching reader exists.
			return true;
		}

		bool MockCommunication::takeLatestAvoidanceCommand(
			core::AvoidanceCommand& output_command)
		{
			std::lock_guard<std::mutex> lock(command_mutex_);

			if (!has_pending_avoidance_command_)
			{
				return false;
			}

			output_command = latest_avoidance_command_;
			has_pending_avoidance_command_ = false;

			return true;
		}

		void MockCommunication::enqueueState(
			const core::UavState& state
		)
		{
			std::lock_guard<std::mutex> lock(queue_mutex_);
			received_states_.push_back(state);
		}

		void MockCommunication::enqueueAvoidanceCommand(
			const core::AvoidanceCommand& command)
		{
			std::lock_guard<std::mutex> lock(command_mutex_);

			if (!has_avoidance_command_timestamp_ ||
				command.timestamp_ms > last_avoidance_command_timestamp_)
			{
				latest_avoidance_command_ = command;
				last_avoidance_command_timestamp_ = command.timestamp_ms;
				has_avoidance_command_timestamp_ = true;
				has_pending_avoidance_command_ = true;
			}
		}

	} // namespace communication
} // namespace multi_uav
