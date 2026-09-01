#pragma once

#include "multi_uav/communication/CommunicationHealth.hpp"

namespace multi_uav
{
namespace communication
{

/**
 * @brief 提供通信层健康事件和状态快照的独立接口。
 *
 * 该接口不属于 ICommunication 的纯虚契约，因此现有通信实现
 * 和测试桩无需强制实现。
 *
 * take 后清理增量事件统计，但保留当前通信状态基线。
 */
class ICommunicationHealthSource
{
public:

        virtual ~ICommunicationHealthSource() = default;


        virtual CommunicationHealthSnapshot
                takeCommunicationHealth() = 0;
};


} // namespace communication
} // namespace multi_uav
