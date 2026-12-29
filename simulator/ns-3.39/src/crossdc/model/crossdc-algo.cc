/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */

#include "crossdc-algo.h"

namespace ns3 {

NS_OBJECT_ENSURE_REGISTERED(CrossDcAlgo);

TypeId
CrossDcAlgo::GetTypeId(void)
{
    static TypeId tid = TypeId("ns3::CrossDcAlgo")
                            .SetParent<Object>()
                            .SetGroupName("CrossDC");
    return tid;
}

CrossDcAlgo::CrossDcAlgo() = default;

CrossDcAlgo::~CrossDcAlgo() = default;

CrossDcInfraPolicy
CrossDcAlgo::GetInfraPolicy(void) const
{
    return CrossDcInfraPolicy();
}

void
CrossDcAlgo::NotifyPktEnqueue(uint32_t ifIndex, uint32_t qIndex, Ptr<const Packet> p)
{
    // 默认空实现:算法按需覆写
}

void
CrossDcAlgo::NotifyPktDequeue(uint32_t ifIndex, uint32_t qIndex, Ptr<const Packet> p)
{
    // 默认空实现:算法按需覆写
}

void
CrossDcAlgo::NotifyPeriodicTick(Time now)
{
    // 默认空实现:算法按需覆写
}

void
CrossDcAlgo::NotifyCustomFeedback(uint8_t fbType, Ptr<const Packet> p, uint32_t ifIndex)
{
    // 默认空实现:算法按需覆写
}

} // namespace ns3
