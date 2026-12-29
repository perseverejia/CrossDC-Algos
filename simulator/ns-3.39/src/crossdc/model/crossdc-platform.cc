/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */

#include "crossdc-platform.h"

#include "ns3/log.h"

#include <utility>

namespace ns3 {

NS_LOG_COMPONENT_DEFINE("CrossDcPlatform");

NS_OBJECT_ENSURE_REGISTERED(CrossDcPlatform);

TypeId
CrossDcPlatform::GetTypeId(void)
{
    static TypeId tid = TypeId("ns3::CrossDcPlatform")
                            .SetParent<Object>()
                            .SetGroupName("CrossDC");
    return tid;
}

CrossDcPlatform::CrossDcPlatform()
{
    NS_LOG_FUNCTION(this);
}

CrossDcPlatform::~CrossDcPlatform()
{
    NS_LOG_FUNCTION(this);
}

Ptr<CrossDcPlatform>
CrossDcPlatform::GetDefault(void)
{
    static Ptr<CrossDcPlatform> g_platform = CreateObject<CrossDcPlatform>();
    return g_platform;
}

void
CrossDcPlatform::RegisterAlgo(uint32_t ccMode, const std::string &algoName,
                              AlgoCreator creator)
{
    auto it = m_registry.find(ccMode);
    if (it != m_registry.end())
    {
        NS_LOG_WARN("CrossDcPlatform: CC_MODE " << ccMode << " already registered as '"
                                                << it->second.name << "', overriding with '"
                                                << algoName << "'");
    }
    m_registry[ccMode] = AlgoEntry{algoName, std::move(creator)};
    NS_LOG_INFO("CrossDcPlatform: registered algorithm '" << algoName << "' for CC_MODE "
                                                          << ccMode);
}

bool
CrossDcPlatform::HasAlgo(uint32_t ccMode) const
{
    return m_registry.find(ccMode) != m_registry.end();
}

std::string
CrossDcPlatform::GetAlgoName(uint32_t ccMode) const
{
    auto it = m_registry.find(ccMode);
    return it == m_registry.end() ? std::string() : it->second.name;
}

bool
CrossDcPlatform::Install(uint32_t ccMode, const NodeContainer &switches,
                         const std::string &algoConfFile)
{
    NS_LOG_FUNCTION(this << ccMode << algoConfFile);

    auto it = m_registry.find(ccMode);
    if (it == m_registry.end())
    {
        NS_LOG_WARN("CrossDcPlatform: no algorithm registered for CC_MODE "
                    << ccMode << ", skipping Install");
        return false;
    }

    if (m_installedInThisRun)
    {
        NS_LOG_WARN("CrossDcPlatform: algorithm already installed in this run, "
                    "ignoring repeated Install for CC_MODE " << ccMode);
        return false;
    }

    // 实例化 + 加载算法私有配置
    Ptr<CrossDcAlgo> algo = it->second.creator();
    algo->LoadConfig(algoConfFile);

    // TODO(算法接入阶段):按拓扑角色对交换机调用 AttachNode(role, node)
    // TODO(算法接入阶段):统一执行 algo->GetInfraPolicy()(扩 headroom / 禁 WAN PFC / 关 ECN)
    // TODO(算法接入阶段):连接交换机事件回调到本平台的 Notify* 分发入口

    m_installed.push_back(algo);
    m_installedInThisRun = true;

    NS_LOG_INFO("CrossDcPlatform: installed algorithm '" << it->second.name << "' (CC_MODE "
                                                         << ccMode << ")");
    return true;
}

void
CrossDcPlatform::NotifyPktEnqueue(uint32_t ifIndex, uint32_t qIndex, Ptr<const Packet> p)
{
    for (const auto &algo : m_installed)
    {
        algo->NotifyPktEnqueue(ifIndex, qIndex, p);
    }
}

void
CrossDcPlatform::NotifyPktDequeue(uint32_t ifIndex, uint32_t qIndex, Ptr<const Packet> p)
{
    for (const auto &algo : m_installed)
    {
        algo->NotifyPktDequeue(ifIndex, qIndex, p);
    }
}

void
CrossDcPlatform::NotifyPeriodicTick(Time now)
{
    for (const auto &algo : m_installed)
    {
        algo->NotifyPeriodicTick(now);
    }
}

void
CrossDcPlatform::NotifyCustomFeedback(uint8_t fbType, Ptr<const Packet> p, uint32_t ifIndex)
{
    for (const auto &algo : m_installed)
    {
        algo->NotifyCustomFeedback(fbType, p, ifIndex);
    }
}

} // namespace ns3
