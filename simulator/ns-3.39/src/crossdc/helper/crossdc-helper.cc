/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */

#include "crossdc-helper.h"

#include "ns3/crossdc-platform.h"
#include "ns3/log.h"

namespace ns3 {

NS_LOG_COMPONENT_DEFINE("CrossDcHelper");

bool
CrossDcHelper::Install(uint32_t ccMode, const NodeContainer &switches,
                       const std::string &algoConfFile)
{
    NS_LOG_FUNCTION(ccMode << algoConfFile);
    return CrossDcPlatform::GetDefault()->Install(ccMode, switches, algoConfFile);
}

bool
CrossDcHelper::HasAlgo(uint32_t ccMode)
{
    return CrossDcPlatform::GetDefault()->HasAlgo(ccMode);
}

std::string
CrossDcHelper::GetAlgoName(uint32_t ccMode)
{
    return CrossDcPlatform::GetDefault()->GetAlgoName(ccMode);
}

} // namespace ns3
