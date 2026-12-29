/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * CrossDC-Algos 平台版主函数(瘦身版)
 *
 * 与旧版(2267 行)的差异:
 * - 算法私有配置键(以 DCIEXT_、EPFC_、GRC_、THEMIS_、GATEWAY_、ATC_、BIFROST_ 为前缀)全部移出,
 *   各算法只读自己的 config/algos/<name>.txt;
 * - 交换机侧算法初始化(cc_mode 12/13/14/15/16/17/18/19 分支)全部下沉到
 *   CrossDcPlatform,主函数只保留一行 CrossDcHelper::Install(cc_mode, switches, conf);
 * - 周期反馈 tick 由平台统一调度(算法在 AttachNode 后由平台启动 NotifyPeriodicTick);
 * - 保留:多 DC 拓扑解析、IP 自动分配、路由审查、RDMA 端点安装(CcMode 透传)、
 *   CDF 背景流 + 查询流、队列/瓶颈/PFC 监控。
 */

#undef PGO_TRAINING
#define PATH_TO_PGO_CONFIG "path_to_pgo_config"

#include <iostream>
#include <fstream>
#include <unordered_map>
#include <set>
#include <map>
#include <time.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <filesystem>
#include "ns3/core-module.h"
#include "ns3/crossdc-helper.h"
#include "ns3/crossdc-module.h"
#include "ns3/qbb-helper.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/applications-module.h"
#include "ns3/internet-module.h"
#include "ns3/global-route-manager.h"
#include "ns3/ipv4-static-routing-helper.h"
#include "ns3/packet.h"
#include "ns3/error-model.h"
#include <ns3/rdma.h>
#include <ns3/rdma-client.h>
#include <ns3/rdma-client-helper.h>
#include <ns3/rdma-driver.h>
#include <ns3/switch-node.h>
#include <ns3/sim-setting.h>

extern "C"
{
#include "cdf.h"
}

#include "workload-generator.h"

#define LINK_CAPACITY_BASE 1000000000lu

using namespace ns3;
using namespace std;

NS_LOG_COMPONENT_DEFINE("GENERIC_SIMULATION");

// ==================== 公共仿真配置(platform.txt 可覆盖) ====================
uint32_t cc_mode = 1;
bool enable_qcn = true;
uint32_t packet_payload_size = 1000, l2_chunk_size = 0, l2_ack_interval = 0;
double pause_time = 5, simulator_stop_time = 3.01;
uint32_t query_auto_stop = 1; // 1: 查询流完成后自动停止仿真
std::string data_rate, link_delay, topology_file, flow_file, trace_file, trace_output_file;
std::string fct_output_file = "fct.txt";
std::string pfc_output_file = "pfc.txt";

// ===== 端点(RdmaHw)公共参数:端点型算法(DCQCN/HPCC/TIMELY/PowerTCP)仍走原生 CcMode =====
double alpha_resume_interval = 55, rp_timer, ewma_gain = 1 / 16;
double rate_decrease_interval = 4;
uint32_t fast_recovery_times = 5;
bool dcqcn_byte_recovery_enabled = false;
uint64_t dcqcn_byte_recovery_threshold = 150 * 1024;
std::string rate_ai, rate_hai, min_rate = "100Mb/s";
std::string dctcp_rate_ai = "1000Mb/s";
bool clamp_target_rate = false, l2_back_to_zero = false;
double error_rate_per_link = 0.0;
uint32_t has_win = 1;
uint32_t global_t = 1;
uint32_t mi_thresh = 5;
bool var_win = false, fast_react = true;
bool multi_rate = true;
bool sample_feedback = false;
double pint_log_base = 1.05;
double pint_prob = 1.0;
double u_target = 0.95;
uint32_t int_multi = 1;
bool rate_bound = true;
uint32_t ack_high_prio = 0;
uint64_t link_down_time = 0;
uint32_t link_down_A = 0, link_down_B = 0;

// ===== 缓冲与监控 =====
uint32_t enable_trace = 1;
uint32_t buffer_size = 16;
uint32_t pfc_ingress_pool_mb = 0;
double pfc_ingress_alpha = 1.0 / 8;
uint64_t nic_delay_ns = 15000; // 网卡处理延迟(纳秒)
uint32_t qlen_dump_interval = 100000000, qlen_mon_interval = 100;
uint64_t qlen_mon_start = 2000000000, qlen_mon_end = 2100000000;
string qlen_mon_file;
// 指定监控队列长度的交换机 ID 列表(为空则监控所有交换机)
std::set<uint32_t> qlen_mon_switches;
// 瓶颈队列监控(记录全局队列最大的非 DCI 交换机)
uint32_t bottleneck_mon_interval = 40000; // ns
string bottleneck_mon_file;

// ==================== 多 DC 拓扑上下文(拓扑解析产物) ====================
set<uint32_t> dci_switches;             // DCI 交换机 ID 集合(长链路两端)
map<uint32_t, uint32_t> g_switchToDc;   // 交换机 ID -> DC ID
map<uint32_t, uint32_t> g_hostToDc;     // 主机 ID -> DC ID

// WAN 拓扑上下文(由拓扑解析填充;将来经 CrossDcHelper 暴露给算法)
uint64_t g_longDistanceRtt = 0;   // 长链路 RTT(ns)
uint64_t longHaulBandwidth = 0;   // 长链路带宽(bps)
Time longHaulDelay = MicroSeconds(0);

// ==================== 跨域流判定 ====================
/**
 * 统一的跨域流判断:源/目的节点 DC 归属不同则为跨域流。
 */
inline bool IsCrossDcFlow(uint32_t srcId, uint32_t dstId)
{
    auto findDc = [](uint32_t id, uint32_t &dc) -> bool {
        auto h = g_hostToDc.find(id);
        if (h != g_hostToDc.end())
        {
            dc = h->second;
            return true;
        }
        auto s = g_switchToDc.find(id);
        if (s != g_switchToDc.end())
        {
            dc = s->second;
            return true;
        }
        return false;
    };
    uint32_t srcDc, dstDc;
    return findDc(srcId, srcDc) && findDc(dstId, dstDc) && srcDc != dstDc;
}

unordered_map<uint64_t, uint32_t> rate2kmax, rate2kmin;
unordered_map<uint64_t, double> rate2pmax;

/************************************************
 * Runtime variables
 ***********************************************/
std::ifstream topof, flowf, tracef;

NodeContainer n;
NetDeviceContainer switchToSwitchInterfaces;
std::map<uint32_t, std::map<uint32_t, std::vector<Ptr<QbbNetDevice>>>> switchToSwitch;

std::map<uint32_t, uint32_t> switchNumToId;
std::map<uint32_t, uint32_t> switchIdToNum;
std::map<uint32_t, NetDeviceContainer> switchUp;
std::map<uint32_t, NetDeviceContainer> switchDown;
std::map<uint32_t, NetDeviceContainer> sourceNodes;

NodeContainer servers;
NodeContainer tors;

uint64_t nic_rate;
uint64_t maxRtt, maxBdp, minRtt = 1e9;

// Interface/FlowInput 结构体在 workload-generator.h 中定义
map<Ptr<Node>, map<Ptr<Node>, Interface>> nbr2if;
map<Ptr<Node>, map<Ptr<Node>, vector<Ptr<Node>>>> nextHop;
map<Ptr<Node>, map<Ptr<Node>, uint64_t>> pairDelay;
map<Ptr<Node>, map<Ptr<Node>, uint64_t>> pairTxDelay;
map<uint32_t, map<uint32_t, uint64_t>> pairBw;
map<Ptr<Node>, map<Ptr<Node>, uint64_t>> pairBdp;
map<uint32_t, map<uint32_t, uint64_t>> pairRtt;

std::vector<Ipv4Address> serverAddress;

std::unordered_map<uint32_t, unordered_map<uint32_t, uint16_t>> portNumder;
std::unordered_map<uint32_t, unordered_map<uint32_t, uint16_t>> DestportNumder;

std::vector<uint32_t> allHostIds;
std::vector<uint32_t> hostFacingLeafIds;
std::map<uint32_t, std::vector<uint32_t>> leafToHostIds;
std::map<uint32_t, uint64_t> leafDownlinkCapacityBps;
std::map<uint32_t, uint64_t> leafUplinkCapacityBps;
uint32_t FAN = 5;

// 查询流完成计数与自动停止
uint32_t g_queryFlowCompleted = 0;
uint32_t g_totalQueryFlows = 0;
bool g_simulationStopped = false;

// 查询流 FCT 输出文件
FILE *g_queryFlowFctFile = nullptr;
// 全部流逐周期接收吞吐输出文件(PrintResultsFlow 落盘,results/throughput/)
FILE *g_flowTpFile = nullptr;

FlowInput flow_input = {0};
uint32_t flow_num;
std::vector<FlowInput> flows; // 全部流记录(含实际分配的 sport)

// 全局映射:IP -> 节点 ID(AutoAssignTopologyIps 填充)
map<uint32_t, uint32_t> ipToNodeIdMap;

/**
 * 端点型算法名称(平台未注册时的后备命名,用于结果文件前缀)。
 * 与旧版映射一致;平台注册的算法名优先。
 */
static std::string
EndpointAlgoName(uint32_t mode)
{
    switch (mode)
    {
    case 1: return "dcqcn";
    case 3: return "hpcc";
    case 4: return "powertcp";
    case 7: return "timely";
    case 10: return "dctcp";
    case 17: return "epfc";
    default: return "unknown";
    }
}

void ReadFlowInput()
{
    if (flow_input.idx < flow_num)
    {
        flowf >> flow_input.src >> flow_input.dst >> flow_input.pg >> flow_input.dport >>
            flow_input.maxPacketCount >> flow_input.start_time;
        NS_ASSERT(n.Get(flow_input.src)->GetNodeType() == 0 && n.Get(flow_input.dst)->GetNodeType() == 0);
        flows.push_back(flow_input); // port 由 ScheduleFlowInputs 回填
    }
}

void ScheduleFlowInputs()
{
    while (flow_input.idx < flow_num && Seconds(flow_input.start_time) <= Simulator::Now())
    {
        uint32_t port = portNumder[flow_input.src][flow_input.dst]++;
        flows[flow_input.idx].port = port;
        RdmaClientHelper clientHelper(flow_input.pg, serverAddress[flow_input.src],
                                      serverAddress[flow_input.dst], port, flow_input.dport,
                                      flow_input.maxPacketCount,
                                      has_win ? (global_t == 1 ? maxBdp : pairBdp[n.Get(flow_input.src)][n.Get(flow_input.dst)]) : 0,
                                      global_t == 1 ? maxRtt : pairRtt[flow_input.src][flow_input.dst],
                                      Simulator::GetMaximumSimulationTime());
        ApplicationContainer appCon = clientHelper.Install(n.Get(flow_input.src));
        appCon.Start(Seconds(0));
        flow_input.idx++;
        ReadFlowInput();
    }
    if (flow_input.idx < flow_num)
    {
        Simulator::Schedule(Seconds(flow_input.start_time) - Simulator::Now(), ScheduleFlowInputs);
    }
    else
    {
        flowf.close();
    }
}

/**
 * 自动识别拓扑并为所有交换机和主机分配真实 IP。
 * 掩码 255.255.0.0;规则:11.{dc_id}.{local_id/256}.{local_id%256},local_id 从 1 起。
 * 数据中心划分:BFS 连通分量,长链路两端(DCI 交换机)之间的链路视为跨 DC 边。
 */
void AutoAssignTopologyIps(NodeContainer &nodes)
{
    // 第1步: 收集交换机与交换机间链路
    vector<uint32_t> switchIds;
    for (uint32_t i = 0; i < nodes.GetN(); i++)
    {
        if (nodes.Get(i)->GetNodeType() == 1)
            switchIds.push_back(nodes.Get(i)->GetId());
    }

    map<pair<uint32_t, uint32_t>, uint64_t> interSwitchLinks;
    for (auto it = nbr2if.begin(); it != nbr2if.end(); it++)
    {
        Ptr<Node> src = it->first;
        if (src->GetNodeType() != 1)
            continue;
        for (auto jt = it->second.begin(); jt != it->second.end(); jt++)
        {
            Ptr<Node> dst = jt->first;
            if (dst->GetNodeType() != 1)
                continue;
            if (src->GetId() < dst->GetId())
                interSwitchLinks[{src->GetId(), dst->GetId()}] = jt->second.delay;
        }
    }

    // 第2步: BFS 划分数据中心(跨 DC 链路 = 两端均为 DCI 交换机的链路)
    map<uint32_t, bool> visited;
    uint32_t dcId = 0;
    for (uint32_t swId : switchIds)
    {
        if (visited[swId])
            continue;
        queue<uint32_t> q;
        q.push(swId);
        visited[swId] = true;
        g_switchToDc[swId] = dcId;
        while (!q.empty())
        {
            uint32_t curr = q.front();
            q.pop();
            for (auto &link : interSwitchLinks)
            {
                uint32_t src = link.first.first, dst = link.first.second;
                uint32_t neighbor = 0;
                if (src == curr)
                    neighbor = dst;
                else if (dst == curr)
                    neighbor = src;
                else
                    continue;
                if (dci_switches.count(src) > 0 && dci_switches.count(dst) > 0)
                    continue; // 跨 DC 链路,不并入同一 DC
                if (!visited[neighbor])
                {
                    visited[neighbor] = true;
                    g_switchToDc[neighbor] = dcId;
                    q.push(neighbor);
                }
            }
        }
        dcId++;
    }
    std::cout << "[TOPO BFS] Total " << dcId << " datacenters discovered." << std::endl;

    // 第3步: 主机归属(取其邻居交换机所属 DC)
    for (uint32_t i = 0; i < nodes.GetN(); i++)
    {
        Ptr<Node> node = nodes.Get(i);
        if (node->GetNodeType() != 0)
            continue;
        set<uint32_t> connectedDcs;
        for (auto it = nbr2if[node].begin(); it != nbr2if[node].end(); it++)
        {
            if (it->first->GetNodeType() == 1)
            {
                auto swIt = g_switchToDc.find(it->first->GetId());
                if (swIt != g_switchToDc.end())
                    connectedDcs.insert(swIt->second);
            }
        }
        if (!connectedDcs.empty())
            g_hostToDc[node->GetId()] = *connectedDcs.begin();
        else
            std::cerr << "Warning: Host " << node->GetId() << " not connected to any switch!" << std::endl;
    }

    // 第4步: 分配真实 IP(每个 DC 独立计数,从 1 起,避开 .0)
    map<uint32_t, uint32_t> dcLocalIpCounter;
    for (uint32_t i = 0; i < nodes.GetN(); i++)
    {
        Ptr<Node> node = nodes.Get(i);
        uint32_t nodeId = node->GetId();
        auto assignIp = [&](uint32_t dc, uint32_t &localId) {
            char ipStr[32];
            sprintf(ipStr, "11.%d.%d.%d", dc, localId / 256, localId % 256);
            localId++;
            return Ipv4Address(ipStr);
        };
        if (node->GetNodeType() == 1)
        {
            auto dcIt = g_switchToDc.find(nodeId);
            if (dcIt == g_switchToDc.end())
                continue;
            uint32_t &cnt = dcLocalIpCounter[dcIt->second];
            Ipv4Address ip = assignIp(dcIt->second, cnt);
            DynamicCast<SwitchNode>(node)->SetSwitchRealIp(ip);
            ipToNodeIdMap[ip.Get()] = nodeId;
        }
        else if (node->GetNodeType() == 0)
        {
            auto dcIt = g_hostToDc.find(nodeId);
            if (dcIt == g_hostToDc.end())
                continue;
            uint32_t &cnt = dcLocalIpCounter[dcIt->second];
            Ipv4Address ip = assignIp(dcIt->second, cnt);
            if (nodeId < serverAddress.size())
                serverAddress[nodeId] = ip;
            ipToNodeIdMap[ip.Get()] = nodeId;
        }
    }
}

/** 从 IP 提取节点 ID(qp_finish 用),未命中返回 0 并告警 */
uint32_t ip_to_node_id(Ipv4Address ip)
{
    auto it = ipToNodeIdMap.find(ip.Get());
    if (it != ipToNodeIdMap.end())
        return it->second;
    std::cerr << "Warning: IP " << ip << " not found in ipToNodeIdMap!" << std::endl;
    return 0;
}

/**
 * QP 完成回调:FCT 输出 + 查询流专项记录 + 全部查询流完成后自动停仿真。
 */
void qp_finish(FILE *fout, Ptr<RdmaQueuePair> q)
{
    uint32_t sid = ip_to_node_id(q->sip), did = ip_to_node_id(q->dip);
    uint64_t base_rtt = pairRtt[sid][did], b = pairBw[sid][did];
    uint32_t total_bytes = q->m_size + ((q->m_size - 1) / packet_payload_size + 1) *
                                           (CustomHeader::GetStaticWholeHeaderSize() - IntHeader::GetStaticSize());
    uint64_t standalone_fct = base_rtt + total_bytes * 8000000000lu / b;

    // 识别查询流(按 sip+dip+dport 匹配 flows 中的 is_query_flow 记录)
    bool is_query = false;
    const FlowInput *query_flow_info = nullptr;
    for (const auto &flow : flows)
    {
        if (serverAddress[flow.src].Get() == q->sip.Get() &&
            serverAddress[flow.dst].Get() == q->dip.Get() &&
            flow.dport == q->dport && flow.is_query_flow)
        {
            is_query = true;
            query_flow_info = &flow;
            break;
        }
    }

    // 通用 FCT 行:sip dip sport dport size(B) start_time fct standalone_fct is_query
    fprintf(fout, "%08x %08x %u %u %lu %lu %lu %lu %d\n", q->sip.Get(), q->dip.Get(),
            q->sport, q->dport, q->m_size, q->startTime.GetTimeStep(),
            (Simulator::Now() - q->startTime).GetTimeStep(), standalone_fct, is_query ? 1 : 0);
    fflush(fout);

    // 查询流专项 FCT(带 is_cross_dc 标志)
    if (is_query && query_flow_info && g_queryFlowFctFile != nullptr)
    {
        bool cross_dc = IsCrossDcFlow(sid, did);
        fprintf(g_queryFlowFctFile, "%u %u %lu %lu %lu %lu %lu %d\n",
                query_flow_info->src, query_flow_info->dst, query_flow_info->pg,
                query_flow_info->dport, query_flow_info->maxPacketCount,
                q->startTime.GetTimeStep(),
                (Simulator::Now() - q->startTime).GetTimeStep(), cross_dc ? 1 : 0);
        fflush(g_queryFlowFctFile);
    }

    // 全部查询流完成 -> 1ms 宽限后停止仿真
    if (is_query)
    {
        g_queryFlowCompleted++;
        std::cout << "[QUERY FLOW] Completed " << g_queryFlowCompleted << "/" << g_totalQueryFlows
                  << " at " << Simulator::Now().GetSeconds() << "s" << std::endl;
        if (query_auto_stop && g_queryFlowCompleted >= g_totalQueryFlows && !g_simulationStopped)
        {
            g_simulationStopped = true;
            std::cout << "[QUERY FLOW] All query flows completed! Stopping simulation..." << std::endl;
            Simulator::Stop(Seconds(0.001));
        }
    }

    // 移除接收端 rxQp
    Ptr<Node> dstNode = n.Get(did);
    Ptr<RdmaDriver> rdma = dstNode->GetObject<RdmaDriver>();
    rdma->m_rdma->DeleteRxQp(q->sip.Get(), q->m_pg, q->sport);
}

void get_pfc(FILE *fout, Ptr<QbbNetDevice> dev, uint32_t type)
{
    fprintf(fout, "%lu %u %u %u %u\n", Simulator::Now().GetTimeStep(), dev->GetNode()->GetId(),
            dev->GetNode()->GetNodeType(), dev->GetIfIndex(), type);
}

struct QlenDistribution
{
    vector<uint32_t> cnt;
    void add(uint32_t qlen)
    {
        uint32_t kb = qlen / 1000;
        if (cnt.size() < kb + 1)
            cnt.resize(kb + 1);
        cnt[kb]++;
    }
};
map<uint32_t, map<uint32_t, QlenDistribution>> queue_result;

void monitor_buffer(FILE *qlen_output, NodeContainer *nodes)
{
    for (uint32_t i = 0; i < nodes->GetN(); i++)
    {
        if (nodes->Get(i)->GetNodeType() == 1)
        {
            Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(nodes->Get(i));
            if (queue_result.find(i) == queue_result.end())
                queue_result[i];
            for (uint32_t j = 1; j < sw->GetNDevices(); j++)
            {
                uint32_t size = 0;
                for (uint32_t k = 0; k < SwitchMmu::qCnt; k++)
                    size += sw->m_mmu->egress_bytes[j][k];
                queue_result[i][j].add(size);
            }
        }
    }
    if (Simulator::Now().GetTimeStep() % qlen_dump_interval == 0)
    {
        fprintf(qlen_output, "time: %lu\n", Simulator::Now().GetTimeStep());
        for (auto &it0 : queue_result)
            for (auto &it1 : it0.second)
            {
                fprintf(qlen_output, "%u %u", it0.first, it1.first);
                auto &dist = it1.second.cnt;
                for (uint32_t i = 0; i < dist.size(); i++)
                    fprintf(qlen_output, " %u", dist[i]);
                fprintf(qlen_output, "\n");
            }
        fflush(qlen_output);
    }
    if (Simulator::Now().GetTimeStep() < qlen_mon_end)
        Simulator::Schedule(NanoSeconds(qlen_mon_interval), &monitor_buffer, qlen_output, nodes);
}

/**
 * 瓶颈队列监控:每 bottleneck_mon_interval 采样一次,
 * 记录所有非 DCI 交换机中队列最大的 (交换机, 端口)。
 */
void monitor_bottleneck_queue(FILE *output, NodeContainer *nodes)
{
    uint32_t max_sw = 0, max_port = 0, max_q = 0;
    for (uint32_t i = 0; i < nodes->GetN(); i++)
    {
        if (nodes->Get(i)->GetNodeType() != 1)
            continue;
        if (dci_switches.count(i) > 0)
            continue; // 跳过 DCI 交换机
        Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(nodes->Get(i));
        for (uint32_t j = 1; j < sw->GetNDevices(); j++)
        {
            uint32_t qsize = 0;
            for (uint32_t k = 0; k < SwitchMmu::qCnt; k++)
                qsize += sw->m_mmu->egress_bytes[j][k];
            if (qsize > max_q)
            {
                max_q = qsize;
                max_sw = i;
                max_port = j;
            }
        }
    }
    fprintf(output, "%lu %u %u %u\n", Simulator::Now().GetTimeStep(), max_sw, max_port, max_q);
    fflush(output);
    Simulator::Schedule(NanoSeconds(bottleneck_mon_interval), &monitor_bottleneck_queue, output, nodes);
}

void CalculateRoute(Ptr<Node> host)
{
    vector<Ptr<Node>> q;
    map<Ptr<Node>, int> dis;
    map<Ptr<Node>, uint64_t> delay;
    map<Ptr<Node>, uint64_t> txDelay;
    map<Ptr<Node>, uint64_t> bw;
    q.push_back(host);
    dis[host] = 0;
    delay[host] = 0;
    txDelay[host] = 0;
    bw[host] = 0xfffffffffffffffflu;
    for (int i = 0; i < (int)q.size(); i++)
    {
        Ptr<Node> now = q[i];
        int d = dis[now];
        for (auto it = nbr2if[now].begin(); it != nbr2if[now].end(); it++)
        {
            if (!it->second.up)
                continue;
            Ptr<Node> next = it->first;
            if (dis.find(next) == dis.end())
            {
                dis[next] = d + 1;
                delay[next] = delay[now] + it->second.delay;
                txDelay[next] = txDelay[now] + packet_payload_size * 1000000000lu * 8 / it->second.bw;
                bw[next] = std::min(bw[now], it->second.bw);
                if (next->GetNodeType())
                    q.push_back(next);
            }
            if (d + 1 == dis[next])
            {
                nextHop[next][host].push_back(now);
            }
        }
    }
    for (auto it : delay)
        pairDelay[it.first][host] = it.second;
    for (auto it : txDelay)
        pairTxDelay[it.first][host] = it.second;
    for (auto it : bw)
        pairBw[it.first->GetId()][host->GetId()] = it.second;
}

void CalculateRoutes(NodeContainer &nodes)
{
    for (int i = 0; i < (int)nodes.GetN(); i++)
    {
        if (nodes.Get(i)->GetNodeType() == 0)
            CalculateRoute(nodes.Get(i));
    }
}

void SetRoutingEntries()
{
    for (auto i = nextHop.begin(); i != nextHop.end(); i++)
    {
        Ptr<Node> node = i->first;
        auto &table = i->second;
        for (auto j = table.begin(); j != table.end(); j++)
        {
            Ptr<Node> dst = j->first;
            // 目的 IP 用 serverAddress(真实 IP);交换机取接口 IP
            uint32_t dstNodeId = dst->GetId();
            Ipv4Address dstAddr;
            if (dst->GetNodeType() == 0 && dstNodeId < serverAddress.size())
                dstAddr = serverAddress[dstNodeId];
            else
                dstAddr = dst->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();
            vector<Ptr<Node>> nexts = j->second;
            for (int k = 0; k < (int)nexts.size(); k++)
            {
                Ptr<Node> next = nexts[k];
                uint32_t interface = nbr2if[node][next].idx;
                if (node->GetNodeType())
                    DynamicCast<SwitchNode>(node)->AddTableEntry(dstAddr, interface);
                else
                    node->GetObject<RdmaDriver>()->m_rdma->AddTableEntry(dstAddr, interface);
            }
        }
    }
}

void TakeDownLink(NodeContainer nodes, Ptr<Node> a, Ptr<Node> b)
{
    if (!nbr2if[a][b].up)
        return;
    nbr2if[a][b].up = nbr2if[b][a].up = false;
    nextHop.clear();
    CalculateRoutes(nodes);
    for (uint32_t i = 0; i < nodes.GetN(); i++)
    {
        if (nodes.Get(i)->GetNodeType() == 1)
            DynamicCast<SwitchNode>(nodes.Get(i))->ClearTable();
        else
            nodes.Get(i)->GetObject<RdmaDriver>()->m_rdma->ClearTable();
    }
    DynamicCast<QbbNetDevice>(a->GetDevice(nbr2if[a][b].idx))->TakeDown();
    DynamicCast<QbbNetDevice>(b->GetDevice(nbr2if[b][a].idx))->TakeDown();
    SetRoutingEntries();
    for (uint32_t i = 0; i < nodes.GetN(); i++)
    {
        if (nodes.Get(i)->GetNodeType() == 0)
            nodes.Get(i)->GetObject<RdmaDriver>()->m_rdma->RedistributeQp();
    }
}

uint64_t get_nic_rate(NodeContainer &nodes)
{
    for (uint32_t i = 0; i < nodes.GetN(); i++)
        if (nodes.Get(i)->GetNodeType() == 0)
            return DynamicCast<QbbNetDevice>(nodes.Get(i)->GetDevice(1))->GetDataRate().GetBitRate();
    return 0;
}

/**
 * per-flow 接收侧吞吐采样:按 delay 差分 m_recv_bytes 计算 goodput。
 */
void PrintResultsFlow(double delay)
{
    for (auto &fi : flows)
    {
        Ptr<Node> dstNode = n.Get(fi.dst);
        Ptr<RdmaDriver> rdma = dstNode->GetObject<RdmaDriver>();
        if (rdma == NULL || rdma->m_rdma == NULL)
            continue;
        // GetRxQp 形参顺序(注意):sip=接收端IP, dip=发送端IP, sport=接收端dport, dport=发送端sport
        Ptr<RdmaRxQueuePair> rxQp = rdma->m_rdma->GetRxQp(
            serverAddress[fi.dst].Get(), serverAddress[fi.src].Get(), fi.dport,
            (uint16_t)fi.port, (uint16_t)fi.pg, false);
        if (rxQp == NULL)
            continue;
        uint64_t current = rxQp->m_recv_bytes;
        uint64_t last = fi.last_recv_bytes;
        fi.last_recv_bytes = current;
        if (last == 0)
            continue; // 首次采样只记基线
        double throughput = (current >= last) ? double(current - last) * 8.0 / delay : 0.0;
        std::cout << "[FLOW TP] Src " << fi.src << " Dst " << fi.dst << " pg " << fi.pg
                  << " sport " << fi.port << " dport " << fi.dport << " throughput " << throughput
                  << " time " << Simulator::Now().GetSeconds() << " m_recv_bytes " << current
                  << std::endl;
        if (g_flowTpFile != nullptr)
        {
            fprintf(g_flowTpFile,
                    "[FLOW TP] Src %u Dst %u pg %u sport %u dport %u throughput %.3f time %.6f m_recv_bytes %lu\n",
                    fi.src, fi.dst, fi.pg, fi.port, fi.dport,
                    throughput, Simulator::Now().GetSeconds(), (unsigned long)current);
            fflush(g_flowTpFile);
        }
    }
    Simulator::Schedule(Seconds(delay), PrintResultsFlow, delay);
}

// ==================================================================================
// main:平台版只负责 拓扑/端点/流量/监控;跨域算法安装 = CrossDcHelper::Install 一行
// ==================================================================================
int main(int argc, char *argv[])
{
    clock_t begint, endt;
    begint = clock();
    std::ifstream conf;
    bool wien = false;      // PowerTCP 启用标志(ccMode=4 自动启用,端点行为)
    bool delayWien = false; // Theta-PowerTCP 启用标志

    uint32_t SERVER_COUNT = 0;
    uint32_t LEAF_COUNT = 0;
    uint32_t SPINE_COUNT = 0;
    uint64_t LEAF_SERVER_CAPACITY = 0;
    uint64_t SPINE_LEAF_CAPACITY = 0;
    double START_TIME = 0.001;
    double FLOW_LAUNCH_END_TIME = 0.045;
    double load = 0.2;
    unsigned randomSeed = 7;
    uint32_t algorithm = 1;
    uint32_t windowCheck = 1;
    std::string queryFlowFile = "examples/CrossDC-Algos/config/query-flow/query-flow.txt";
    std::string queryFlowFctFile = "";
    std::string cdfFileName = "examples/CrossDC-Algos/config/workload/Alistorage.txt";
    std::string confFile = "examples/CrossDC-Algos/config/platform.txt";
    std::string topologyFileOverride = "";
    std::string queryFlowFileOverride = "";
    // ePFC(ccMode=17) 探测与速率控制(实现在 src/crossdc; 开启后普通交换机生成 0xFB 探测包, DCI 消费并执行定向 PFC)
    bool epfcEnabled = false;
    uint32_t epfcPeriodUs = 40;
    double epfcThRatio = 0.9;
    double epfcProb = 0.1;
    double epfcAlpha = 0.25;

    CommandLine cmd;
    cmd.AddValue("conf", "platform config file path", confFile);
    cmd.AddValue("algorithm", "CC mode selection (overrides CC_MODE in config)", algorithm);
    cmd.AddValue("randomSeed", "Random seed, 0 for time-based seed", randomSeed);
    cmd.AddValue("SERVER_COUNT", "max servers per discovered host-facing leaf, 0 means all", SERVER_COUNT);
    cmd.AddValue("LEAF_COUNT", "max discovered host-facing leaves to use, 0 means all", LEAF_COUNT);
    cmd.AddValue("SPINE_COUNT", "fallback uplink count when topology capacity cannot be inferred", SPINE_COUNT);
    cmd.AddValue("LEAF_SERVER_CAPACITY", "fallback leaf-server capacity in Gbps if <1e9, or bps", LEAF_SERVER_CAPACITY);
    cmd.AddValue("SPINE_LEAF_CAPACITY", "fallback spine-leaf capacity in Gbps if <1e9, or bps", SPINE_LEAF_CAPACITY);
    cmd.AddValue("fctOutputFile", "FCT output file path", fct_output_file);
    cmd.AddValue("pfcOutputFile", "PFC output file path", pfc_output_file);
    cmd.AddValue("queryFlowFctFile", "Query flow FCT output file path", queryFlowFctFile);
    cmd.AddValue("windowCheck", "windowCheck", windowCheck);
    cmd.AddValue("topologyFile", "Override TOPOLOGY_FILE in config", topologyFileOverride);
    cmd.AddValue("queryFlowFile", "Override QUERY_FLOW_FILE in config", queryFlowFileOverride);
    cmd.Parse(argc, argv);

    if (LEAF_SERVER_CAPACITY > 0 && LEAF_SERVER_CAPACITY < LINK_CAPACITY_BASE)
        LEAF_SERVER_CAPACITY *= LINK_CAPACITY_BASE;
    if (SPINE_LEAF_CAPACITY > 0 && SPINE_LEAF_CAPACITY < LINK_CAPACITY_BASE)
        SPINE_LEAF_CAPACITY *= LINK_CAPACITY_BASE;
    if (randomSeed == 0)
        srand((unsigned)time(NULL));
    else
        srand(randomSeed);

    // ============ 配置解析:仅公共键;未知键(旧算法键)整行丢弃保持对齐 ============
    conf.open(confFile.c_str());
    while (!conf.eof())
    {
        std::string key;
        conf >> key;
        if (conf.eof())
            break; // 正常读到文件尾
        if (conf.fail())
        {
            std::cout << "WARNING: config parse error near token '" << key << "', stop parsing "
                      << confFile << std::endl;
            break;
        }
        if (key.compare("ENABLE_QCN") == 0) { uint32_t v; conf >> v; enable_qcn = v; }
        else if (key.compare("CLAMP_TARGET_RATE") == 0) { uint32_t v; conf >> v; clamp_target_rate = v; }
        else if (key.compare("PAUSE_TIME") == 0) { conf >> pause_time; }
        else if (key.compare("DATA_RATE") == 0) { conf >> data_rate; }
        else if (key.compare("LINK_DELAY") == 0) { conf >> link_delay; }
        else if (key.compare("PACKET_PAYLOAD_SIZE") == 0) { conf >> packet_payload_size; }
        else if (key.compare("L2_CHUNK_SIZE") == 0) { conf >> l2_chunk_size; }
        else if (key.compare("L2_ACK_INTERVAL") == 0) { conf >> l2_ack_interval; }
        else if (key.compare("L2_BACK_TO_ZERO") == 0) { uint32_t v; conf >> v; l2_back_to_zero = v; }
        else if (key.compare("TOPOLOGY_FILE") == 0) { conf >> topology_file; }
        else if (key.compare("FLOW_FILE") == 0) { conf >> flow_file; }
        else if (key.compare("TRACE_FILE") == 0) { conf >> trace_file; }
        else if (key.compare("TRACE_OUTPUT_FILE") == 0) { conf >> trace_output_file; }
        else if (key.compare("SIMULATOR_STOP_TIME") == 0) { conf >> simulator_stop_time; }
        else if (key.compare("ALPHA_RESUME_INTERVAL") == 0) { conf >> alpha_resume_interval; }
        else if (key.compare("RP_TIMER") == 0) { conf >> rp_timer; }
        else if (key.compare("EWMA_GAIN") == 0) { conf >> ewma_gain; }
        else if (key.compare("FAST_RECOVERY_TIMES") == 0) { conf >> fast_recovery_times; }
        else if (key.compare("DCQCN_BYTE_RECOVERY_ENABLED") == 0) { uint32_t v; conf >> v; dcqcn_byte_recovery_enabled = (v != 0); }
        else if (key.compare("DCQCN_BYTE_RECOVERY_THRESHOLD") == 0) { conf >> dcqcn_byte_recovery_threshold; }
        else if (key.compare("RATE_AI") == 0) { conf >> rate_ai; }
        else if (key.compare("RATE_HAI") == 0) { conf >> rate_hai; }
        else if (key.compare("MIN_RATE") == 0) { conf >> min_rate; }
        else if (key.compare("RATE_DECREASE_INTERVAL") == 0) { conf >> rate_decrease_interval; }
        else if (key.compare("FCT_OUTPUT_FILE") == 0) { conf >> fct_output_file; }
        else if (key.compare("HAS_WIN") == 0) { conf >> has_win; }
        else if (key.compare("GLOBAL_T") == 0) { conf >> global_t; }
        else if (key.compare("MI_THRESH") == 0) { conf >> mi_thresh; }
        else if (key.compare("VAR_WIN") == 0) { uint32_t v; conf >> v; var_win = v; }
        else if (key.compare("FAST_REACT") == 0) { uint32_t v; conf >> v; fast_react = v; }
        else if (key.compare("U_TARGET") == 0) { conf >> u_target; }
        else if (key.compare("INT_MULTI") == 0) { conf >> int_multi; }
        else if (key.compare("RATE_BOUND") == 0) { uint32_t v; conf >> v; rate_bound = v; }
        else if (key.compare("ACK_HIGH_PRIO") == 0) { conf >> ack_high_prio; }
        else if (key.compare("DCTCP_RATE_AI") == 0) { conf >> dctcp_rate_ai; }
        else if (key.compare("PFC_OUTPUT_FILE") == 0) { conf >> pfc_output_file; }
        else if (key.compare("LINK_DOWN") == 0) { conf >> link_down_time >> link_down_A >> link_down_B; }
        else if (key.compare("ENABLE_TRACE") == 0) { conf >> enable_trace; }
        else if (key.compare("KMAX_MAP") == 0) { int n_k; conf >> n_k; for (int i = 0; i < n_k; i++) { uint64_t rate; uint32_t k; conf >> rate >> k; rate2kmax[rate] = k; } }
        else if (key.compare("KMIN_MAP") == 0) { int n_k; conf >> n_k; for (int i = 0; i < n_k; i++) { uint64_t rate; uint32_t k; conf >> rate >> k; rate2kmin[rate] = k; } }
        else if (key.compare("PMAX_MAP") == 0) { int n_k; conf >> n_k; for (int i = 0; i < n_k; i++) { uint64_t rate; double p; conf >> rate >> p; rate2pmax[rate] = p; } }
        else if (key.compare("BUFFER_SIZE") == 0) { conf >> buffer_size; }
        else if (key.compare("PFC_INGRESS_POOL_MB") == 0) { conf >> pfc_ingress_pool_mb; }
        else if (key.compare("PFC_INGRESS_ALPHA") == 0) { conf >> pfc_ingress_alpha; }
        else if (key.compare("QLEN_MON_FILE") == 0) { conf >> qlen_mon_file; }
        else if (key.compare("QLEN_MON_START") == 0) { conf >> qlen_mon_start; }
        else if (key.compare("QLEN_MON_END") == 0) { conf >> qlen_mon_end; }
        else if (key.compare("QLEN_MON_SWITCHES") == 0) { std::string line; std::getline(conf, line); std::istringstream iss(line); uint32_t sw_id; while (iss >> sw_id) qlen_mon_switches.insert(sw_id); }
        else if (key.compare("BOTTLENECK_MON_FILE") == 0) { conf >> bottleneck_mon_file; }
        else if (key.compare("BOTTLENECK_MON_INTERVAL") == 0) { conf >> bottleneck_mon_interval; }
        else if (key.compare("MULTI_RATE") == 0) { int v; conf >> v; multi_rate = v; }
        else if (key.compare("SAMPLE_FEEDBACK") == 0) { int v; conf >> v; sample_feedback = v; }
        else if (key.compare("PINT_LOG_BASE") == 0) { conf >> pint_log_base; }
        else if (key.compare("PINT_PROB") == 0) { conf >> pint_prob; }
        else if (key.compare("NIC_DELAY") == 0) { conf >> nic_delay_ns; }
        else if (key.compare("CDF_FILE_NAME") == 0) { conf >> cdfFileName; }
        else if (key.compare("LOAD") == 0) { conf >> load; }
        else if (key.compare("START_TIME") == 0) { conf >> START_TIME; }
        else if (key.compare("FLOW_LAUNCH_END_TIME") == 0) { conf >> FLOW_LAUNCH_END_TIME; }
        else if (key.compare("QUERY_FLOW_FILE") == 0) { conf >> queryFlowFile; }
        else if (key.compare("QUERY_AUTO_STOP") == 0) { conf >> query_auto_stop; }
        else if (key.compare("POWERTCP_ENABLED") == 0) { uint32_t v; conf >> v; wien = (v != 0); }
        else if (key.compare("POWERTCP_DELAY") == 0) { uint32_t v; conf >> v; delayWien = (v != 0); }
        else if (key.compare("EPFC_ENABLED") == 0) { uint32_t v; conf >> v; epfcEnabled = (v != 0); }
        else if (key.compare("EPFC_PERIOD_US") == 0) { conf >> epfcPeriodUs; }
        else if (key.compare("EPFC_THRESHOLD_RATIO") == 0) { conf >> epfcThRatio; }
        else if (key.compare("EPFC_PROBABILITY") == 0) { conf >> epfcProb; }
        else if (key.compare("EPFC_RATE_ALPHA") == 0) { conf >> epfcAlpha; }
        else
        {
            // 未知键(旧版算法键如 DCIEXT_、EPFC_、GATEWAY_、GRC_、THEMIS_、ATC_、BIFROST_ 前缀):
            // 丢弃本行剩余内容。算法私有键在 config/algos/<name>.txt,由算法 LoadConfig 解析。
            std::string ignoreLine;
            std::getline(conf, ignoreLine);
        }
        fflush(stdout);
    }
    conf.close();

    // 命令行覆盖(优先级:命令行 > 配置文件)
    if (!topologyFileOverride.empty())
        topology_file = topologyFileOverride;
    if (!queryFlowFileOverride.empty())
        queryFlowFile = queryFlowFileOverride;

    // 脚本通过 --algorithm 选择 CC 算法,覆盖配置文件中的 CC_MODE
    cc_mode = algorithm;
    has_win = windowCheck;
    var_win = windowCheck;
    if (cc_mode == 4)
    {
        wien = true;
        std::cout << "[POWERTCP] ccMode=4 detected, automatically enabled PowerTCP" << std::endl;
    }

    Config::SetDefault("ns3::QbbNetDevice::PauseTime", UintegerValue(pause_time));
    Config::SetDefault("ns3::QbbNetDevice::QcnEnabled", BooleanValue(enable_qcn));
    Config::SetDefault("ns3::QbbNetDevice::NicDelay", TimeValue(NanoSeconds(nic_delay_ns)));

    // INT 头模式(端点遥测)
    IntHop::multi = int_multi;
    if (cc_mode == 7)
        IntHeader::mode = IntHeader::TS;
    else if (cc_mode == 3 || cc_mode == 4)
        IntHeader::mode = IntHeader::NORMAL;
    else if (cc_mode == 10)
        IntHeader::mode = IntHeader::PINT;
    else
        IntHeader::mode = IntHeader::NONE;
    if (cc_mode == 10)
    {
        Pint::set_log_base(pint_log_base);
        IntHeader::pint_bytes = Pint::get_n_bytes();
    }

    // ==================== 拓扑解析与构建 ====================
    topof.open(topology_file.c_str());
    NS_ABORT_MSG_IF(!topof.is_open(), "Cannot open topology file: " << topology_file);
    uint32_t node_num, switch_num, tors, link_num;
    uint32_t long_link_count = 0; // 长链路数目(第 1 行第 5 列)
    topof >> node_num >> switch_num >> tors >> link_num >> long_link_count;
    tors = switch_num;
    std::cout << node_num << " " << switch_num << " " << tors << " " << link_num << " " << long_link_count << std::endl;
    flow_num = 0;

    // 第 2 行:交换机 ID(前 tors 个为 ToR/leaf type=1,其余为 Spine type=2)
    std::vector<uint32_t> node_type(node_num, 0);
    for (uint32_t i = 0; i < switch_num; i++)
    {
        uint32_t sid;
        topof >> sid;
        switchNumToId[i] = sid;
        switchIdToNum[sid] = i;
        node_type[sid] = (i < tors) ? 1 : 2;
    }

    // 第 3 行:长链路编号(显式声明 DCI 链路,取代 channel delay 阈值自判)
    std::set<uint32_t> long_link_indices;
    for (uint32_t i = 0; i < long_link_count; i++)
    {
        uint32_t link_idx;
        topof >> link_idx;
        long_link_indices.insert(link_idx);
    }

    NS_LOG_INFO("Create nodes.");
    NodeContainer switchNodes;
    for (uint32_t i = 0; i < node_num; i++)
    {
        if (node_type[i] == 0)
        {
            Ptr<Node> node = CreateObject<Node>();
            n.Add(node);
            servers.Add(node);
        }
        else
        {
            Ptr<SwitchNode> sw = CreateObject<SwitchNode>();
            n.Add(sw);
            switchNodes.Add(sw);
            sw->SetAttribute("EcnEnabled", BooleanValue(enable_qcn));
            sw->SetNodeType(node_type[i]); // 1: ToR(leaf)  2: Spine
        }
    }

    InternetStackHelper internet;
    Ipv4GlobalRoutingHelper globalRoutingHelper;
    internet.SetRoutingHelper(globalRoutingHelper);
    internet.Install(n);

    // 服务器临时 IP(AutoAssignTopologyIps 会重新分配)
    for (uint32_t i = 0; i < node_num; i++)
    {
        if (n.Get(i)->GetNodeType() == 0)
        {
            serverAddress.resize(i + 1);
            serverAddress[i] = Ipv4Address("10.0.0.1");
        }
    }

    NS_LOG_INFO("Create channels.");
    Ptr<RateErrorModel> rem = CreateObject<RateErrorModel>();
    Ptr<UniformRandomVariable> uv = CreateObject<UniformRandomVariable>();
    rem->SetRandomVariable(uv);
    uv->SetStream(50);
    rem->SetAttribute("ErrorRate", DoubleValue(error_rate_per_link));
    rem->SetAttribute("ErrorUnit", StringValue("ERROR_UNIT_PACKET"));

    // PFC 输出目录(必须在打开前创建;pfcOutputFile 可指向任意相对路径)
    {
        auto pfcDir = std::filesystem::path(pfc_output_file).parent_path();
        if (!pfcDir.empty())
            std::filesystem::create_directories(pfcDir);
    }
    FILE *pfc_file = fopen(pfc_output_file.c_str(), "w");
    NS_ABORT_MSG_IF(pfc_file == nullptr, "Cannot open PFC output file: " << pfc_output_file);

    QbbHelper qbb;
    Ipv4AddressHelper ipv4;
    for (uint32_t i = 0; i < link_num; i++)
    {
        uint32_t src, dst;
        std::string data_rate, link_delay; // 遮蔽全局:链路参数以拓扑文件为准
        double error_rate;
        topof >> src >> dst >> data_rate >> link_delay >> error_rate;
        Ptr<Node> snode = n.Get(src), dnode = n.Get(dst);

        if (long_link_indices.count(i) > 0)
        {
            // 长链路:两端为 DCI 交换机;解析 delay 得到 WAN RTT/带宽(平台拓扑上下文)
            double delay_ns = 0;
            if (link_delay.find("us") != std::string::npos)
                delay_ns = std::stod(link_delay) * 1000;
            else if (link_delay.find("ms") != std::string::npos)
                delay_ns = std::stod(link_delay) * 1000000;
            else
                delay_ns = std::stod(link_delay);
            g_longDistanceRtt = static_cast<uint64_t>(delay_ns * 2);
            longHaulBandwidth = DataRate(data_rate).GetBitRate();
            longHaulDelay = Time(link_delay);
            dci_switches.insert(src);
            dci_switches.insert(dst);
            std::cout << "[TOPOLOGY] Long-distance link #" << i << ": " << src << " <-> " << dst
                      << " delay=" << link_delay << " RTT=" << g_longDistanceRtt << "ns" << std::endl;
        }

        qbb.SetDeviceAttribute("DataRate", StringValue(data_rate));
        qbb.SetChannelAttribute("Delay", StringValue(link_delay));
        if (error_rate > 0)
        {
            Ptr<RateErrorModel> rem = CreateObject<RateErrorModel>();
            Ptr<UniformRandomVariable> uv = CreateObject<UniformRandomVariable>();
            rem->SetRandomVariable(uv);
            uv->SetStream(50);
            rem->SetAttribute("ErrorRate", DoubleValue(error_rate));
            rem->SetAttribute("ErrorUnit", StringValue("ERROR_UNIT_PACKET"));
            qbb.SetDeviceAttribute("ReceiveErrorModel", PointerValue(rem));
        }
        else
        {
            qbb.SetDeviceAttribute("ReceiveErrorModel", PointerValue(rem));
        }

        NetDeviceContainer d = qbb.Install(snode, dnode);
        // 长链路两端显式标记 WAN 端口(算法模块判定用,取代 delay 阈值)
        if (long_link_indices.count(i) > 0)
        {
            Ptr<QbbNetDevice> devA = DynamicCast<QbbNetDevice>(d.Get(0));
            Ptr<QbbNetDevice> devB = DynamicCast<QbbNetDevice>(d.Get(1));
            if (devA)
                devA->SetWanPort(true);
            if (devB)
                devB->SetWanPort(true);
        }
        // 服务器主 IP(先于 ipv4.Assign,保证 global routing 基于主 IP)
        if (snode->GetNodeType() == 0)
        {
            Ptr<Ipv4> sipv4 = snode->GetObject<Ipv4>();
            sipv4->AddInterface(d.Get(0));
            sipv4->AddAddress(1, Ipv4InterfaceAddress(serverAddress[src], Ipv4Mask(0xff000000)));
        }
        if (dnode->GetNodeType() == 0)
        {
            Ptr<Ipv4> dipv4 = dnode->GetObject<Ipv4>();
            dipv4->AddInterface(d.Get(1));
            dipv4->AddAddress(1, Ipv4InterfaceAddress(serverAddress[dst], Ipv4Mask(0xff000000)));
        }

        if (!snode->GetNodeType())
            sourceNodes[src].Add(DynamicCast<QbbNetDevice>(d.Get(0)));
        if (!snode->GetNodeType() && dnode->GetNodeType())
            switchDown[switchIdToNum[dst]].Add(DynamicCast<QbbNetDevice>(d.Get(1)));
        if (snode->GetNodeType() && dnode->GetNodeType())
        {
            switchToSwitchInterfaces.Add(d);
            switchUp[switchIdToNum[src]].Add(DynamicCast<QbbNetDevice>(d.Get(0)));
            switchUp[switchIdToNum[dst]].Add(DynamicCast<QbbNetDevice>(d.Get(1)));
            switchToSwitch[src][dst].push_back(DynamicCast<QbbNetDevice>(d.Get(0)));
            switchToSwitch[src][dst].push_back(DynamicCast<QbbNetDevice>(d.Get(1)));
        }

        // 临时 10.x 子网(仅连通性;真实 IP 由 AutoAssignTopologyIps 分配)
        std::stringstream ipstring;
        ipstring << "10." << i / 254 + 1 << "." << i % 254 + 1 << ".0";
        ipv4.SetBase(ipstring.str().c_str(), "255.255.255.0");
        ipv4.Assign(d);

        // 必须在 ipv4.Assign 之后调用 GetInterfaceForDevice(此时 NetDevice 才注册到 Ipv4 栈)
        Ptr<Ipv4> sIpv4 = snode->GetObject<Ipv4>();
        Ptr<Ipv4> dIpv4 = dnode->GetObject<Ipv4>();
        nbr2if[snode][dnode].idx = sIpv4->GetInterfaceForDevice(d.Get(0));
        nbr2if[snode][dnode].up = true;
        nbr2if[snode][dnode].delay = DynamicCast<QbbChannel>(DynamicCast<QbbNetDevice>(d.Get(0))->GetChannel())->GetDelay().GetTimeStep();
        nbr2if[snode][dnode].bw = DynamicCast<QbbNetDevice>(d.Get(0))->GetDataRate().GetBitRate();
        nbr2if[dnode][snode].idx = dIpv4->GetInterfaceForDevice(d.Get(1));
        nbr2if[dnode][snode].up = true;
        nbr2if[dnode][snode].delay = DynamicCast<QbbChannel>(DynamicCast<QbbNetDevice>(d.Get(1))->GetChannel())->GetDelay().GetTimeStep();
        nbr2if[dnode][snode].bw = DynamicCast<QbbNetDevice>(d.Get(1))->GetDataRate().GetBitRate();

        // PFC trace
        DynamicCast<QbbNetDevice>(d.Get(0))->TraceConnectWithoutContext("QbbPfc", MakeBoundCallback(&get_pfc, pfc_file, DynamicCast<QbbNetDevice>(d.Get(0))));
        DynamicCast<QbbNetDevice>(d.Get(1))->TraceConnectWithoutContext("QbbPfc", MakeBoundCallback(&get_pfc, pfc_file, DynamicCast<QbbNetDevice>(d.Get(1))));
    }

    // ==================== 交换机公共 MMU 配置(DT + ECN + headroom,参数与基线一致) ====================
    nic_rate = get_nic_rate(n);
    for (uint32_t i = 0; i < node_num; i++)
    {
        if (n.Get(i)->GetNodeType())
        { // switch
            Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(n.Get(i));
            sw->m_mmu->SetAlphaIngress(pfc_ingress_alpha); // 1/8,与基线 PowerTCP 一致
            // alphaEgress 不覆盖,保持基线默认 1

            // 基线值(PowerTCP):headroom = 3 倍带宽时延积;
            // DCI 深缓冲等特殊需求由算法 InfraPolicy 声明,平台统一执行
            uint32_t headroomMultiplier = 3;
            uint64_t totalHeadroom = 0;
            // dev0 也纳入配置: 拓扑构建中交换机作为 src 时 dev0 是真实数据口,
            // 跳过它会导致该口无 ECN/headroom(xoff=0), 阈值判定失真
            for (uint32_t j = 0; j < sw->GetNDevices(); j++)
            {
                for (uint32_t qu = 0; qu < 8; qu++)
                {
                    Ptr<QbbNetDevice> dev = DynamicCast<QbbNetDevice>(sw->GetDevice(j));
                    if (!dev)
                        continue;
                    // set ecn
                    uint64_t rate = dev->GetDataRate().GetBitRate();
                    NS_ASSERT_MSG(rate2kmin.find(rate) != rate2kmin.end(), "must set kmin for each link speed");
                    NS_ASSERT_MSG(rate2kmax.find(rate) != rate2kmax.end(), "must set kmax for each link speed");
                    NS_ASSERT_MSG(rate2pmax.find(rate) != rate2pmax.end(), "must set pmax for each link speed");
                    sw->m_mmu->ConfigEcn(j, rate2kmin[rate], rate2kmax[rate], rate2pmax[rate]);
                    // set pfc
                    uint64_t delay = DynamicCast<QbbChannel>(dev->GetChannel())->GetDelay().GetTimeStep();
                    uint32_t headroom = rate * delay / 8 / 1000000000 * headroomMultiplier;
                    sw->m_mmu->SetHeadroom(headroom, j, qu);
                    totalHeadroom += headroom;
                }
            }
            // 基线公式:bufferPool 不含 headroom 预留;ingressPool = bufferPool - headroom 总预留
            // 注意:WAN 长链路(如 5ms x 100Gbps, headroom=3xBDP≈188MB/队列)的总预留可能超过
            // bufferPool, 无符号减法会下溢导致 DT/admission 阈值失控, 此处 clamp 保底共享池
            uint64_t poolBytes = (uint64_t)buffer_size * 1024 * 1024;
            uint64_t ingressPoolBytes = (totalHeadroom < poolBytes) ? poolBytes - totalHeadroom
                                                                    : poolBytes / 2;
            sw->m_mmu->SetBufferPool(poolBytes);
            sw->m_mmu->SetIngressPool(ingressPoolBytes);
            sw->m_mmu->SetEgressLosslessPool(poolBytes);
            sw->m_mmu->node_id = sw->GetId();
        }
    }

    // ==================== ePFC(ccMode=17) 探测与速率控制(实现在 src/crossdc, 基线零入侵) ====================
    if (cc_mode == 17 && epfcEnabled)
    {
        Epfc::InstallAll(n, epfcPeriodUs, epfcThRatio,
                         epfcProb, epfcAlpha);
    }

    // ==================== 跨域算法安装:平台统一入口(主函数唯一的算法相关代码) ====================
    // 端点型(1/3/4/7/10)不注册,GetAlgoName 返回空串;网侧型(12-19)按注册表安装,
    // 周期 tick 由平台统一调度,算法读自己的 config/algos/<name>.txt
    std::string crossDcAlgoName = CrossDcHelper::GetAlgoName(cc_mode);
    if (!crossDcAlgoName.empty())
    {
        std::string algoConf = "examples/CrossDC-Algos/config/algos/" + crossDcAlgoName + ".txt";
        CrossDcHelper::Install(cc_mode, switchNodes, algoConf);
    }

#if ENABLE_QP
    // ============ 结果文件自动命名:results/{fct,throughput,txrate,bottleneck_queue_length}/ ============
    // 统一 tag: {algo}_{cdf}_load{L};平台注册算法名优先,端点算法名后备
    std::string resultAlgoName = !crossDcAlgoName.empty() ? crossDcAlgoName : EndpointAlgoName(cc_mode);
    std::string resultCdfBase = cdfFileName;
    {
        size_t slash_pos = resultCdfBase.rfind('/');
        if (slash_pos != std::string::npos)
            resultCdfBase = resultCdfBase.substr(slash_pos + 1);
        size_t dot_pos = resultCdfBase.rfind('.');
        if (dot_pos != std::string::npos)
            resultCdfBase = resultCdfBase.substr(0, dot_pos);
        std::transform(resultCdfBase.begin(), resultCdfBase.end(), resultCdfBase.begin(), ::tolower);
    }
    char resultLoadStr[32];
    snprintf(resultLoadStr, sizeof(resultLoadStr), "%.2f", load);
    std::string resultTag = resultAlgoName + "_" + resultCdfBase + "_load" + resultLoadStr;

    // FCT(全部流):未显式指定(仍为默认 fct.txt)时自动命名到 results/fct/
    if (fct_output_file == "fct.txt")
        fct_output_file = "examples/CrossDC-Algos/results/fct/fct_" + resultTag + ".txt";
    // 全部流逐周期接收吞吐(接收侧 goodput):results/throughput/
    std::string flowTpFileName = "examples/CrossDC-Algos/results/throughput/throughput_" + resultTag + ".txt";
    // 逐流发送速率采样(RdmaHw::SampleTxRate):results/txrate/
    std::string txRateFileName = "examples/CrossDC-Algos/results/txrate/txrate_" + resultTag + ".txt";

    // 确保输出目录存在(fct/pfc/查询流 FCT 可能配置到任意相对路径)
    {
        auto pfcDir = std::filesystem::path(pfc_output_file).parent_path();
        if (!pfcDir.empty())
            std::filesystem::create_directories(pfcDir);
        auto fctDir = std::filesystem::path(fct_output_file).parent_path();
        if (!fctDir.empty())
            std::filesystem::create_directories(fctDir);
        auto tpDir = std::filesystem::path(flowTpFileName).parent_path();
        if (!tpDir.empty())
            std::filesystem::create_directories(tpDir);
        auto txDir = std::filesystem::path(txRateFileName).parent_path();
        if (!txDir.empty())
            std::filesystem::create_directories(txDir);
    }
    FILE *fct_output = fopen(fct_output_file.c_str(), "w");
    NS_ABORT_MSG_IF(fct_output == nullptr, "Cannot open FCT output file: " << fct_output_file);

    // 接收吞吐落盘(行格式与 stdout 一致)
    g_flowTpFile = fopen(flowTpFileName.c_str(), "w");
    if (g_flowTpFile != nullptr)
    {
        std::cout << "[THROUGHPUT] Output file: " << flowTpFileName << std::endl;
        fprintf(g_flowTpFile, "# Per-flow receive-side throughput sampling (PrintResultsFlow)\n");
        fprintf(g_flowTpFile, "# Format: [FLOW TP] Src Dst pg sport dport throughput(bps = bytes*8/s) time(s) m_recv_bytes(B)\n");
        fflush(g_flowTpFile);
    }
    else
    {
        std::cerr << "Warning: Cannot open throughput output file: " << flowTpFileName << std::endl;
    }

    // TX RATE 落盘(默认 100us 采样,0 可经属性禁用)
    RdmaHw::s_txRateFile = fopen(txRateFileName.c_str(), "w");
    if (RdmaHw::s_txRateFile != nullptr)
    {
        std::cout << "[TX RATE] Output file: " << txRateFileName << std::endl;
        fprintf(RdmaHw::s_txRateFile, "# Per-flow transmit rate sampling (RdmaHw::SampleTxRate, interval=TxRateSampleInterval us)\n");
        fprintf(RdmaHw::s_txRateFile, "# Format: [TX RATE] Host sip dip sport dport pg txRate(bps) rt(targetRate,bps) t(ns)\n");
        fflush(RdmaHw::s_txRateFile);
    }
    else
    {
        std::cerr << "Warning: Cannot open txrate output file: " << txRateFileName << std::endl;
    }

    // 查询流 FCT 输出(未指定时按算法命名;平台注册算法名优先,端点算法名后备)
    if (!queryFlowFile.empty())
    {
        if (queryFlowFctFile.empty())
        {
            std::string algoName = !crossDcAlgoName.empty() ? crossDcAlgoName : EndpointAlgoName(cc_mode);
            queryFlowFctFile = "examples/CrossDC-Algos/results/fct/query-flow-" + algoName + ".txt";
        }
        auto qfctDir = std::filesystem::path(queryFlowFctFile).parent_path();
        if (!qfctDir.empty())
            std::filesystem::create_directories(qfctDir);
        g_queryFlowFctFile = fopen(queryFlowFctFile.c_str(), "w");
        if (g_queryFlowFctFile != nullptr)
        {
            std::cout << "[QUERY FLOW] Output file: " << queryFlowFctFile << std::endl;
            fprintf(g_queryFlowFctFile, "# Query Flow FCT Results\n");
            fprintf(g_queryFlowFctFile, "# Format: src_node dst_node pg dport flow_size(B) start_time(ns) fct(ns) is_cross_dc\n");
            fprintf(g_queryFlowFctFile, "# Note: FCT is raw (no compensation) for all flows\n");
            fflush(g_queryFlowFctFile);
        }
        else
        {
            std::cerr << "Warning: Cannot open query flow FCT file: " << queryFlowFctFile << std::endl;
        }
    }

    //
    // install RDMA driver(端点型算法走原生 CcMode 透传;网侧型回落 CcMode=1)
    //
    for (uint32_t i = 0; i < node_num; i++)
    {
        if (n.Get(i)->GetNodeType() == 0)
        { // server
            Ptr<RdmaHw> rdmaHw = CreateObject<RdmaHw>();
            rdmaHw->SetAttribute("ClampTargetRate", BooleanValue(clamp_target_rate));
            rdmaHw->SetAttribute("AlphaResumInterval", DoubleValue(alpha_resume_interval));
            rdmaHw->SetAttribute("RPTimer", DoubleValue(rp_timer));
            rdmaHw->SetAttribute("FastRecoveryTimes", UintegerValue(fast_recovery_times));
            rdmaHw->SetAttribute("DcqcnByteRecoveryEnabled", BooleanValue(dcqcn_byte_recovery_enabled));
            rdmaHw->SetAttribute("DcqcnByteRecoveryThreshold", UintegerValue(dcqcn_byte_recovery_threshold));
            rdmaHw->SetAttribute("EwmaGain", DoubleValue(ewma_gain));
            rdmaHw->SetAttribute("RateAI", DataRateValue(DataRate(rate_ai)));
            rdmaHw->SetAttribute("RateHAI", DataRateValue(DataRate(rate_hai)));
            rdmaHw->SetAttribute("L2BackToZero", BooleanValue(l2_back_to_zero));
            rdmaHw->SetAttribute("L2ChunkSize", UintegerValue(l2_chunk_size));
            rdmaHw->SetAttribute("L2AckInterval", UintegerValue(l2_ack_interval));
            // ePFC(17) / GRC(18) 是网侧策略, 端点保持 DCQCN 不变
            rdmaHw->SetAttribute("CcMode", UintegerValue((cc_mode == 17 || cc_mode == 18) ? 1 : cc_mode));
            rdmaHw->SetAttribute("RateDecreaseInterval", DoubleValue(rate_decrease_interval));
            rdmaHw->SetAttribute("MinRate", DataRateValue(DataRate(min_rate)));
            rdmaHw->SetAttribute("Mtu", UintegerValue(packet_payload_size));
            rdmaHw->SetAttribute("MiThresh", UintegerValue(mi_thresh));
            rdmaHw->SetAttribute("VarWin", BooleanValue(var_win));
            rdmaHw->SetAttribute("FastReact", BooleanValue(fast_react));
            rdmaHw->SetAttribute("MultiRate", BooleanValue(multi_rate));
            rdmaHw->SetAttribute("SampleFeedback", BooleanValue(sample_feedback));
            rdmaHw->SetAttribute("TargetUtil", DoubleValue(u_target));
            rdmaHw->SetAttribute("RateBound", BooleanValue(rate_bound));
            rdmaHw->SetAttribute("DctcpRateAI", DataRateValue(DataRate(dctcp_rate_ai)));
            rdmaHw->SetAttribute("PowerTCPEnabled", BooleanValue(wien));
            rdmaHw->SetAttribute("PowerTCPdelay", BooleanValue(delayWien));
            rdmaHw->SetPintSmplThresh(pint_prob);
            // create and install RdmaDriver
            Ptr<RdmaDriver> rdma = CreateObject<RdmaDriver>();
            Ptr<Node> node = n.Get(i);
            rdma->SetNode(node);
            rdma->SetRdmaHw(rdmaHw);
            node->AggregateObject(rdma);
            rdma->Init();
            rdma->TraceConnectWithoutContext("QpComplete", MakeBoundCallback(qp_finish, fct_output));
        }
    }

#endif

    // ACK/NACK 队列优先级
    if (ack_high_prio)
        RdmaEgressQueue::ack_q_idx = 0;
    else
        RdmaEgressQueue::ack_q_idx = 3;

    // ==================== 路由配置(先分配真实 IP,再算路由) ====================
    AutoAssignTopologyIps(n);
    CalculateRoutes(n);
    SetRoutingEntries();

    // 路由表审查:任何节点空表直接 fatal(防止静默丢包排查地狱)
    std::cout << "\n================ [ROUTING TABLE CHECK] ================" << std::endl;
    uint32_t total_empty_nodes = 0;
    for (uint32_t i = 0; i < node_num; i++)
    {
        Ptr<Node> node = n.Get(i);
        if (node->GetNodeType() == 0)
        { // host: RdmaHw 路由表
            Ptr<RdmaDriver> rdmaDriver = node->GetObject<RdmaDriver>();
            if (rdmaDriver && rdmaDriver->m_rdma)
            {
                uint32_t rdmaRouteCount = rdmaDriver->m_rdma->m_rtTable.size();
                if (rdmaRouteCount == 0)
                {
                    std::cout << "  WARNING: Host " << i << " (IP=" << serverAddress[i]
                              << ") RdmaHw m_rtTable is EMPTY!" << std::endl;
                    total_empty_nodes++;
                }
                else
                {
                    std::cout << "  OK: Host " << i << " RdmaHw m_rtTable size: " << rdmaRouteCount << std::endl;
                }
            }
        }
        else
        { // switch: SwitchNode 路由表
            Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(node);
            if (sw && sw->GetRouteTable().empty())
            {
                std::cout << "  WARNING: Switch " << i << " has EMPTY routing table!" << std::endl;
                total_empty_nodes++;
            }
        }
    }
    std::cout << "=======================================================\n"
              << std::endl;
    if (total_empty_nodes > 0)
    {
        NS_FATAL_ERROR("Simulation stopped: " << total_empty_nodes << " nodes have empty routing tables.");
    }

    //
    // get BDP and delay
    //
    maxRtt = maxBdp = 0;
    minRtt = 1e9;
    for (uint32_t i = 0; i < node_num; i++)
    {
        if (n.Get(i)->GetNodeType() != 0)
            continue;
        for (uint32_t j = 0; j < node_num; j++)
        {
            if (n.Get(j)->GetNodeType() != 0)
                continue;
            if (i == j)
                continue;
            uint64_t delay = pairDelay[n.Get(i)][n.Get(j)];
            uint64_t txDelay = pairTxDelay[n.Get(i)][n.Get(j)];
            uint64_t rtt = delay * 2 + txDelay;
            uint64_t bw = pairBw[i][j];
            uint64_t bdp = rtt * bw / 1000000000 / 8;
            pairBdp[n.Get(i)][n.Get(j)] = bdp;
            pairRtt[i][j] = rtt;
            if (bdp > maxBdp)
                maxBdp = bdp;
            if (rtt > maxRtt)
                maxRtt = rtt;
            if (rtt < minRtt)
                minRtt = rtt;
        }
    }
    printf("maxRtt=%lu maxBdp=%lu minRtt=%lu\n", maxRtt, maxBdp, minRtt);

    // ==================== 交换机公共 CC 属性 ====================
    // 网侧型算法的周期反馈/tick 已由平台 Install 时统一启动,这里只管公共属性
    for (uint32_t i = 0; i < node_num; i++)
    {
        if (n.Get(i)->GetNodeType())
        { // switch
            Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(n.Get(i));
            // ACK/NACK 走最高优先级队列(q0),避免被 PFC 卡住
            sw->SetAttribute("AckHighPrio", UintegerValue(1));
            sw->SetAttribute("MaxRtt", UintegerValue(maxRtt));
            sw->SetAttribute("PowerEnabled", BooleanValue(wien));
        }
    }

    Ipv4GlobalRoutingHelper::PopulateRoutingTables();

    // ==================== 流量安装(CDF 背景流 + 查询流) ====================
    NS_LOG_INFO("Create Applications.");
    DiscoverWorkloadTopology(SERVER_COUNT, LEAF_COUNT, LEAF_SERVER_CAPACITY, SPINE_LEAF_CAPACITY, SPINE_COUNT);
    InitializeWorkloadPorts();

    // 背景流(CDF)
    NS_LOG_INFO("Initialize CDF table");
    struct cdf_table *cdfTable = new cdf_table();
    init_cdf(cdfTable);
    load_cdf(cdfTable, cdfFileName.c_str());
    std::cout << "[WORKLOAD] CDF " << cdfFileName
              << " entries " << cdfTable->num_entry
              << " avgFlowSize " << avg_cdf(cdfTable) << std::endl;

    long flowCount = 0;
    long totalFlowSize = 0;
    InstallBackgroundWorkload(load, cdfTable, START_TIME, FLOW_LAUNCH_END_TIME,
                              flowCount, totalFlowSize);
    std::cout << "[BACKGROUND] Background workload complete. "
              << flowCount << " flows, " << totalFlowSize << " bytes total" << std::endl;

    // 查询流(文件)
    long queryFlowCount = 0;
    long totalQueryFlowSize = 0;
    InstallQueryFlowFile(queryFlowFile, START_TIME, queryFlowCount, totalQueryFlowSize);
    g_totalQueryFlows = queryFlowCount;
    std::cout << "[QUERY FLOW] Completion target: " << g_totalQueryFlows << std::endl;
    std::cout << "[WORKLOAD] Total flows: " << flows.size() << std::endl;

    topof.close();
    tracef.close();

    // 接收侧吞吐采样(1.5*minRtt 后首触发)
    double delay = 1.5 * minRtt * 1e-9;
    Simulator::Schedule(Seconds(delay), PrintResultsFlow, delay);

    // 瓶颈队列监控文件自动命名(与 fct/throughput/txrate 共用 resultTag)
    if (bottleneck_mon_file.empty())
    {
        bottleneck_mon_file = "examples/CrossDC-Algos/results/bottleneck_queue_length/bottleneck_"
                              + resultTag + ".txt";
    }

    // 启动瓶颈队列监控
    if (!bottleneck_mon_file.empty())
    {
        auto directory = std::filesystem::path(bottleneck_mon_file).parent_path();
        if (!directory.empty())
            std::filesystem::create_directories(directory);

        FILE *bn_fp = fopen(bottleneck_mon_file.c_str(), "w");
        if (bn_fp)
        {
            std::cout << "[BOTTLENECK MON] Enabled, interval=" << bottleneck_mon_interval
                      << "ns, output=" << bottleneck_mon_file << std::endl;
            Simulator::Schedule(NanoSeconds(bottleneck_mon_interval),
                                &monitor_bottleneck_queue, bn_fp, &n);
        }
        else
        {
            std::cerr << "Warning: Cannot open bottleneck monitor file: " << bottleneck_mon_file << std::endl;
        }
    }

    std::cout << "Running Simulation.\n";
    NS_LOG_INFO("Run Simulation.");
    Simulator::Stop(Seconds(simulator_stop_time));
    Simulator::Run();
    Simulator::Destroy();
    NS_LOG_INFO("Done.");
    endt = clock();
    std::cout << (double)(endt - begint) / CLOCKS_PER_SEC << "\n";

    if (g_queryFlowFctFile != nullptr)
    {
        fclose(g_queryFlowFctFile);
        std::cout << "[QUERY FLOW] Closed query flow FCT file: " << queryFlowFctFile << std::endl;
    }
    if (g_flowTpFile != nullptr)
    {
        fclose(g_flowTpFile);
        g_flowTpFile = nullptr;
        std::cout << "[THROUGHPUT] Closed file: " << flowTpFileName << std::endl;
    }
    if (RdmaHw::s_txRateFile != nullptr)
    {
        fclose(RdmaHw::s_txRateFile);
        RdmaHw::s_txRateFile = nullptr;
        std::cout << "[TX RATE] Closed file: " << txRateFileName << std::endl;
    }
}
