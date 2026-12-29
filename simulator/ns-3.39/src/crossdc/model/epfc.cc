#include "epfc.h"
#include "probe-header.h"

#include "ns3/custom-priority-tag.h"
#include "ns3/ipv4-header.h"
#include "ns3/interface-tag.h"
#include "ns3/log.h"
#include "ns3/pause-header.h"
#include "ns3/ppp-header.h"
#include "ns3/qbb-net-device.h"
#include "ns3/simulator.h"
#include "ns3/switch-node.h"

#include <algorithm>

namespace ns3 {

Epfc *Epfc::s_inst = nullptr;

Epfc::Epfc()
{
	m_rng = CreateObject<UniformRandomVariable>();
	m_rng->SetAttribute("Min", DoubleValue(0.0));
	m_rng->SetAttribute("Max", DoubleValue(1.0));
}

void Epfc::InstallAll(const NodeContainer &nodes, uint32_t periodUs,
                      double thRatio, double prob, double alpha)
{
	if (s_inst)
		return; // 防重复安装
	s_inst = new Epfc();
	s_inst->m_enabled = true;
	s_inst->m_periodUs = periodUs;
	s_inst->m_thRatio = thRatio;
	s_inst->m_prob = prob;
	s_inst->m_alpha = alpha;
	s_inst->m_rng->SetStream(7770000); // 独立随机流, 不消耗全局 RNG

	for (uint32_t i = 0; i < nodes.GetN(); i++)
	{
		Ptr<Node> node = nodes.Get(i);
		uint32_t nodeId = node->GetId();
		NodeCtx ctx;
		ctx.node = node;
		ctx.isSwitch = (node->GetNodeType() != 0);
		uint32_t nd = node->GetNDevices();
		ctx.lastQ.assign(nd, 0);
		ctx.deltaQ.assign(nd, 0);
		// DCI 判定: 存在 WAN 口(长链路端点)
		for (uint32_t d = 0; d < nd; d++)
		{
			Ptr<QbbNetDevice> qdev = DynamicCast<QbbNetDevice>(node->GetDevice(d));
			if (qdev && qdev->IsWanPort())
			{
				ctx.isDci = true;
				break;
			}
		}
		s_inst->m_nodes[nodeId] = ctx;
		// 挂通用接收钩子(所有 QbbNetDevice: 0xFB 拦截销毁/单播 0xFE 分流)
		for (uint32_t d = 0; d < nd; d++)
		{
			Ptr<QbbNetDevice> qdev = DynamicCast<QbbNetDevice>(node->GetDevice(d));
			if (qdev)
				qdev->SetRxHook(MakeCallback(&Epfc::RelayRx));
		}
		// 普通交换机: 挂出队 trace(截取生成探测包); dev0 也是真实数据口, 不得跳过
		if (ctx.isSwitch && !ctx.isDci)
		{
			for (uint32_t d = 0; d < nd; d++)
			{
				Ptr<QbbNetDevice> qdev = DynamicCast<QbbNetDevice>(node->GetDevice(d));
				if (qdev)
					qdev->TraceConnectWithoutContext(
					    "QbbDequeue",
					    MakeBoundCallback(&Epfc::RelayDequeue, nodeId, d));
			}
		}
		printf("[PROBE_INIT] 0 switch=%u role=%s period=%uus thRatio=%.2f prob=%.2f alpha=%.2f\n",
		       nodeId, (ctx.isDci ? "DCI" : (ctx.isSwitch ? "NORMAL" : "HOST")),
		       periodUs, thRatio, prob, alpha);
	}
	// 启动周期采样
	s_inst->m_sampleEvent = Simulator::Schedule(MicroSeconds(s_inst->m_periodUs),
	                                            &Epfc::PeriodicSample, s_inst);
}

// ==================== 事件接入 ====================

bool Epfc::RelayRx(Ptr<NetDevice> dev, uint32_t ifIndex,
                   Ptr<Packet> p, CustomHeader &ch)
{
	if (!s_inst || !s_inst->m_enabled)
		return false;
	uint32_t nodeId = dev->GetNode()->GetId();
	auto it = s_inst->m_nodes.find(nodeId);
	if (it == s_inst->m_nodes.end())
		return false;
	NodeCtx &ctx = it->second;

	if (ch.l3Prot == 0xFB)
	{ // 探测包
		if (ctx.isSwitch && ctx.isDci)
		{
			s_inst->OnProbe(nodeId, ifIndex, p, ch);
			return true; // DCI 拦截销毁
		}
		if (!ctx.isSwitch)
			return true; // 到达端点: 销毁
		return false;    // 普通交换机: 基线按 DIP 路由转发
	}

	if (ch.l3Prot == 0xFE && ch.dip != 0xffffffff)
	{ // 定向 PFC(单播): 基线会永久暂停(死锁), 全部在此分流
		Ptr<QbbNetDevice> qdev = DynamicCast<QbbNetDevice>(dev);
		if (!ctx.isSwitch)
		{ // 主机: 端口级暂停(数据队列 1..7), time(us) 后自动恢复
			if (qdev)
				qdev->PausePortFor(ch.pfc.time);
			return true;
		}
		if (ctx.isDci && ch.m_ttl <= 1)
		{ // 场景③: 对端 DCI 拦截, 端口级暂停通往长链路的出口(收到它的 WAN 口)
			if (qdev)
				qdev->PausePortFor(ch.pfc.time);
			return true;
		}
		// 中间交换机(TTL>1): 继续按 DIP 路由转发
		p->AddPacketTag(InterfaceTag(ifIndex));
		Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(ctx.node);
		if (sw)
			sw->SwitchReceiveFromDevice(dev, p, ch);
		return true;
	}
	return false;
}

void Epfc::RelayDequeue(uint32_t nodeId, uint32_t ifIndex,
                        Ptr<const Packet> p, uint32_t qIndex)
{
	if (!s_inst || !s_inst->m_enabled)
		return;
	auto it = s_inst->m_nodes.find(nodeId);
	if (it == s_inst->m_nodes.end())
		return;
	NodeCtx &ctx = it->second;
	if (!ctx.isSwitch || ctx.isDci)
		return; // 仅普通交换机生成探测包
	CustomHeader ch(CustomHeader::L2_Header | CustomHeader::L3_Header |
	                CustomHeader::L4_Header);
	ch.getInt = 1;
	p->PeekHeader(ch);
	s_inst->TryProduce(nodeId, ifIndex, ch);
}

// ==================== 探测包生成 ====================

void Epfc::TryProduce(uint32_t nodeId, uint32_t outPort,
                      const CustomHeader &ch)
{
	NodeCtx &ctx = m_nodes[nodeId];
	// 只对业务数据包截取(排除探测包/PFC/CNP 控制包)
	if (ch.l3Prot == 0xFB || ch.l3Prot == 0xFE || ch.l3Prot == 0xFF)
		return;
	// 队列回落(增长量非正)不生成; 按概率截取
	if (ctx.deltaQ[outPort] <= 0)
		return;
	if (m_rng->GetValue() >= m_prob)
		return;
	Ptr<Node> node = ctx.node;
	Ptr<QbbNetDevice> odev = DynamicCast<QbbNetDevice>(node->GetDevice(outPort));
	if (!odev)
		return;
	// armed 实时判定: 出口队列 > 0.9 x min(端口 PFC headroom, bufferPool)
	if (!((double)odev->GetQueue()->GetNBytesTotal() > ThBytes(nodeId, outPort)))
		return;
	uint32_t sip = ch.sip;
	uint32_t dip = ch.dip;
	uint64_t rate = odev->GetDataRate().GetBitRate();
	uint64_t qlenQ = odev->GetQueue()->GetNBytesTotal();
	uint32_t qlen = (uint32_t)std::min<uint64_t>(qlenQ, 0xffffffffu);
	uint32_t dQ = (uint32_t)std::min<int64_t>(ctx.deltaQ[outPort], 0x7fffffff);
	for (uint8_t key = 0; key <= 1; key++)
	{
		uint32_t dst = (key == 1) ? sip : dip;
		Ptr<Packet> np = Create<Packet>(32);
		ProbeHeader ph;
		ph.SetSip(sip);
		ph.SetDip(dip);
		ph.SetKey(key);
		ph.SetQLen(qlen);
		ph.SetDeltaQ(dQ);
		ph.SetPortRate(rate);
		np->AddHeader(ph);
		Ipv4Header ih;
		ih.SetProtocol(0xFB);
		ih.SetDestination(Ipv4Address(dst));
		ih.SetPayloadSize(np->GetSize());
		ih.SetTtl(255);
		ih.SetIdentification(0);
		np->AddHeader(ih);
		PppHeader pp;
		pp.SetProtocol(0x0021);
		np->AddHeader(pp);
		MyPriorityTag pri;
		pri.SetPriority(0); // q0 高优先级且免 admission(0xFA 同款手法)
		np->AddPacketTag(pri);
		// 延迟一拍投递: 生成点在出队 trace 回调栈内, 同步发送会与当前设备的
		// TransmitStart 重入冲突(q0 先抢占信道, 外层业务包丢包/断言);
		// ScheduleNow 落在事件队列, 执行时外层已完成 TransmitStart(BUSY), 安全入队
		Simulator::ScheduleNow(&Epfc::SendProbeDeferred, this, nodeId, np, dst);
	}
	static uint32_t genLogCnt = 0;
	if ((genLogCnt++ % 200) == 0)
		printf("[PROBE_GEN] %lu switch=%u port=%u sip=%u dip=%u deltaQ=%u qlen=%u (throttled log)\n",
		       Simulator::Now().GetTimeStep(), nodeId, outPort, sip, dip, dQ, qlen);
}

// ==================== DCI 消费与四场景 ====================

void Epfc::OnProbe(uint32_t nodeId, uint32_t inPort, Ptr<Packet> p,
                   CustomHeader &ch)
{
	// 拦截销毁: 解析载荷并进入四场景判定
	Ptr<Packet> cp = p->Copy();
	PppHeader pp;
	cp->RemoveHeader(pp);
	Ipv4Header ih;
	cp->RemoveHeader(ih);
	ProbeHeader ph;
	if (cp->PeekHeader(ph) == 0)
		return;
	static uint32_t rxLogCnt = 0;
	if ((rxLogCnt++ % 200) == 0)
		printf("[PROBE_RX] %lu dci=%u inPort=%u key=%u sip=%u deltaQ=%u (throttled log)\n",
		       Simulator::Now().GetTimeStep(), nodeId, inPort,
		       (uint32_t)ph.GetKey(), ph.GetSip(), ph.GetDeltaQ());
	CalcScenario(nodeId, inPort, ph.GetKey(), ph.GetSip(), ph.GetPortRate(),
	             ph.GetDeltaQ());
}

void Epfc::CalcScenario(uint32_t nodeId, uint32_t inPort, uint8_t key,
                        uint32_t sip, uint64_t portRate, uint32_t deltaQ)
{
	if (deltaQ == 0)
		return; // 队列增长量只接受正值
	// 自挤压判据: 收到探测包的入口端口队列 > 0.9 x PFC 阈值(实时值)
	Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(m_nodes[nodeId].node);
	if (!sw)
		return;
	uint64_t cap = std::min(sw->m_mmu->xoff[inPort][0], sw->m_mmu->bufferPool);
	// 数据流量记账在数据 PG(3-7); PG0 只承载探测包/CNP, 不反映数据积压
	uint64_t inqBytes = 0;
	for (uint32_t q = 3; q < 8; q++)
		inqBytes += sw->m_mmu->ingress_bytes[inPort][q];
	bool selfCongested = ((double)inqBytes > m_thRatio * (double)cap);
	uint32_t g = CalcPauseUs(portRate, deltaQ);
	if (g == 0)
		return; // 暂停时长 <0.5us: 本周期不动作(避免 pauseUs=0 造成永久暂停)
	Ptr<QbbNetDevice> inDev = DynamicCast<QbbNetDevice>(m_nodes[nodeId].node->GetDevice(inPort));
	bool fromWan = (inDev && inDev->IsWanPort());
	if (key == 0)
	{
		// 探测点在发送方域(发往 DIP):
		//  从本域口进入 -> 本机是发送方 DCI, 场景①(自挤压标注④): 冻结 SIP 主机
		//  从 WAN 口进入 -> 穿长链路的重复探测, 忽略
		if (fromWan)
			return;
		uint32_t sc = selfCongested ? 4 : 1;
		if (!CheckAndMark(nodeId, sc, sip))
			return;
		printf("[EPFC_SCEN%u] %lu dci=%u inPort=%u sip=%u deltaQ=%u g=%uus action=PFC(TTL=255)toHost\n",
		       sc, Simulator::Now().GetTimeStep(), nodeId, inPort, sip, deltaQ, g);
		SendDirectedPfc(nodeId, sip, g, 255);
	}
	else // key == 1: 探测点在接收方域(发往 SIP 回程)
	{
		if (fromWan)
		{
			// 本机是发送方 DCI(长链路入口):
			//  自挤压 -> 场景④: 长链路入口被压, 根源=发送方主机, 冻结主机
			//  无自挤压 -> 接收方 DCI 已处理(②/③), 忽略
			if (!selfCongested)
				return;
			if (!CheckAndMark(nodeId, 4, sip))
				return;
			printf("[EPFC_SCEN4] %lu dci=%u inPort=%u(WAN) sip=%u deltaQ=%u g=%uus action=PFC(TTL=255)toHost\n",
			       Simulator::Now().GetTimeStep(), nodeId, inPort, sip, deltaQ, g);
			SendDirectedPfc(nodeId, sip, g, 255);
		}
		else
		{
			// 本机是接收方 DCI(本域口进入):
			//  无自挤压 -> 场景②: 本机暂停收到探测包的端口
			//  自挤压   -> 场景③: TTL=1 冻结对端 DCI 通往长链路的出口
			if (!selfCongested)
			{
				if (!CheckAndMark(nodeId, 2, inPort))
					return;
				printf("[EPFC_SCEN2] %lu dci=%u inPort=%u sip=%u deltaQ=%u g=%uus action=PauseLocalPort\n",
				       Simulator::Now().GetTimeStep(), nodeId, inPort, sip, deltaQ, g);
				Ptr<QbbNetDevice> qdev = DynamicCast<QbbNetDevice>(m_nodes[nodeId].node->GetDevice(inPort));
				if (qdev)
					qdev->PausePortFor(g);
			}
			else
			{
				if (!CheckAndMark(nodeId, 3, sip))
					return;
				printf("[EPFC_SCEN3] %lu dci=%u inPort=%u sip=%u deltaQ=%u g=%uus action=PFC(TTL=1)toPeerDci\n",
				       Simulator::Now().GetTimeStep(), nodeId, inPort, sip, deltaQ, g);
				SendDirectedPfc(nodeId, sip, g, 1);
			}
		}
	}
}

// ==================== 计算与执行 ====================

uint32_t Epfc::CalcPauseUs(uint64_t portRate, uint32_t deltaQ) const
{
	// F = B*BT/(BT+dQ) - alpha*dQ/T, BT = B*T; g = (B-F)*T/B, clamp [0,T]
	double B = (double)portRate;                 // bps
	double T = (double)m_periodUs / 1e6;         // s
	double BT = B * T;                           // bits
	double dQ = (double)deltaQ * 8.0;            // bits
	double F = B * BT / (BT + dQ) - m_alpha * dQ / T;
	double g = (B - F) / B * (double)m_periodUs;
	if (g < 0)
		g = 0;
	if (g > (double)m_periodUs)
		g = (double)m_periodUs;
	return (uint32_t)(g + 0.5);
}

bool Epfc::CheckAndMark(uint32_t nodeId, uint32_t scenario, uint32_t rootId)
{
	uint64_t k = ((uint64_t)nodeId << 40) | ((uint64_t)scenario << 32) | (uint64_t)rootId;
	uint64_t period = Simulator::Now().GetMicroSeconds() / m_periodUs;
	auto it = m_lastPeriod.find(k);
	if (it != m_lastPeriod.end() && it->second == period)
		return false;
	m_lastPeriod[k] = period;
	return true;
}

void Epfc::SendDirectedPfc(uint32_t srcNodeId, uint32_t dstIp,
                           uint32_t pauseUs, uint32_t ttl)
{
	// 定向单播 0xFE(与基线广播 PFC 用 DIP 区分): PauseHeader.time = 暂停时长(us)
	Ptr<Packet> p = Create<Packet>(0);
	PauseHeader pauseh(pauseUs, 0, 0);
	p->AddHeader(pauseh);
	Ipv4Header ipv4h;
	ipv4h.SetProtocol(0xFE);
	ipv4h.SetDestination(Ipv4Address(dstIp));
	ipv4h.SetPayloadSize(p->GetSize());
	ipv4h.SetTtl(ttl);
	ipv4h.SetIdentification(0);
	p->AddHeader(ipv4h);
	PppHeader pp;
	pp.SetProtocol(0x0021);
	p->AddHeader(pp);
	printf("[EPFC_PFC] %lu dci=%u dst=%u pauseUs=%u ttl=%u\n",
	       Simulator::Now().GetTimeStep(), srcNodeId, dstIp, pauseUs, ttl);
	SendViaRoute(srcNodeId, p, dstIp);
}

void Epfc::SendProbeDeferred(uint32_t nodeId, Ptr<Packet> p, uint32_t dstIp)
{
	// 延迟一拍探测包投递(修复出队 trace 回调栈内同步发送的重入冲突)
	SendViaRoute(nodeId, p, dstIp);
}

bool Epfc::SendViaRoute(uint32_t srcNodeId, Ptr<Packet> p, uint32_t dstIp)
{
	Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(m_nodes[srcNodeId].node);
	if (!sw)
		return false;
	const auto &rt = sw->GetRouteTable();
	auto entry = rt.find(dstIp);
	if (entry == rt.end() || entry->second.empty())
		return false;
	uint32_t idx = entry->second[0];
	Ptr<QbbNetDevice> dev = DynamicCast<QbbNetDevice>(sw->GetDevice(idx));
	if (!dev || !dev->IsLinkUp())
		return false;
	CustomHeader ch(CustomHeader::L2_Header | CustomHeader::L3_Header);
	p->PeekHeader(ch);
	dev->SwitchSend(0, p, ch);
	return true;
}

// ==================== 周期采样 ====================

void Epfc::PeriodicSample()
{
	if (!m_enabled)
		return;
	for (auto &kv : m_nodes)
	{
		NodeCtx &ctx = kv.second;
		if (!ctx.isSwitch)
			continue;
		Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(ctx.node);
		if (!sw)
			continue;
		for (uint32_t port = 0; port < ctx.node->GetNDevices(); port++)
		{
			if (ctx.isDci)
			{
				// DCI: 统计入口端口数据队列 PG3-7 总和(仅统计; 自挤压判据用实时值)
				uint64_t q = 0;
				for (uint32_t qq = 3; qq < 8; qq++)
					q += sw->m_mmu->ingress_bytes[port][qq];
				ctx.deltaQ[port] = (int64_t)q - (int64_t)ctx.lastQ[port];
				ctx.lastQ[port] = q;
			}
			else
			{
				// 普通交换机: 统计出口端口队列
				Ptr<QbbNetDevice> dev = DynamicCast<QbbNetDevice>(ctx.node->GetDevice(port));
				if (!dev)
					continue;
				uint64_t q = dev->GetQueue()->GetNBytesTotal();
				ctx.deltaQ[port] = (int64_t)q - (int64_t)ctx.lastQ[port];
				ctx.lastQ[port] = q;
			}
		}
	}
	m_sampleEvent = Simulator::Schedule(MicroSeconds(m_periodUs),
	                                    &Epfc::PeriodicSample, this);
}

double Epfc::ThBytes(uint32_t nodeId, uint32_t port) const
{
	// 0.9 x min(端口 PFC headroom, bufferPool)
	Ptr<SwitchNode> sw = DynamicCast<SwitchNode>(m_nodes.at(nodeId).node);
	if (!sw)
		return 0;
	uint64_t cap = std::min(sw->m_mmu->xoff[port][0], sw->m_mmu->bufferPool);
	return m_thRatio * (double)cap;
}

} // namespace ns3
