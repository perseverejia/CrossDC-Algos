/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
* Copyright (c) 2006 Georgia Tech Research Corporation, INRIA
*
* This program is free software; you can redistribute it and/or modify
* it under the terms of the GNU General Public License version 2 as
* published by the Free Software Foundation;
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with this program; if not, write to the Free Software
* Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
*
* Author: Yibo Zhu <yibzh@microsoft.com>
*/
#ifndef QBB_NET_DEVICE_H
#define QBB_NET_DEVICE_H

#include "ns3/point-to-point-net-device.h"
#include "ns3/qbb-channel.h"
//#include "ns3/fivetuple.h"
#include "ns3/event-id.h"
#include "ns3/broadcom-egress-queue.h"
#include "ns3/ipv4.h"
#include "ns3/ipv4-header.h"
#include "ns3/udp-header.h"
#include "ns3/rdma-queue-pair.h"
#include <vector>
#include<map>
// #include <ns3/rdma.h>
// #define ENABLE_QP 1

namespace ns3 {

class RdmaEgressQueue : public Object{
public:
	static const uint32_t qCnt = 8;
	static uint32_t ack_q_idx;
	static uint32_t tcpip_q_idx;
	int m_qlast;
	uint32_t m_rrlast;
	Ptr<DropTailQueue<Packet>> m_ackQ; // highest priority queue
	Ptr<RdmaQueuePairGroup> m_qpGrp; // queue pairs

	// callback for get next packet
	typedef Callback<Ptr<Packet>, Ptr<RdmaQueuePair> > RdmaGetNxtPkt;
	RdmaGetNxtPkt m_rdmaGetNxtPkt;

	static TypeId GetTypeId (void);
	RdmaEgressQueue();
	Ptr<Packet> DequeueQindex(int qIndex);
	int GetNextQindex(bool paused[]);
	int GetLastQueue();
	uint32_t GetNBytes(uint32_t qIndex);
	uint32_t GetFlowCount(void);
	Ptr<RdmaQueuePair> GetQp(uint32_t i);
	void RecoverQueue(uint32_t i);
	void EnqueueHighPrioQ(Ptr<Packet> p);
	void CleanHighPrio(TracedCallback<Ptr<const Packet>, uint32_t> dropCb);

	TracedCallback<Ptr<const Packet>, uint32_t> m_traceRdmaEnqueue;
	TracedCallback<Ptr<const Packet>, uint32_t> m_traceRdmaDequeue;

	Ptr<QbbNetDevice> qb_dev;
	bool dummy_paused[8];
	uint64_t hostDequeueIndex;
};

/**
 * \class QbbNetDevice
 * \brief A Device for a IEEE 802.1Qbb Network Link.
 */
class QbbNetDevice : public PointToPointNetDevice 
{
public:
  static const uint32_t qCnt = 8;	// Number of queues/priorities used

  static TypeId GetTypeId (void);

  QbbNetDevice ();
  virtual ~QbbNetDevice ();

  /**
   * Receive a packet from a connected PointToPointChannel.
   *
   * This is to intercept the same call from the PointToPointNetDevice
   * so that the pause messages are honoured without letting
   * PointToPointNetDevice::Receive(p) know
   *
   * @see PointToPointNetDevice
   * @param p Ptr to the received packet.
   */
  virtual void Receive (Ptr<Packet> p);

  /**
   * 实际接收处理(Receive 的延迟版本):NicDelay 仅对主机节点生效,
   * 模拟从物理链路到协议栈的网卡处理时延
   */
  void DoReceive (Ptr<Packet> p);

  /**
   * Send a packet to the channel by putting it to the queue
   * of the corresponding priority class
   *
   * @param packet Ptr to the packet to send
   * @param dest Unused
   * @param protocolNumber Protocol used in packet
   */
  virtual bool Send(Ptr<Packet> packet, const Address &dest, uint16_t protocolNumber);
  virtual bool SwitchSend (uint32_t qIndex, Ptr<Packet> packet, CustomHeader &ch);
  // ===== 通用基础设施钩子(供上层机制挂载, 与具体机制无关) =====
  // 通用接收钩子: 每个收包在基线处理前先交给回调; 回调返回 true 表示已消费, 不再走基线
  // 典型用途: 单播 PFC(带暂停时长)分流/自定义控制包拦截等
  void SetRxHook (Callback<bool, Ptr<NetDevice>, uint32_t, Ptr<Packet>, CustomHeader &> cb);
  // 带时长的队列暂停(到时自动恢复), 与基线广播 PFC(等 XON)语义隔离
  void PauseQueuesFor (uint32_t qIndex, uint32_t pauseUs);
  // 端口级带时长暂停: 独立于队列级 PFC 状态(m_paused)与队列级定时暂停,
  // 仅作用于数据队列 1..qCnt-1, 保留 q0 控制通道(PFC/CNP 发送不受阻, 防 RESUME 死锁);
  // pauseUs=0 语义为立即解除(兜底, 防调用方误传 0 造成永久暂停)
  void PausePortFor (uint32_t pauseUs);
  Address GetRemote (void) const;
  virtual void SetReceiveCallback (NetDevice::ReceiveCallback cb);


  DataRate GetDataRate();

  /**
   * Get the size of Tx buffer available in the device
   *
   * @return buffer available in bytes
   */
  //virtual uint32_t GetTxAvailable(unsigned) const;

  /**
   * TracedCallback hooks
   */
  void ConnectWithoutContext(const CallbackBase& callback);
  void DisconnectWithoutContext(const CallbackBase& callback);

  bool Attach (Ptr<QbbChannel> ch);

   virtual Ptr<Channel> GetChannel (void) const;

   void SetQueue (Ptr<BEgressQueue> q);
   Ptr<BEgressQueue> GetQueue ();

   void SetQueueFifo (Ptr<DropTailQueue<Packet>> q);
   Ptr<DropTailQueue<Packet>> GetQueueFifo ();

   virtual bool IsQbb(void) const;
   void NewQp(Ptr<RdmaQueuePair> qp);
   void ReassignedQp(Ptr<RdmaQueuePair> qp);
   void TriggerTransmit(void);

	void SendPfc(uint32_t qIndex, uint32_t type); // type: 0 = pause, 1 = resume

	// ========== 长链路(WAN)端口标志:由 workload 拓扑解析显式设置 ==========
	// 真值来源 = topology 文件第 3 行的长链路编号列表(如 "14" = 第 14 条链路);
	// 取代各模块自判 channel delay > 100us 的旧方案(阈值去留由拓扑声明决定)
	void SetWanPort(bool on) { m_wanPort = on; }
	bool IsWanPort(void) const { return m_wanPort; }
	bool m_wanPort;

	TracedCallback<Ptr<const Packet>, uint32_t> m_traceEnqueue;
	TracedCallback<Ptr<const Packet>, uint32_t> m_traceDequeue;
	TracedCallback<Ptr<const Packet>, uint32_t> m_traceDrop;
	TracedCallback<uint32_t> m_tracePfc; // 0: resume, 1: pause
	uint64_t getTxBytes(){
				uint64_t temp=numTxBytes;
				numTxBytes=0;
				return temp;
			}
	uint64_t numTxBytes=0;
	uint64_t numTxBytesLast=0;
	uint64_t totalBytesSent=0;

	uint64_t getNumTxBytes(){
		uint64_t temp;
		temp = totalBytesSent-numTxBytesLast;
		numTxBytesLast=totalBytesSent;
		return temp;
	}

	uint64_t numRxBytes=0;
	uint64_t numRxBytesLast=0;
	uint64_t totalBytesRcvd=0;
	
	uint64_t getNumRxBytes(){
		uint64_t temp;
		temp = totalBytesRcvd-numRxBytesLast;
		numRxBytesLast=totalBytesRcvd;
		return temp;
	}

protected:

	//Ptr<Node> m_node;

  bool TransmitStart (Ptr<Packet> p);
  
  virtual void DoDispose(void);

  /// Reset the channel into READY state and try transmit again
  virtual void TransmitComplete(void);

  /// Look for an available packet and send it using TransmitStart(p)
  virtual void DequeueAndTransmit(void);

  /// Resume a paused queue and call DequeueAndTransmit()
  virtual void Resume(unsigned qIndex);

  bool ProcessHeader (Ptr<Packet> p, uint16_t& param);

    static uint16_t PppToEther (uint16_t proto);

    static uint16_t EtherToPpp (uint16_t proto);

  /**
   * The queues for each priority class.
   * @see class Queue
   * @see class InfiniteQueue
   */
  Ptr<BEgressQueue> m_queue;

  Ptr<DropTailQueue<Packet>> m_queueFifo;


  Ptr<QbbChannel> m_channel;
  
  //pfc
  bool m_qbbEnabled;	//< PFC behaviour enabled
  bool m_qcnEnabled;
  bool m_dynamicth;
  uint32_t m_pausetime;	//< Time for each Pause
  bool m_paused[qCnt];	//< Whether a queue paused
  bool dummy_paused[qCnt];

  //qcn

  /* RP parameters */
  EventId  m_nextSend;		//< The next send event
  // 通用设施: 接收钩子 + 带时长暂停的定时恢复事件
  Callback<bool, Ptr<NetDevice>, uint32_t, Ptr<Packet>, CustomHeader &> m_rxHook;
  EventId  m_pauseForResumeEvent[qCnt]; //< PauseQueuesFor 的定时恢复事件(per queue)
  // 端口级暂停(独立状态, 与 m_paused 互不干扰): true 表示数据队列被端口级暂停
  bool m_portPausedQ[qCnt];
  EventId m_portResumeEvent;            //< PausePortFor 的定时恢复事件
  void ResumePort (void);               //< 端口级暂停到期恢复(幂等, 无断言)
  /* State variable for rate-limited queues */

  //qcn

  struct ECNAccount{
	  Ipv4Address source;
	  uint32_t qIndex;
	  uint32_t port;
	  uint8_t ecnbits;
	  uint16_t qfb;
	  uint16_t total;
  };

  std::vector<ECNAccount> *m_ecn_source;

  // 网卡处理延迟(接收端,仅主机节点生效)
  Time m_nicDelay;  // 从物理链路到协议栈的处理时延

public:
	Ptr<RdmaEgressQueue> m_rdmaEQ;
	void RdmaEnqueueHighPrioQ(Ptr<Packet> p);

	// callback for processing packet in RDMA
	typedef Callback<int, Ptr<Packet>, CustomHeader&> RdmaReceiveCb;
	RdmaReceiveCb m_rdmaReceiveCb;
	// callback for link down
	typedef Callback<void, Ptr<QbbNetDevice> > RdmaLinkDownCb;
	RdmaLinkDownCb m_rdmaLinkDownCb;
	// callback for sent a packet
	typedef Callback<void, Ptr<RdmaQueuePair>, Ptr<Packet>, Time> RdmaPktSent;
	RdmaPktSent m_rdmaPktSent;

	Ptr<RdmaEgressQueue> GetRdmaQueue();
	void TakeDown(); // take down this device
	void UpdateNextAvail(Time t);

	TracedCallback<Ptr<const Packet>, Ptr<RdmaQueuePair> > m_traceQpDequeue; // the trace for printing dequeue

	uint64_t hostDequeueIndex;
};

} // namespace ns3

#endif // QBB_NET_DEVICE_H
