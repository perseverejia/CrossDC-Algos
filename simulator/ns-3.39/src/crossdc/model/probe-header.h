#ifndef PROBE_HEADER_H
#define PROBE_HEADER_H

#include "ns3/header.h"
#include "ns3/buffer.h"
#include "ns3/ipv4-address.h"

namespace ns3 {

/**
 * DCI 探测包载荷 (协议号 0xFB)
 * 由普通交换机在出口端口队列超过 0.9xPFC 阈值且队列增长量>0 时, 按概率截取
 * 数据包 [SIP,DIP] 生成, 一式两份分别发往 SIP 与 DIP, 只能被 DCI 交换机
 * 识别并销毁(通过通用 RxHook 拦截, 实现位于 crossdc 模块)。
 * 载荷: [SIP, DIP, key, 队列长度, 队列增长量, 探测端口带宽]
 *   key = 1 表示本包目的地址是 SIP (发往发送方的副本)
 *   key = 0 表示本包目的地址是 DIP (发往接收方的副本)
 *   队列增长量 deltaQ 只允许正值 (队列回落时不生成探测包)
 *   portRate 为探测交换机拥塞出口端口的带宽 (bps), 供 DCI 计算 F/g
 */
class ProbeHeader : public Header
{
public:
	static TypeId GetTypeId (void);
	ProbeHeader ();

	void SetSip (uint32_t sip);
	uint32_t GetSip (void) const;
	void SetDip (uint32_t dip);
	uint32_t GetDip (void) const;
	void SetKey (uint8_t key);
	uint8_t GetKey (void) const;
	void SetQLen (uint32_t qlen);
	uint32_t GetQLen (void) const;
	void SetDeltaQ (uint32_t deltaQ);
	uint32_t GetDeltaQ (void) const;
	void SetPortRate (uint64_t rate);
	uint64_t GetPortRate (void) const;

	virtual TypeId GetInstanceTypeId (void) const;
	virtual void Print (std::ostream &os) const;
	virtual uint32_t GetSerializedSize (void) const;
	virtual void Serialize (Buffer::Iterator start) const;
	virtual uint32_t Deserialize (Buffer::Iterator start);

private:
	uint32_t m_sip;
	uint32_t m_dip;
	uint8_t m_key;
	uint32_t m_qlen;
	uint32_t m_deltaQ;
	uint64_t m_portRate;
};

} /* namespace ns3 */

#endif /* PROBE_HEADER_H */
