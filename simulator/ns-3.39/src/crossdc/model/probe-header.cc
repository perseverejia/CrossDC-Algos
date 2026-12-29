#include "probe-header.h"
#include "ns3/log.h"

namespace ns3 {

NS_OBJECT_ENSURE_REGISTERED (ProbeHeader);

TypeId ProbeHeader::GetTypeId (void)
{
	static TypeId tid = TypeId ("ns3::ProbeHeader")
	                    .SetParent<Header> ()
	                    .AddConstructor<ProbeHeader> ()
	                    ;
	return tid;
}

ProbeHeader::ProbeHeader ()
	: m_sip(0), m_dip(0), m_key(0), m_qlen(0), m_deltaQ(0), m_portRate(0)
{}

void ProbeHeader::SetSip (uint32_t sip) { m_sip = sip; }
uint32_t ProbeHeader::GetSip (void) const { return m_sip; }
void ProbeHeader::SetDip (uint32_t dip) { m_dip = dip; }
uint32_t ProbeHeader::GetDip (void) const { return m_dip; }
void ProbeHeader::SetKey (uint8_t key) { m_key = key; }
uint8_t ProbeHeader::GetKey (void) const { return m_key; }
void ProbeHeader::SetQLen (uint32_t qlen) { m_qlen = qlen; }
uint32_t ProbeHeader::GetQLen (void) const { return m_qlen; }
void ProbeHeader::SetDeltaQ (uint32_t deltaQ) { m_deltaQ = deltaQ; }
uint32_t ProbeHeader::GetDeltaQ (void) const { return m_deltaQ; }
void ProbeHeader::SetPortRate (uint64_t rate) { m_portRate = rate; }
uint64_t ProbeHeader::GetPortRate (void) const { return m_portRate; }

TypeId ProbeHeader::GetInstanceTypeId (void) const { return GetTypeId (); }
void ProbeHeader::Print (std::ostream &os) const
{
	os << "Probe(sip=" << Ipv4Address(m_sip) << " dip=" << Ipv4Address(m_dip)
	   << " key=" << (uint32_t)m_key << " qlen=" << m_qlen
	   << " deltaQ=" << m_deltaQ << " rate=" << m_portRate << ")";
}

uint32_t ProbeHeader::GetSerializedSize (void) const
{
	return 4 + 4 + 1 + 4 + 4 + 8; // 25 bytes
}

void ProbeHeader::Serialize (Buffer::Iterator start) const
{
	start.WriteHtonU32 (m_sip);
	start.WriteHtonU32 (m_dip);
	start.WriteU8 (m_key);
	start.WriteHtonU32 (m_qlen);
	start.WriteHtonU32 (m_deltaQ);
	start.WriteHtonU64 (m_portRate);
}

uint32_t ProbeHeader::Deserialize (Buffer::Iterator start)
{
	m_sip = start.ReadNtohU32 ();
	m_dip = start.ReadNtohU32 ();
	m_key = start.ReadU8 ();
	m_qlen = start.ReadNtohU32 ();
	m_deltaQ = start.ReadNtohU32 ();
	m_portRate = start.ReadNtohU64 ();
	return GetSerializedSize ();
}

} /* namespace ns3 */
