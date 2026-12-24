/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-net-device.h"

#include "ns3/iana-ieee802-numbers.h"
#include "ns3/ipv4-header.h"
#include "ns3/ipv6-header.h"
#include "ns3/log.h"
#include "ns3/uinteger.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcNetDevice");

NS_OBJECT_ENSURE_REGISTERED(EmtcNetDevice);
NS_OBJECT_ENSURE_REGISTERED(EmtcEnbNetDevice);
NS_OBJECT_ENSURE_REGISTERED(EmtcUeNetDevice);

// =========================================================================
// EmtcNetDevice
// =========================================================================

TypeId
EmtcNetDevice::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcNetDevice")
                            .SetParent<NetDevice>()
                            .SetGroupName("Emtc")
                            .AddAttribute("Mtu",
                                          "MAC-level Maximum Transmission Unit",
                                          UintegerValue(1500),
                                          MakeUintegerAccessor(&EmtcNetDevice::SetMtu,
                                                               &EmtcNetDevice::GetMtu),
                                          MakeUintegerChecker<uint16_t>())
                            .AddTraceSource("RxDrop",
                                            "Packet dropped due to missing protocol handler",
                                            MakeTraceSourceAccessor(&EmtcNetDevice::m_rxDropTrace),
                                            "ns3::Packet::TracedCallback");
    return tid;
}

EmtcNetDevice::EmtcNetDevice()
    : m_address(Mac48Address::Allocate())
{
    NS_LOG_FUNCTION(this);
}

EmtcNetDevice::~EmtcNetDevice()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcNetDevice::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_node = nullptr;
    m_rxCallback.Nullify();
    NetDevice::DoDispose();
}

void
EmtcNetDevice::SetIfIndex(const uint32_t index)
{
    m_ifIndex = index;
}

uint32_t
EmtcNetDevice::GetIfIndex() const
{
    return m_ifIndex;
}

Ptr<Channel>
EmtcNetDevice::GetChannel() const
{
    return nullptr;
}

void
EmtcNetDevice::SetAddress(Address address)
{
    m_address = Mac48Address::ConvertFrom(address);
}

Address
EmtcNetDevice::GetAddress() const
{
    return m_address;
}

bool
EmtcNetDevice::SetMtu(const uint16_t mtu)
{
    m_mtu = mtu;
    return true;
}

uint16_t
EmtcNetDevice::GetMtu() const
{
    return m_mtu;
}

bool
EmtcNetDevice::IsLinkUp() const
{
    return m_linkUp;
}

void
EmtcNetDevice::AddLinkChangeCallback(Callback<void> callback)
{
    m_linkChangeCallbacks.ConnectWithoutContext(callback);
}

bool
EmtcNetDevice::IsBroadcast() const
{
    return true;
}

Address
EmtcNetDevice::GetBroadcast() const
{
    return Mac48Address::GetBroadcast();
}

bool
EmtcNetDevice::IsMulticast() const
{
    return false;
}

Address
EmtcNetDevice::GetMulticast(Ipv4Address multicastGroup) const
{
    return Mac48Address::GetMulticast(multicastGroup);
}

Address
EmtcNetDevice::GetMulticast(Ipv6Address addr) const
{
    return Mac48Address::GetMulticast(addr);
}

bool
EmtcNetDevice::IsBridge() const
{
    return false;
}

bool
EmtcNetDevice::IsPointToPoint() const
{
    return false;
}

bool
EmtcNetDevice::SendFrom(Ptr<Packet> packet,
                        const Address& source,
                        const Address& dest,
                        uint16_t protocolNumber)
{
    (void)source;
    return Send(packet, dest, protocolNumber);
}

Ptr<Node>
EmtcNetDevice::GetNode() const
{
    return m_node;
}

void
EmtcNetDevice::SetNode(Ptr<Node> node)
{
    m_node = node;
}

bool
EmtcNetDevice::NeedsArp() const
{
    return false;
}

void
EmtcNetDevice::SetReceiveCallback(ReceiveCallback cb)
{
    m_rxCallback = cb;
}

void
EmtcNetDevice::SetPromiscReceiveCallback(PromiscReceiveCallback cb)
{
    (void)cb;
}

bool
EmtcNetDevice::SupportsSendFrom() const
{
    return false;
}

void
EmtcNetDevice::Receive(Ptr<Packet> packet)
{
    if (!packet || m_rxCallback.IsNull())
    {
        return;
    }

    Ipv4Header v4;
    Ipv6Header v6;
    if (packet->PeekHeader(v4) != 0)
    {
        if (!m_rxCallback(this, packet, iana::ieee802numbers::IPV4, Address()))
        {
            m_rxDropTrace(packet);
        }
    }
    else if (packet->PeekHeader(v6) != 0)
    {
        if (!m_rxCallback(this, packet, iana::ieee802numbers::IPV6, Address()))
        {
            m_rxDropTrace(packet);
        }
    }
    else
    {
        m_rxDropTrace(packet);
    }
}

// =========================================================================
// EmtcEnbNetDevice
// =========================================================================

TypeId
EmtcEnbNetDevice::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcEnbNetDevice")
                            .SetParent<EmtcNetDevice>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcEnbNetDevice>();
    return tid;
}

EmtcEnbNetDevice::EmtcEnbNetDevice()
{
    NS_LOG_FUNCTION(this);
}

EmtcEnbNetDevice::~EmtcEnbNetDevice()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcEnbNetDevice::DoInitialize()
{
    NS_LOG_FUNCTION(this);
    if (m_phy)
    {
        m_phy->Initialize();
    }
    EmtcNetDevice::DoInitialize();
}

void
EmtcEnbNetDevice::DoDispose()
{
    NS_LOG_FUNCTION(this);
    if (m_rrc)
    {
        m_rrc->Dispose();
    }
    if (m_mac)
    {
        m_mac->Dispose();
    }
    if (m_phy)
    {
        m_phy->Dispose();
    }
    m_rrc = nullptr;
    m_mac = nullptr;
    m_phy = nullptr;
    EmtcNetDevice::DoDispose();
}

bool
EmtcEnbNetDevice::Send(Ptr<Packet> packet, const Address& dest, uint16_t protocolNumber)
{
    (void)dest;
    (void)protocolNumber;
    if (!m_rrc || !packet)
    {
        return false;
    }
    return m_rrc->SendDlData(packet);
}

void
EmtcEnbNetDevice::SetCellId(uint16_t cellId)
{
    m_cellId = cellId;
    if (m_phy)
    {
        m_phy->SetCellId(cellId);
    }
}

uint16_t
EmtcEnbNetDevice::GetCellId() const
{
    return m_cellId;
}

void
EmtcEnbNetDevice::SetPhy(Ptr<EmtcEnbPhy> phy)
{
    m_phy = phy;
}

Ptr<EmtcEnbPhy>
EmtcEnbNetDevice::GetPhy() const
{
    return m_phy;
}

void
EmtcEnbNetDevice::SetMac(Ptr<EmtcEnbMac> mac)
{
    m_mac = mac;
}

Ptr<EmtcEnbMac>
EmtcEnbNetDevice::GetMac() const
{
    return m_mac;
}

void
EmtcEnbNetDevice::SetRrc(Ptr<EmtcEnbRrc> rrc)
{
    m_rrc = rrc;
    if (m_rrc)
    {
        m_rrc->SetUlPacketRxCallback(MakeCallback(&EmtcEnbNetDevice::OnUlPacketFromRrc, this));
    }
}

Ptr<EmtcEnbRrc>
EmtcEnbNetDevice::GetRrc() const
{
    return m_rrc;
}

void
EmtcEnbNetDevice::OnUlPacketFromRrc(Ptr<Packet> packet, uint16_t rnti)
{
    (void)rnti;
    Receive(packet);
}

// =========================================================================
// EmtcUeNetDevice
// =========================================================================

TypeId
EmtcUeNetDevice::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcUeNetDevice")
                            .SetParent<EmtcNetDevice>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcUeNetDevice>();
    return tid;
}

EmtcUeNetDevice::EmtcUeNetDevice()
{
    NS_LOG_FUNCTION(this);
}

EmtcUeNetDevice::~EmtcUeNetDevice()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcUeNetDevice::DoInitialize()
{
    NS_LOG_FUNCTION(this);
    if (m_phy)
    {
        m_phy->Initialize();
    }
    EmtcNetDevice::DoInitialize();
}

void
EmtcUeNetDevice::DoDispose()
{
    NS_LOG_FUNCTION(this);
    if (m_rrc)
    {
        m_rrc->Dispose();
    }
    if (m_mac)
    {
        m_mac->Dispose();
    }
    if (m_phy)
    {
        m_phy->Dispose();
    }
    m_rrc = nullptr;
    m_mac = nullptr;
    m_phy = nullptr;
    m_targetEnb = nullptr;
    EmtcNetDevice::DoDispose();
}

bool
EmtcUeNetDevice::Send(Ptr<Packet> packet, const Address& dest, uint16_t protocolNumber)
{
    (void)dest;
    (void)protocolNumber;
    if (!m_rrc || !packet)
    {
        return false;
    }
    return m_rrc->SendUlData(packet);
}

void
EmtcUeNetDevice::SetImsi(uint64_t imsi)
{
    m_imsi = imsi;
    if (m_rrc)
    {
        m_rrc->SetImsi(imsi);
    }
    if (m_phy)
    {
        m_phy->SetImsi(imsi);
    }
    if (m_mac)
    {
        m_mac->SetImsi(imsi);
    }
}

uint64_t
EmtcUeNetDevice::GetImsi() const
{
    return m_imsi;
}

void
EmtcUeNetDevice::SetPhy(Ptr<EmtcUePhy> phy)
{
    m_phy = phy;
}

Ptr<EmtcUePhy>
EmtcUeNetDevice::GetPhy() const
{
    return m_phy;
}

void
EmtcUeNetDevice::SetMac(Ptr<EmtcUeMac> mac)
{
    m_mac = mac;
}

Ptr<EmtcUeMac>
EmtcUeNetDevice::GetMac() const
{
    return m_mac;
}

void
EmtcUeNetDevice::SetRrc(Ptr<EmtcUeRrc> rrc)
{
    m_rrc = rrc;
    if (m_rrc)
    {
        m_rrc->SetDlPacketRxCallback(MakeCallback(&EmtcUeNetDevice::OnDlPacketFromRrc, this));
    }
}

Ptr<EmtcUeRrc>
EmtcUeNetDevice::GetRrc() const
{
    return m_rrc;
}

void
EmtcUeNetDevice::SetTargetEnb(Ptr<EmtcEnbNetDevice> enb)
{
    m_targetEnb = enb;
}

Ptr<EmtcEnbNetDevice>
EmtcUeNetDevice::GetTargetEnb() const
{
    return m_targetEnb;
}

void
EmtcUeNetDevice::OnDlPacketFromRrc(Ptr<Packet> packet)
{
    Receive(packet);
}

} // namespace ns3
