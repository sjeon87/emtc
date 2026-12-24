/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_NET_DEVICE_H
#define EMTC_NET_DEVICE_H

#include "emtc-common.h"
#include "emtc-enb-phy.h"
#include "emtc-mac.h"
#include "emtc-rrc.h"
#include "emtc-ue-phy.h"

#include "ns3/mac48-address.h"
#include "ns3/net-device.h"
#include "ns3/node.h"
#include "ns3/traced-callback.h"

#include <cstdint>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Base NetDevice for eMTC eNB and UE nodes (IPv4/IPv6 capable without ARP overhead).
 */
class EmtcNetDevice : public NetDevice
{
  public:
    static TypeId GetTypeId();

    EmtcNetDevice();
    ~EmtcNetDevice() override;

    void DoDispose() override;

    // NetDevice overrides
    void SetIfIndex(const uint32_t index) override;
    uint32_t GetIfIndex() const override;
    Ptr<Channel> GetChannel() const override;
    void SetAddress(Address address) override;
    Address GetAddress() const override;
    bool SetMtu(const uint16_t mtu) override;
    uint16_t GetMtu() const override;
    bool IsLinkUp() const override;
    void AddLinkChangeCallback(Callback<void> callback) override;
    bool IsBroadcast() const override;
    Address GetBroadcast() const override;
    bool IsMulticast() const override;
    Address GetMulticast(Ipv4Address multicastGroup) const override;
    Address GetMulticast(Ipv6Address addr) const override;
    bool IsBridge() const override;
    bool IsPointToPoint() const override;
    bool SendFrom(Ptr<Packet> packet,
                  const Address& source,
                  const Address& dest,
                  uint16_t protocolNumber) override;
    Ptr<Node> GetNode() const override;
    void SetNode(Ptr<Node> node) override;
    bool NeedsArp() const override;
    void SetReceiveCallback(ReceiveCallback cb) override;
    void SetPromiscReceiveCallback(PromiscReceiveCallback cb) override;
    bool SupportsSendFrom() const override;

    /**
     * @brief Deliver a received IP packet up to the node's Internet stack.
     * @param packet Received IPv4/IPv6 packet.
     */
    void Receive(Ptr<Packet> packet);

  protected:
    Ptr<Node> m_node;
    Mac48Address m_address;
    uint32_t m_ifIndex{0};
    uint16_t m_mtu{1500};
    bool m_linkUp{true};
    ReceiveCallback m_rxCallback;
    TracedCallback<> m_linkChangeCallbacks;
    TracedCallback<Ptr<const Packet>> m_rxDropTrace;
};

/**
 * @ingroup emtc
 * @brief eMTC eNodeB NetDevice (terrestrial eNB or NTN satellite/gateway RAN node).
 */
class EmtcEnbNetDevice : public EmtcNetDevice
{
  public:
    static TypeId GetTypeId();

    EmtcEnbNetDevice();
    ~EmtcEnbNetDevice() override;

    void DoInitialize() override;
    void DoDispose() override;

    bool Send(Ptr<Packet> packet, const Address& dest, uint16_t protocolNumber) override;

    void SetCellId(uint16_t cellId);
    uint16_t GetCellId() const;

    void SetPhy(Ptr<EmtcEnbPhy> phy);
    Ptr<EmtcEnbPhy> GetPhy() const;

    void SetMac(Ptr<EmtcEnbMac> mac);
    Ptr<EmtcEnbMac> GetMac() const;

    void SetRrc(Ptr<EmtcEnbRrc> rrc);
    Ptr<EmtcEnbRrc> GetRrc() const;

  private:
    void OnUlPacketFromRrc(Ptr<Packet> packet, uint16_t rnti);

    uint16_t m_cellId{1};
    Ptr<EmtcEnbPhy> m_phy;
    Ptr<EmtcEnbMac> m_mac;
    Ptr<EmtcEnbRrc> m_rrc;
};

/**
 * @ingroup emtc
 * @brief eMTC UE NetDevice (Cat-M1 / Cat-M2, HD-FDD / FD-FDD, TN / NTN).
 */
class EmtcUeNetDevice : public EmtcNetDevice
{
  public:
    static TypeId GetTypeId();

    EmtcUeNetDevice();
    ~EmtcUeNetDevice() override;

    void DoInitialize() override;
    void DoDispose() override;

    bool Send(Ptr<Packet> packet, const Address& dest, uint16_t protocolNumber) override;

    void SetImsi(uint64_t imsi);
    uint64_t GetImsi() const;

    void SetPhy(Ptr<EmtcUePhy> phy);
    Ptr<EmtcUePhy> GetPhy() const;

    void SetMac(Ptr<EmtcUeMac> mac);
    Ptr<EmtcUeMac> GetMac() const;

    void SetRrc(Ptr<EmtcUeRrc> rrc);
    Ptr<EmtcUeRrc> GetRrc() const;

    void SetTargetEnb(Ptr<EmtcEnbNetDevice> enb);
    Ptr<EmtcEnbNetDevice> GetTargetEnb() const;

  private:
    void OnDlPacketFromRrc(Ptr<Packet> packet);

    uint64_t m_imsi{0};
    Ptr<EmtcUePhy> m_phy;
    Ptr<EmtcUeMac> m_mac;
    Ptr<EmtcUeRrc> m_rrc;
    Ptr<EmtcEnbNetDevice> m_targetEnb;
};

} // namespace ns3

#endif // EMTC_NET_DEVICE_H
