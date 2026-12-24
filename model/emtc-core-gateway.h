/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_CORE_GATEWAY_H
#define EMTC_CORE_GATEWAY_H

#include "emtc-net-device.h"

#include "ns3/ipv4-address.h"
#include "ns3/ipv4-interface-container.h"
#include "ns3/net-device-container.h"
#include "ns3/node.h"
#include "ns3/object.h"

#include <string>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Lightweight IPv4 Core/Gateway helper connecting an eMTC eNB, its UEs,
 *        and an external Internet Remote Host without modifying src/lte.
 *
 * Assigns a UE IPv4 subnet (default 7.0.0.0/24), configures static IPv4 routing across
 * the eNB and a point-to-point backhaul link to the remote host, and registers UE
 * IPv4-to-IMSI/RNTI mappings at the eNB RRC.
 */
class EmtcCoreGateway : public Object
{
  public:
    static TypeId GetTypeId();

    EmtcCoreGateway();
    ~EmtcCoreGateway() override;

    /**
     * @brief Configure backhaul data rate and propagation delay between eNB and Remote Host.
     * @param dataRate Backhaul data rate string (e.g., "100Mbps").
     * @param delay Backhaul one-way delay (e.g., "5ms").
     */
    void SetBackhaulAttributes(const std::string& dataRate, const std::string& delay);

    /**
     * @brief Install InternetStack (if not already installed), assign IPv4 addresses,
     *        connect eNB to remoteHost via point-to-point backhaul, and install routes.
     * @param enbDev Serving EmtcEnbNetDevice.
     * @param ueDevs Container of EmtcUeNetDevice attached (or attaching) to enbDev.
     * @param remoteHost External application server / remote host node (may be null for local eNB apps).
     * @return Ipv4InterfaceContainer of assigned UE IPv4 interfaces (matching ueDevs order).
     */
    Ipv4InterfaceContainer SetupIpConnectivity(Ptr<EmtcEnbNetDevice> enbDev,
                                               const NetDeviceContainer& ueDevs,
                                               Ptr<Node> remoteHost = nullptr);

    /**
     * @brief Get assigned IPv4 address of the Remote Host (on the backhaul link).
     * @return Remote host IPv4 address.
     */
    Ipv4Address GetRemoteHostAddress() const;

    /**
     * @brief Get assigned IPv4 address of the eNB radio interface (UE default gateway).
     * @return eNB radio-side IPv4 address.
     */
    Ipv4Address GetEnbGatewayAddress() const;

  private:
    std::string m_ueSubnetBase{"7.0.0.0"};
    std::string m_ueSubnetMask{"255.255.255.0"};
    std::string m_backhaulSubnetBase{"10.1.0.0"};
    std::string m_backhaulSubnetMask{"255.255.255.252"};
    std::string m_backhaulDataRate{"100Mbps"};
    std::string m_backhaulDelay{"2ms"};
    Ipv4Address m_remoteHostAddr;
    Ipv4Address m_enbGatewayAddr;
};

} // namespace ns3

#endif // EMTC_CORE_GATEWAY_H
