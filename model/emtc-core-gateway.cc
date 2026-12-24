/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-core-gateway.h"

#include "ns3/boolean.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/ipv4-address-helper.h"
#include "ns3/ipv4-static-routing-helper.h"
#include "ns3/ipv4.h"
#include "ns3/log.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/string.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcCoreGateway");

NS_OBJECT_ENSURE_REGISTERED(EmtcCoreGateway);

TypeId
EmtcCoreGateway::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcCoreGateway")
                            .SetParent<Object>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcCoreGateway>()
                            .AddAttribute("BackhaulDataRate",
                                          "Backhaul link data rate between eNB and Remote Host",
                                          StringValue("100Mbps"),
                                          MakeStringAccessor(&EmtcCoreGateway::m_backhaulDataRate),
                                          MakeStringChecker())
                            .AddAttribute("BackhaulDelay",
                                          "Backhaul link delay between eNB and Remote Host",
                                          StringValue("2ms"),
                                          MakeStringAccessor(&EmtcCoreGateway::m_backhaulDelay),
                                          MakeStringChecker());
    return tid;
}

EmtcCoreGateway::EmtcCoreGateway()
{
    NS_LOG_FUNCTION(this);
}

EmtcCoreGateway::~EmtcCoreGateway()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcCoreGateway::SetBackhaulAttributes(const std::string& dataRate, const std::string& delay)
{
    m_backhaulDataRate = dataRate;
    m_backhaulDelay = delay;
}

Ipv4InterfaceContainer
EmtcCoreGateway::SetupIpConnectivity(Ptr<EmtcEnbNetDevice> enbDev,
                                     const NetDeviceContainer& ueDevs,
                                     Ptr<Node> remoteHost)
{
    NS_LOG_FUNCTION(this << enbDev << ueDevs.GetN() << remoteHost);

    InternetStackHelper internet;
    auto ensureInternet = [&internet](Ptr<Node> node) {
        if (node && !node->GetObject<Ipv4>())
        {
            internet.Install(node);
        }
    };

    Ptr<Node> enbNode = enbDev->GetNode();
    ensureInternet(enbNode);
    if (remoteHost)
    {
        ensureInternet(remoteHost);
    }
    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
    {
        ensureInternet(ueDevs.Get(i)->GetNode());
    }

    // Enable IPv4 forwarding on eNB node so it acts as a gateway to the remote host.
    Ptr<Ipv4> enbIpv4 = enbNode->GetObject<Ipv4>();
    enbIpv4->SetAttribute("IpForward", BooleanValue(true));

    // Assign UE subnet (7.0.0.1 for eNB radio interface, 7.0.0.2+ for UEs).
    Ipv4AddressHelper ueIpHelper;
    ueIpHelper.SetBase(m_ueSubnetBase.c_str(), m_ueSubnetMask.c_str());

    NetDeviceContainer radioDevs;
    radioDevs.Add(enbDev);
    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
    {
        radioDevs.Add(ueDevs.Get(i));
    }

    Ipv4InterfaceContainer allRadioIfs = ueIpHelper.Assign(radioDevs);
    m_enbGatewayAddr = allRadioIfs.GetAddress(0);

    Ipv4InterfaceContainer ueIfs;
    Ipv4StaticRoutingHelper staticRouting;

    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
    {
        auto ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(i));
        Ipv4Address ueAddr = allRadioIfs.GetAddress(i + 1);
        ueIfs.Add(allRadioIfs.Get(i + 1));

        // Register UE IPv4 -> IMSI (and RNTI if already connected) at eNB RRC for DL routing.
        if (ueDev && enbDev->GetRrc())
        {
            enbDev->GetRrc()->MapIpv4ToImsi(ueAddr, ueDev->GetImsi());
            uint16_t rnti = enbDev->GetRrc()->GetRntiByImsi(ueDev->GetImsi());
            if (rnti != 0)
            {
                enbDev->GetRrc()->MapIpv4ToRnti(ueAddr, rnti);
            }
        }

        // Configure UE default route via its EmtcUeNetDevice toward eNB gateway.
        Ptr<Ipv4> ueIpv4 = ueDevs.Get(i)->GetNode()->GetObject<Ipv4>();
        int32_t ifIdx = ueIpv4->GetInterfaceForDevice(ueDevs.Get(i));
        Ptr<Ipv4StaticRouting> ueRouting = staticRouting.GetStaticRouting(ueIpv4);
        ueRouting->SetDefaultRoute(m_enbGatewayAddr, static_cast<uint32_t>(ifIdx));
    }

    // Connect eNB to Remote Host over Point-to-Point backhaul link if provided.
    if (remoteHost)
    {
        PointToPointHelper p2p;
        p2p.SetDeviceAttribute("DataRate", StringValue(m_backhaulDataRate));
        p2p.SetChannelAttribute("Delay", StringValue(m_backhaulDelay));

        NetDeviceContainer bhDevs = p2p.Install(enbNode, remoteHost);
        Ipv4AddressHelper bhIpHelper;
        bhIpHelper.SetBase(m_backhaulSubnetBase.c_str(), m_backhaulSubnetMask.c_str());
        Ipv4InterfaceContainer bhIfs = bhIpHelper.Assign(bhDevs);

        Ipv4Address enbBhAddr = bhIfs.GetAddress(0);
        m_remoteHostAddr = bhIfs.GetAddress(1);

        // Remote Host route to UE subnet (7.0.0.0/24) via eNB backhaul interface.
        Ptr<Ipv4> rhIpv4 = remoteHost->GetObject<Ipv4>();
        int32_t rhIfIdx = rhIpv4->GetInterfaceForDevice(bhDevs.Get(1));
        Ptr<Ipv4StaticRouting> rhRouting = staticRouting.GetStaticRouting(rhIpv4);
        rhRouting->AddNetworkRouteTo(Ipv4Address(m_ueSubnetBase.c_str()),
                                     Ipv4Mask(m_ueSubnetMask.c_str()),
                                     enbBhAddr,
                                     static_cast<uint32_t>(rhIfIdx));
    }

    return ueIfs;
}

Ipv4Address
EmtcCoreGateway::GetRemoteHostAddress() const
{
    return m_remoteHostAddr;
}

Ipv4Address
EmtcCoreGateway::GetEnbGatewayAddress() const
{
    return m_enbGatewayAddr;
}

} // namespace ns3
