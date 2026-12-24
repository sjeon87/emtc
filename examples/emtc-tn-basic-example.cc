/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * @file
 * @ingroup emtc
 *
 * Terrestrial (TN) eMTC example demonstrating Cat-M1 / Cat-M2 UEs, HD-FDD / FD-FDD,
 * CE Mode A / B, 4-step RACH attachment, bidirectional IPv4 UDP traffic through
 * EmtcCoreGateway, and PSM/eDRX battery life estimation.
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/emtc-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"

#include <iomanip>
#include <iostream>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("EmtcTnBasicExample");

int
main(int argc, char* argv[])
{
    uint32_t numUes = 3;
    std::string category = "cat-m1";
    std::string scheduler = "rr";
    bool useRach = true;
    bool enablePsm = true;
    double simTimeSec = 5.0;
    double distanceMeters = 500.0;

    CommandLine cmd(__FILE__);
    cmd.AddValue("numUes", "Number of eMTC UEs", numUes);
    cmd.AddValue("category", "UE category (cat-m1 or cat-m2)", category);
    cmd.AddValue("scheduler", "Scheduler (rr, pf, ce-aware)", scheduler);
    cmd.AddValue("useRach", "Attach via 4-step RACH (true) or direct attach (false)", useRach);
    cmd.AddValue("enablePsm", "Enable PSM power saving on UE 0", enablePsm);
    cmd.AddValue("simTime", "Simulation duration in seconds", simTimeSec);
    cmd.AddValue("distance", "UE distance from eNB in meters", distanceMeters);
    cmd.Parse(argc, argv);

    NodeContainer enbNodes;
    enbNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(numUes);
    Ptr<Node> remoteHost = CreateObject<Node>();

    MobilityHelper mobility;
    Ptr<ListPositionAllocator> posAlloc = CreateObject<ListPositionAllocator>();
    posAlloc->Add(Vector(0.0, 0.0, 25.0)); // eNB height 25 m
    for (uint32_t i = 0; i < numUes; ++i)
    {
        double angle = 2.0 * 3.14159265358979323846 * static_cast<double>(i) /
                       static_cast<double>(std::max<uint32_t>(1, numUes));
        posAlloc->Add(Vector(distanceMeters * std::cos(angle),
                             distanceMeters * std::sin(angle),
                             1.5));
    }
    mobility.SetPositionAllocator(posAlloc);
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(enbNodes);
    mobility.Install(ueNodes);

    Ptr<EmtcHelper> emtcHelper = CreateObject<EmtcHelper>();
    emtcHelper->SetCarrierConfiguration(1.8e9, 1.71e9, 25); // 5 MHz -> 4 narrowbands
    if (scheduler == "pf")
    {
        emtcHelper->SetSchedulerType("ns3::EmtcPfScheduler");
    }
    else if (scheduler == "ce-aware")
    {
        emtcHelper->SetSchedulerType("ns3::EmtcCeAwareScheduler");
    }
    else
    {
        emtcHelper->SetSchedulerType("ns3::EmtcRrScheduler");
    }

    EmtcUeCategory ueCat =
        (category == "cat-m2") ? EmtcUeCategory::CAT_M2 : EmtcUeCategory::CAT_M1;
    EmtcDuplexMode duplex =
        (category == "cat-m2") ? EmtcDuplexMode::FD_FDD : EmtcDuplexMode::HD_FDD;
    emtcHelper->SetUeCapabilities(ueCat, duplex);

    NetDeviceContainer enbDevs = emtcHelper->InstallEnbDevice(enbNodes);
    NetDeviceContainer ueDevs = emtcHelper->InstallUeDevice(ueNodes);
    emtcHelper->AssignStreams(enbDevs, 100);
    emtcHelper->AssignStreams(ueDevs, 200);

    Ptr<EmtcEnbNetDevice> enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevs.Get(0));

    if (useRach)
    {
        emtcHelper->AttachViaRach(ueDevs, enbDev, MilliSeconds(100), MilliSeconds(20));
    }
    else
    {
        emtcHelper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
    }

    if (enablePsm && ueDevs.GetN() > 0)
    {
        EmtcHelper::EnablePsm(ueDevs.Get(0), Seconds(0.5), Seconds(10.0), Seconds(0.5));
    }

    Ptr<EmtcCoreGateway> core = CreateObject<EmtcCoreGateway>();
    Ipv4InterfaceContainer ueIfs = core->SetupIpConnectivity(enbDev, ueDevs, remoteHost);
    Ipv4Address remoteAddr = core->GetRemoteHostAddress();

    // Install UL and DL UDP applications.
    uint16_t ulBasePort = 5000;
    uint16_t dlBasePort = 6000;
    ApplicationContainer servers;
    ApplicationContainer clients;

    for (uint32_t i = 0; i < numUes; ++i)
    {
        // Uplink: UE -> Remote Host
        UdpServerHelper ulServer(ulBasePort + i);
        servers.Add(ulServer.Install(remoteHost));

        UdpClientHelper ulClient(remoteAddr, ulBasePort + i);
        ulClient.SetAttribute("MaxPackets", UintegerValue(15));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(150)));
        ulClient.SetAttribute("PacketSize", UintegerValue(80));
        ApplicationContainer c = ulClient.Install(ueNodes.Get(i));
        c.Start(MilliSeconds(500 + 30 * i));
        c.Stop(Seconds(simTimeSec - 1.5));
        clients.Add(c);

        // Downlink: Remote Host -> UE
        UdpServerHelper dlServer(dlBasePort + i);
        servers.Add(dlServer.Install(ueNodes.Get(i)));

        UdpClientHelper dlClient(ueIfs.GetAddress(i), dlBasePort + i);
        dlClient.SetAttribute("MaxPackets", UintegerValue(10));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(200)));
        dlClient.SetAttribute("PacketSize", UintegerValue(80));
        ApplicationContainer dc = dlClient.Install(remoteHost);
        dc.Start(MilliSeconds(600 + 30 * i));
        dc.Stop(Seconds(simTimeSec - 1.5));
        clients.Add(dc);
    }
    servers.Start(Seconds(0.0));
    servers.Stop(Seconds(simTimeSec));

    Ptr<EmtcStatsCalculator> stats = CreateObject<EmtcStatsCalculator>();
    stats->ConnectTraces(enbDev, ueDevs);

    Simulator::Stop(Seconds(simTimeSec));
    Simulator::Run();

    stats->PrintSummary(std::cout, "Terrestrial eMTC (" + category + ", sched=" + scheduler + ")");

    for (uint32_t i = 0; i < numUes; ++i)
    {
        Ptr<UdpServer> ulSrv = DynamicCast<UdpServer>(servers.Get(2 * i));
        Ptr<UdpServer> dlSrv = DynamicCast<UdpServer>(servers.Get(2 * i + 1));
        Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(i));
        EmtcEnergySummary e = ueDev->GetRrc()->GetPowerSavingModel()->GetEnergySummary();

        std::cout << "  UE " << i << " (RNTI=" << ueDev->GetRrc()->GetRnti()
                  << ", state=" << EmtcCommon::RrcStateToString(ueDev->GetRrc()->GetState())
                  << "): UL rx=" << ulSrv->GetReceived() << ", DL rx=" << dlSrv->GetReceived()
                  << ", avgPower=" << std::fixed << std::setprecision(2) << e.averagePowerMw
                  << " mW, estBattery=" << e.estimatedBatteryYears << " yrs\n";
    }

    Simulator::Destroy();
    return 0;
}
