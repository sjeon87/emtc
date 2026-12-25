/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * @file
 * @ingroup emtc
 *
 * Comparative benchmark across four eMTC operating regimes:
 * 1. Terrestrial CE Mode A (normal coverage)
 * 2. Terrestrial CE Mode B (deep indoor coverage with +25 dB extra penetration loss)
 * 3. Rel-17 LEO-600 NTN Transparent (8 HARQ processes, GNSS pre-compensation)
 * 4. Rel-17 GEO NTN Transparent (CE Mode B, 2 HARQ processes with HARQ feedback disabled)
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/emtc-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"

#include <iomanip>
#include <iostream>
#include <string>

using namespace ns3;

namespace
{

struct ScenarioSummary
{
    std::string name;
    uint32_t ulRxPackets{0};
    uint32_t dlRxPackets{0};
    double dlBler{0.0};
    double ulBler{0.0};
    double dlMeanReps{0.0};
    double ulMeanReps{0.0};
    uint64_t harqStalls{0};
    double rttMs{0.0};
};

ScenarioSummary
RunCase(const std::string& name,
        bool isNtn,
        EmtcNtnOrbitType orbit,
        EmtcCeMode ceMode,
        double extraLossDb,
        uint8_t numHarq,
        bool harqFb)
{
    NodeContainer enbNodes;
    enbNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(1);
    Ptr<Node> remoteHost = CreateObject<Node>();

    Ptr<EmtcHelper> emtcHelper = CreateObject<EmtcHelper>();
    double rttMs = 0.0;

    if (!isNtn)
    {
        MobilityHelper mob;
        Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
        pos->Add(Vector(0.0, 0.0, 25.0));
        pos->Add(Vector(800.0, 0.0, 1.5));
        mob.SetPositionAllocator(pos);
        mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        mob.Install(enbNodes);
        mob.Install(ueNodes);

        emtcHelper->SetCarrierConfiguration(1.8e9, 1.71e9, 25);
        emtcHelper->SetHarqConfiguration(numHarq, 3, harqFb);
        emtcHelper->SetExtraChannelLossDb(extraLossDb);
    }
    else
    {
        if (orbit == EmtcNtnOrbitType::GEO)
        {
            EmtcNtnHelper::InstallGeoSatelliteMobility(enbNodes.Get(0), 0.0, 0.0, 35786.0);
        }
        else
        {
            EmtcNtnHelper::InstallLeoSatelliteMobility(enbNodes.Get(0), 600.0, 53.0, 0.0, 0.0, true);
        }
        EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 1000.0);

        Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
        Ptr<EmtcNtnModel> ntn = ntnHelper->ConfigureNtnSystem(emtcHelper,
                                                              EmtcNtnScenario::NTN_RURAL,
                                                              orbit,
                                                              EmtcNtnPayloadType::TRANSPARENT,
                                                              2.0e9,
                                                              1.98e9,
                                                              25,
                                                              false);
        emtcHelper->SetHarqConfiguration(numHarq, 3, harqFb);
        rttMs = ntn->ComputeLinkState(enbNodes.Get(0)->GetObject<MobilityModel>(),
                                      ueNodes.Get(0)->GetObject<MobilityModel>(),
                                      2.0e9)
                    .totalRtt.GetSeconds() *
                1000.0;
    }

    emtcHelper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);
    NetDeviceContainer enbDevs = emtcHelper->InstallEnbDevice(enbNodes);
    NetDeviceContainer ueDevs = emtcHelper->InstallUeDevice(ueNodes);
    emtcHelper->AssignStreams(enbDevs, 500);
    emtcHelper->AssignStreams(ueDevs, 600);

    Ptr<EmtcEnbNetDevice> enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevs.Get(0));
    emtcHelper->Attach(ueDevs, enbDev, ceMode, EmtcCeLevel::CE_LEVEL_0);

    Ptr<EmtcCoreGateway> core = CreateObject<EmtcCoreGateway>();
    Ipv4InterfaceContainer ueIfs = core->SetupIpConnectivity(enbDev, ueDevs, remoteHost);

    UdpServerHelper ulSrvH(9000);
    ApplicationContainer ulSrvApp = ulSrvH.Install(remoteHost);
    ulSrvApp.Start(Seconds(0.0));
    ulSrvApp.Stop(Seconds(4.0));

    UdpClientHelper ulCliH(core->GetRemoteHostAddress(), 9000);
    ulCliH.SetAttribute("MaxPackets", UintegerValue(10));
    ulCliH.SetAttribute("Interval", TimeValue(MilliSeconds(200)));
    ulCliH.SetAttribute("PacketSize", UintegerValue(50));
    ApplicationContainer ulCliApp = ulCliH.Install(ueNodes.Get(0));
    ulCliApp.Start(MilliSeconds(200));
    ulCliApp.Stop(Seconds(3.0));

    UdpServerHelper dlSrvH(9001);
    ApplicationContainer dlSrvApp = dlSrvH.Install(ueNodes.Get(0));
    dlSrvApp.Start(Seconds(0.0));
    dlSrvApp.Stop(Seconds(4.0));

    UdpClientHelper dlCliH(ueIfs.GetAddress(0), 9001);
    dlCliH.SetAttribute("MaxPackets", UintegerValue(10));
    dlCliH.SetAttribute("Interval", TimeValue(MilliSeconds(200)));
    dlCliH.SetAttribute("PacketSize", UintegerValue(50));
    ApplicationContainer dlCliApp = dlCliH.Install(remoteHost);
    dlCliApp.Start(MilliSeconds(250));
    dlCliApp.Stop(Seconds(3.0));

    Ptr<EmtcStatsCalculator> stats = CreateObject<EmtcStatsCalculator>();
    stats->ConnectTraces(enbDev, ueDevs);

    Simulator::Stop(Seconds(4.0));
    Simulator::Run();

    EmtcSimulationKpis k = stats->GetKpis();
    Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
    EmtcHarqStats dlH = enbDev->GetMac()->GetUeDlHarqStats(ueDev->GetRrc()->GetRnti());

    ScenarioSummary s;
    s.name = name;
    s.ulRxPackets = DynamicCast<UdpServer>(ulSrvApp.Get(0))->GetReceived();
    s.dlRxPackets = DynamicCast<UdpServer>(dlSrvApp.Get(0))->GetReceived();
    s.dlBler = k.dlBler * 100.0;
    s.ulBler = k.ulBler * 100.0;
    s.dlMeanReps = k.dlMeanRepetitions;
    s.ulMeanReps = k.ulMeanRepetitions;
    s.harqStalls = dlH.stallSubframes;
    s.rttMs = rttMs;

    Simulator::Destroy();
    return s;
}

} // namespace

int
main(int argc, char* argv[])
{
    CommandLine cmd(__FILE__);
    cmd.Parse(argc, argv);

    std::vector<ScenarioSummary> rows;
    rows.push_back(RunCase("TN CE-Mode-A (Normal)", false, EmtcNtnOrbitType::TERRESTRIAL, EmtcCeMode::CE_MODE_A, 0.0, 8, true));
    rows.push_back(RunCase("TN CE-Mode-B (+25dB O2I)", false, EmtcNtnOrbitType::TERRESTRIAL, EmtcCeMode::CE_MODE_B, 25.0, 2, true));
    rows.push_back(RunCase("NTN LEO-600 (8-HARQ FB)", true, EmtcNtnOrbitType::LEO_600, EmtcCeMode::CE_MODE_A, 0.0, 8, true));
    rows.push_back(RunCase("NTN GEO (2-HARQ NoFB)", true, EmtcNtnOrbitType::GEO, EmtcCeMode::CE_MODE_B, 0.0, 2, false));

    std::cout << "\n=== (e)MTC TN vs NTN Comparison Summary ===\n";
    std::cout << std::left << std::setw(28) << "Scenario" << std::right << std::setw(8) << "RTT(ms)"
              << std::setw(8) << "DL Rx" << std::setw(8) << "UL Rx" << std::setw(10) << "DL Reps"
              << std::setw(10) << "UL Reps" << std::setw(10) << "DL BLER%" << std::setw(10)
              << "Stalls\n";
    std::cout << std::string(92, '-') << "\n";

    for (const auto& r : rows)
    {
        std::cout << std::left << std::setw(28) << r.name << std::right << std::fixed
                  << std::setprecision(1) << std::setw(8) << r.rttMs << std::setw(8)
                  << r.dlRxPackets << std::setw(8) << r.ulRxPackets << std::setw(10) << r.dlMeanReps
                  << std::setw(10) << r.ulMeanReps << std::setw(10) << r.dlBler << std::setw(10)
                  << r.harqStalls << "\n";
    }
    return 0;
}
