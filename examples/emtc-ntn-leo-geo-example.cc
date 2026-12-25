/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * @file
 * @ingroup emtc
 *
 * 3GPP Rel-17 eMTC NTN (IoT-NTN) example over LEO (600/1200 km) or GEO (35,786 km)
 * satellites using ns-3's built-in 3GPP TR 38.811 propagation loss, LeoCircularOrbitMobilityModel,
 * GeocentricEcefMobilityModel, GNSS TA/Doppler pre-compensation, K_offset/K_mac timing,
 * and LTE eMTC HARQ processes (8/10 in CE Mode A, 2 in CE Mode B) with optional HARQ
 * feedback disabling.
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/emtc-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"

#include <iomanip>
#include <iostream>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("EmtcNtnLeoGeoExample");

int
main(int argc, char* argv[])
{
    std::string orbitStr = "leo600";
    std::string payloadStr = "transparent";
    std::string scenarioStr = "rural";
    uint32_t numUes = 2;
    uint32_t numHarq = 0; // 0 = auto (8 CE Mode A / 2 CE Mode B)
    bool harqFeedback = true;
    bool precomp = true;
    bool dynamicOrbit = true;
    double simTimeSec = 6.0;

    CommandLine cmd(__FILE__);
    cmd.AddValue("orbit", "Orbit type (leo600, leo1200, geo)", orbitStr);
    cmd.AddValue("payload", "Payload architecture (transparent, regenerative)", payloadStr);
    cmd.AddValue("scenario", "TR 38.811 scenario (rural, suburban, urban, dense-urban)", scenarioStr);
    cmd.AddValue("numUes", "Number of ground eMTC UEs", numUes);
    cmd.AddValue("numHarq", "HARQ process count (0=auto, 1..10)", numHarq);
    cmd.AddValue("harqFeedback", "Enable HARQ ACK/NACK feedback (false = Rel-17 disabled)", harqFeedback);
    cmd.AddValue("precomp", "Enable GNSS TA and Doppler pre-compensation", precomp);
    cmd.AddValue("dynamicOrbit", "Use moving LeoCircularOrbitMobilityModel for LEO", dynamicOrbit);
    cmd.AddValue("simTime", "Simulation time in seconds", simTimeSec);
    cmd.Parse(argc, argv);

    EmtcNtnOrbitType orbitType = EmtcNtnOrbitType::LEO_600;
    if (orbitStr == "leo1200")
    {
        orbitType = EmtcNtnOrbitType::LEO_1200;
    }
    else if (orbitStr == "geo")
    {
        orbitType = EmtcNtnOrbitType::GEO;
    }

    EmtcNtnPayloadType payloadType = (payloadStr == "regenerative")
                                         ? EmtcNtnPayloadType::REGENERATIVE
                                         : EmtcNtnPayloadType::TRANSPARENT;

    EmtcNtnScenario scenario = EmtcNtnScenario::NTN_RURAL;
    if (scenarioStr == "suburban")
    {
        scenario = EmtcNtnScenario::NTN_SUBURBAN;
    }
    else if (scenarioStr == "urban")
    {
        scenario = EmtcNtnScenario::NTN_URBAN;
    }
    else if (scenarioStr == "dense-urban")
    {
        scenario = EmtcNtnScenario::NTN_DENSE_URBAN;
    }

    NodeContainer satNodes;
    satNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(numUes);
    Ptr<Node> remoteHost = CreateObject<Node>();

    // Install ECEF satellite and ground UE mobility models.
    if (orbitType == EmtcNtnOrbitType::GEO)
    {
        EmtcNtnHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 0.0, 0.0, 35786.0);
    }
    else
    {
        double altKm = (orbitType == EmtcNtnOrbitType::LEO_1200) ? 1200.0 : 600.0;
        EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                   altKm,
                                                   53.0,
                                                   0.0,
                                                   0.0,
                                                   dynamicOrbit);
    }
    EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 15000.0);

    Ptr<EmtcHelper> emtcHelper = CreateObject<EmtcHelper>();
    Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
    Ptr<EmtcNtnModel> ntnModel = ntnHelper->ConfigureNtnSystem(emtcHelper,
                                                               scenario,
                                                               orbitType,
                                                               payloadType,
                                                               2.0e9,
                                                               1.98e9,
                                                               25,
                                                               false);
    ntnModel->SetPreCompensationEnabled(precomp);

    EmtcCeMode ceMode =
        (orbitType == EmtcNtnOrbitType::GEO) ? EmtcCeMode::CE_MODE_B : EmtcCeMode::CE_MODE_A;
    EmtcCeLevel ceLevel =
        (orbitType == EmtcNtnOrbitType::GEO) ? EmtcCeLevel::CE_LEVEL_2 : EmtcCeLevel::CE_LEVEL_0;

    if (numHarq > 0)
    {
        emtcHelper->SetHarqConfiguration(static_cast<uint8_t>(numHarq), 3, harqFeedback);
    }
    else
    {
        uint8_t autoHarq = (ceMode == EmtcCeMode::CE_MODE_B)
                               ? EMTC_CE_MODE_B_MAX_HARQ_PROCESSES
                               : EMTC_CE_MODE_A_FD_FDD_MAX_HARQ_PROCESSES;
        emtcHelper->SetHarqConfiguration(autoHarq, 3, harqFeedback);
    }

    emtcHelper->SetSchedulerType("ns3::EmtcCeAwareScheduler");
    emtcHelper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);

    NetDeviceContainer satDevs = emtcHelper->InstallEnbDevice(satNodes);
    NetDeviceContainer ueDevs = emtcHelper->InstallUeDevice(ueNodes);
    emtcHelper->AssignStreams(satDevs, 300);
    emtcHelper->AssignStreams(ueDevs, 400);

    Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));

    emtcHelper->Attach(ueDevs, satDev, ceMode, ceLevel);

    Ptr<EmtcCoreGateway> core = CreateObject<EmtcCoreGateway>();
    Ipv4InterfaceContainer ueIfs = core->SetupIpConnectivity(satDev, ueDevs, remoteHost);
    Ipv4Address remoteAddr = core->GetRemoteHostAddress();

    ApplicationContainer servers;
    ApplicationContainer clients;
    for (uint32_t i = 0; i < numUes; ++i)
    {
        UdpServerHelper ulSrv(7000 + i);
        servers.Add(ulSrv.Install(remoteHost));

        UdpClientHelper ulCli(remoteAddr, 7000 + i);
        ulCli.SetAttribute("MaxPackets", UintegerValue(12));
        ulCli.SetAttribute("Interval", TimeValue(MilliSeconds(250)));
        ulCli.SetAttribute("PacketSize", UintegerValue(64));
        ApplicationContainer c = ulCli.Install(ueNodes.Get(i));
        c.Start(MilliSeconds(200 + 40 * i));
        c.Stop(Seconds(simTimeSec - 1.0));
        clients.Add(c);

        UdpServerHelper dlSrv(8000 + i);
        servers.Add(dlSrv.Install(ueNodes.Get(i)));

        UdpClientHelper dlCli(ueIfs.GetAddress(i), 8000 + i);
        dlCli.SetAttribute("MaxPackets", UintegerValue(12));
        dlCli.SetAttribute("Interval", TimeValue(MilliSeconds(250)));
        dlCli.SetAttribute("PacketSize", UintegerValue(64));
        ApplicationContainer dc = dlCli.Install(remoteHost);
        dc.Start(MilliSeconds(300 + 40 * i));
        dc.Stop(Seconds(simTimeSec - 1.0));
        clients.Add(dc);
    }
    servers.Start(Seconds(0.0));
    servers.Stop(Seconds(simTimeSec));

    Ptr<EmtcStatsCalculator> stats = CreateObject<EmtcStatsCalculator>();
    stats->ConnectTraces(satDev, ueDevs);

    // Log initial NTN geometry snapshot before running.
    EmtcNtnLinkState initLink =
        ntnModel->ComputeLinkState(satNodes.Get(0)->GetObject<MobilityModel>(),
                                   ueNodes.Get(0)->GetObject<MobilityModel>(),
                                   2.0e9);
    const auto& sib31 = satDev->GetPhy()->GetSib31Config();

    std::cout << "=== eMTC NTN Configuration ===\n"
              << std::fixed << std::setprecision(2)
              << "  Orbit=" << orbitStr << ", Payload=" << payloadStr
              << ", Scenario=" << scenarioStr << ", PreComp=" << (precomp ? "ON" : "OFF")
              << ", HarqFeedback=" << (harqFeedback ? "ON" : "OFF") << "\n"
              << "  SlantRange=" << initLink.slantRangeMeters / 1000.0
              << " km, Elevation=" << initLink.elevationAngleDeg
              << " deg, RTT=" << initLink.totalRtt.GetSeconds() * 1000.0
              << " ms, Doppler=" << initLink.dopplerShiftHz / 1000.0 << " kHz\n"
              << "  SIB31: K_cell_offset=" << sib31.kCellOffsetMs
              << " ms, K_mac=" << sib31.kMacMs
              << " ms, T317=" << sib31.ulSyncValidityDuration.GetSeconds() << " s\n";

    Simulator::Stop(Seconds(simTimeSec));
    Simulator::Run();

    stats->PrintSummary(std::cout, "eMTC NTN Simulation Results");

    for (uint32_t i = 0; i < numUes; ++i)
    {
        Ptr<UdpServer> ulSrv = DynamicCast<UdpServer>(servers.Get(2 * i));
        Ptr<UdpServer> dlSrv = DynamicCast<UdpServer>(servers.Get(2 * i + 1));
        Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(i));
        uint16_t rnti = ueDev->GetRrc()->GetRnti();
        EmtcHarqStats dlH = satDev->GetMac()->GetUeDlHarqStats(rnti);
        EmtcNtnPrecompResult pc = ueDev->GetPhy()->GetLastPrecompResult();

        std::cout << "  UE " << i << " (RNTI=" << rnti << "): UL rx=" << ulSrv->GetReceived()
                  << "/12, DL rx=" << dlSrv->GetReceived()
                  << "/12, DL HARQ(new=" << dlH.newTxCount << ", retx=" << dlH.retxCount
                  << ", fbDisabled=" << dlH.feedbackDisabledTxCount
                  << ", stalls=" << dlH.stallSubframes
                  << "), residualCFO=" << pc.residualFreqOffsetHz
                  << " Hz, residualTA=" << pc.residualTimingErrorUs << " us\n";
    }

    Simulator::Destroy();
    return 0;
}
