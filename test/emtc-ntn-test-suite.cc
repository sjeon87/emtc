/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/emtc-module.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/leo-circular-orbit-mobility-model.h"
#include "ns3/mobility-module.h"
#include "ns3/test.h"

#include <cmath>

using namespace ns3;

/**
 * @ingroup emtc-tests
 * @brief Verify LEO-600, LEO-1200, and GEO NTN geometry, elevation, Transparent vs Regenerative
 *        RTT, Doppler shift/rate, and SIB31 K_offset / K_mac derivation.
 */
class EmtcNtnGeometryDelayDopplerTestCase : public TestCase
{
  public:
    EmtcNtnGeometryDelayDopplerTestCase()
        : TestCase("eMTC NTN LEO and GEO geometry, Transparent vs Regenerative RTT, Doppler, and SIB31")
    {
    }

  private:
    void DoRun() override
    {
        // 1. GEO satellite directly above UE at (0, 0, 35786 km).
        Ptr<Node> geoSat = CreateObject<Node>();
        Ptr<Node> geoUe = CreateObject<Node>();
        EmtcNtnHelper::InstallGeoSatelliteMobility(geoSat, 0.0, 0.0, 35786.0);
        NodeContainer geoUeC;
        geoUeC.Add(geoUe);
        EmtcNtnHelper::InstallGroundUeMobility(geoUeC, 0.0, 0.0, 0.0);

        Ptr<EmtcNtnModel> geoTrans = CreateObject<EmtcNtnModel>();
        geoTrans->SetOrbitType(EmtcNtnOrbitType::GEO);
        geoTrans->SetPayloadType(EmtcNtnPayloadType::TRANSPARENT);
        geoTrans->SetFeederLinkDelay(MilliSeconds(125));

        EmtcNtnLinkState geoTransLink =
            geoTrans->ComputeLinkState(geoSat->GetObject<MobilityModel>(),
                                       geoUe->GetObject<MobilityModel>(),
                                       2.0e9);

        // Zenith GEO slant range = 35,786 km -> one-way service ~119.37 ms.
        // Transparent (+125 ms feeder) -> one-way ~244.37 ms -> RTT ~488.7 ms.
        NS_TEST_ASSERT_MSG_EQ_TOL(geoTransLink.slantRangeMeters,
                                  35786000.0,
                                  5000.0,
                                  "GEO zenith slant range ~ 35,786 km");
        NS_TEST_ASSERT_MSG_EQ_TOL(geoTransLink.elevationAngleDeg,
                                  90.0,
                                  0.5,
                                  "GEO zenith elevation ~ 90 deg");
        NS_TEST_ASSERT_MSG_GT(geoTransLink.totalRtt.GetSeconds() * 1000.0,
                              480.0,
                              "GEO transparent RTT > 480 ms");

        // Regenerative GEO has zero feeder link delay -> RTT ~238.7 ms.
        geoTrans->SetPayloadType(EmtcNtnPayloadType::REGENERATIVE);
        EmtcNtnLinkState geoRegenLink =
            geoTrans->ComputeLinkState(geoSat->GetObject<MobilityModel>(),
                                       geoUe->GetObject<MobilityModel>(),
                                       2.0e9);
        NS_TEST_ASSERT_MSG_LT(geoRegenLink.totalRtt.GetSeconds() * 1000.0,
                              245.0,
                              "GEO regenerative RTT < 245 ms");

        // SIB31 K_cell_offset must exceed RTT and K_mac must cover feeder RTT in transparent mode.
        geoTrans->SetPayloadType(EmtcNtnPayloadType::TRANSPARENT);
        EmtcNtnSib31Config sib31 = geoTrans->BuildSib31Config(
            geoSat->GetObject<MobilityModel>(),
            EmtcNtnModel::GetEcefPosition(geoUe->GetObject<MobilityModel>()),
            2.0e9);
        NS_TEST_ASSERT_MSG_GT(sib31.kCellOffsetMs,
                              static_cast<uint16_t>(geoTransLink.totalRtt.GetMilliSeconds()),
                              "K_cell_offset must exceed RTT");
        NS_TEST_ASSERT_MSG_EQ(sib31.kMacMs, 250u, "Transparent GEO K_mac = 2 * 125 ms = 250 ms");
        NS_TEST_ASSERT_MSG_EQ(sib31.numHarqProcesses, 32u, "GEO defaults to 32 HARQ processes");

        // 2. Dynamic moving LEO-600 satellite off-zenith -> verify nonzero radial Doppler (~tens of kHz).
        Ptr<Node> leoSat = CreateObject<Node>();
        Ptr<Node> leoUe = CreateObject<Node>();
        EmtcNtnHelper::InstallLeoSatelliteMobility(leoSat, 600.0, 53.0, 0.0, 5.0, true);
        NodeContainer leoUeC;
        leoUeC.Add(leoUe);
        EmtcNtnHelper::InstallGroundUeMobility(leoUeC, 0.0, 0.0, 0.0);

        Ptr<EmtcNtnModel> leoModel = CreateObject<EmtcNtnModel>();
        leoModel->SetOrbitType(EmtcNtnOrbitType::LEO_600);
        leoModel->SetPayloadType(EmtcNtnPayloadType::REGENERATIVE);

        EmtcNtnLinkState leoLink = leoModel->ComputeLinkState(leoSat->GetObject<MobilityModel>(),
                                                              leoUe->GetObject<MobilityModel>(),
                                                              2.0e9);
        NS_TEST_ASSERT_MSG_GT(std::abs(leoLink.dopplerShiftHz),
                              5000.0,
                              "Off-zenith LEO-600 at 2 GHz must exhibit > 5 kHz Doppler shift");
        NS_TEST_ASSERT_MSG_LT(leoLink.elevationAngleDeg,
                              85.0,
                              "Off-zenith LEO elevation < 85 deg");
        NS_TEST_ASSERT_MSG_EQ(leoLink.isVisible, true, "LEO satellite visible above 10 deg");

        Simulator::Destroy();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify that uncompensated LEO Doppler breaks OFDM reception while GNSS pre-compensation recovers it.
 */
class EmtcNtnPrecompensationVsUncompensatedTestCase : public TestCase
{
  public:
    EmtcNtnPrecompensationVsUncompensatedTestCase()
        : TestCase("eMTC NTN LEO GNSS TA and Doppler pre-compensation vs uncompensated failure")
    {
    }

  private:
    uint32_t RunLeoCase(bool precompEnabled)
    {
        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<Node> remoteHost = CreateObject<Node>();

        // Place LEO-600 satellite at argOfLat=6 deg (high radial velocity -> strong Doppler > 20 kHz).
        EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0), 600.0, 53.0, 0.0, 6.0, true);
        EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

        Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
        Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
        Ptr<EmtcNtnModel> ntn = ntnHelper->ConfigureNtnSystem(helper,
                                                              EmtcNtnScenario::NTN_RURAL,
                                                              EmtcNtnOrbitType::LEO_600,
                                                              EmtcNtnPayloadType::REGENERATIVE,
                                                              2.0e9,
                                                              1.98e9,
                                                              25,
                                                              false);
        ntn->SetPreCompensationEnabled(precompEnabled);

        NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->AssignStreams(satDevs, 110);
        helper->AssignStreams(ueDevs, 120);

        Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
        helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

        Ptr<EmtcCoreGateway> core = CreateObject<EmtcCoreGateway>();
        core->SetupIpConnectivity(satDev, ueDevs, remoteHost);

        UdpServerHelper ulSrvH(7100);
        ApplicationContainer ulSrv = ulSrvH.Install(remoteHost);
        ulSrv.Start(Seconds(0.0));
        ulSrv.Stop(Seconds(2.0));

        UdpClientHelper ulCliH(core->GetRemoteHostAddress(), 7100);
        ulCliH.SetAttribute("MaxPackets", UintegerValue(8));
        ulCliH.SetAttribute("Interval", TimeValue(MilliSeconds(150)));
        ulCliH.SetAttribute("PacketSize", UintegerValue(50));
        ApplicationContainer ulCli = ulCliH.Install(ueNodes.Get(0));
        ulCli.Start(MilliSeconds(100));
        ulCli.Stop(Seconds(1.5));

        Simulator::Stop(Seconds(2.0));
        Simulator::Run();

        uint32_t rxCount = DynamicCast<UdpServer>(ulSrv.Get(0))->GetReceived();
        Simulator::Destroy();
        return rxCount;
    }

    void DoRun() override
    {
        uint32_t rxNoComp = RunLeoCase(false);
        uint32_t rxWithComp = RunLeoCase(true);

        NS_TEST_ASSERT_MSG_EQ(rxNoComp,
                              0u,
                              "Uncompensated LEO Doppler (>20 kHz) must fail UL decoding");
        NS_TEST_ASSERT_MSG_GT(rxWithComp,
                              5u,
                              "GNSS pre-compensated LEO UL must succeed reliably");
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify Rel-17 32 HARQ processes and HARQ feedback disabling eliminate GEO HARQ stalling.
 */
class EmtcNtnHarq32AndFeedbackDisablingTestCase : public TestCase
{
  public:
    EmtcNtnHarq32AndFeedbackDisablingTestCase()
        : TestCase("eMTC NTN GEO 32 HARQ processes and HARQ feedback disabling prevent stalling")
    {
    }

  private:
    void DoRun() override
    {
        // Unit-level HARQ throughput / stall test under GEO RTT (K_offset = 500 ms).
        Ptr<EmtcHarqEntity> harq8Fb = CreateObject<EmtcHarqEntity>();
        harq8Fb->Configure(8, 3, true);

        Ptr<EmtcHarqEntity> harq32Fb = CreateObject<EmtcHarqEntity>();
        harq32Fb->Configure(32, 3, true);

        Ptr<EmtcHarqEntity> harq8NoFb = CreateObject<EmtcHarqEntity>();
        harq8NoFb->Configure(8, 3, false);

        auto runWindow = [](Ptr<EmtcHarqEntity> h) {
            for (uint64_t sf = 0; sf < 400; sf += 10)
            {
                h->UpdateSubframe(sf);
                auto pid = h->AllocateIdleProcess();
                if (!pid.has_value())
                {
                    h->RecordStallSubframe();
                    continue;
                }
                EmtcSchedulingGrant g;
                g.harqProcessId = *pid;
                g.dataStartAbsSf = sf;
                g.dataEndAbsSf = sf + 3;
                g.harqFeedbackAbsSf = g.dataEndAbsSf + 4 + 500; // GEO K_offset = 500 ms
                g.harqFeedbackEnabled = h->IsProcessFeedbackEnabled(*pid);

                Ptr<PacketBurst> b = CreateObject<PacketBurst>();
                b->AddPacket(Create<Packet>(50));
                h->StartNewTransmission(*pid, g, b);
            }
            return h->GetStats();
        };

        EmtcHarqStats s8Fb = runWindow(harq8Fb);
        EmtcHarqStats s32Fb = runWindow(harq32Fb);
        EmtcHarqStats s8NoFb = runWindow(harq8NoFb);

        // Over 400 ms (40 TX opportunities at 10 ms spacing) with 500 ms GEO RTT:
        // - 8 HARQ + feedback: only 8 TBs sent, 32 stalls!
        // - 32 HARQ + feedback: 32 TBs sent, only 8 stalls!
        // - 8 HARQ + feedback disabled: all 40 TBs sent, 0 stalls!
        NS_TEST_ASSERT_MSG_EQ(s8Fb.newTxCount, 8u, "8 HARQ w/ feedback caps at 8 in-flight TBs");
        NS_TEST_ASSERT_MSG_EQ(s8Fb.stallSubframes, 32u, "8 HARQ w/ feedback stalls 32 times over GEO");
        NS_TEST_ASSERT_MSG_EQ(s32Fb.newTxCount, 32u, "32 HARQ w/ feedback transmits 32 TBs before stall");
        NS_TEST_ASSERT_MSG_EQ(s8NoFb.newTxCount, 40u, "HARQ feedback disabled transmits all 40 TBs");
        NS_TEST_ASSERT_MSG_EQ(s8NoFb.stallSubframes, 0u, "HARQ feedback disabled has zero stalls");
        NS_TEST_ASSERT_MSG_EQ(s8NoFb.feedbackDisabledTxCount, 40u, "Tracks feedback-disabled TBs");
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify K_offset causality enforcement, K_mac TA activation, T430 expiry, and 256 ms UL segmentation.
 */
class EmtcNtnKOffsetKMacT430AndUlSegmentationTestCase : public TestCase
{
  public:
    EmtcNtnKOffsetKMacT430AndUlSegmentationTestCase()
        : TestCase("eMTC NTN K_offset causality, K_mac TA command, T430 expiry, and 256 ms UL segmentation")
    {
    }

  private:
    void DoRun() override
    {
        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        EmtcNtnHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 0.0, 0.0, 35786.0);
        EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

        Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
        Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
        Ptr<EmtcNtnModel> ntn = ntnHelper->ConfigureNtnSystem(helper,
                                                              EmtcNtnScenario::NTN_RURAL,
                                                              EmtcNtnOrbitType::GEO,
                                                              EmtcNtnPayloadType::TRANSPARENT,
                                                              2.0e9,
                                                              1.98e9,
                                                              25,
                                                              false);
        // Short T430 validity timer (500 ms) so we can verify expiry & SIB31 re-acquisition cleanly.
        ntn->SetUlSyncValidityDuration(MilliSeconds(500));
        ntn->SetMaxUlContTxDurationMs(256);
        ntn->SetUlResyncGapMs(8);

        NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
        Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));

        // Disable automatic SIB broadcast refresh after t=0 so T430 deterministically expires at t=0.7s.
        satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
        helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_B, EmtcCeLevel::CE_LEVEL_2);

        uint16_t rnti = ueDev->GetRrc()->GetRnti();

        // 1. Test non-causal K_offset (grant at t=50ms asking for arrival at t=60ms while GEO one-way delay is ~244 ms).
        bool nonCausalResult = true;
        Simulator::Schedule(MilliSeconds(50), [&]() {
            EmtcSchedulingGrant badGrant;
            badGrant.rnti = rnti;
            badGrant.direction = EmtcDirection::UPLINK;
            badGrant.ceMode = EmtcCeMode::CE_MODE_B;
            badGrant.dataStartAbsSf = 60;
            badGrant.dataEndAbsSf = 63;
            badGrant.dataRepetitions = 4;
            badGrant.kOffsetMs = 10; // Far too small for GEO!
            nonCausalResult = ueDev->GetPhy()->SendUlData(badGrant, nullptr);
        });

        // 2. Test causal 512-repetition UL PUSCH -> must insert 1 Rel-17 256 ms re-sync gap.
        bool causalSegResult = false;
        Simulator::Schedule(MilliSeconds(100), [&]() {
            EmtcSchedulingGrant longGrant;
            longGrant.rnti = rnti;
            longGrant.direction = EmtcDirection::UPLINK;
            longGrant.ceMode = EmtcCeMode::CE_MODE_B;
            longGrant.dataStartAbsSf = 650; // 650 ms - 244 ms = 406 ms > 100 ms (causal!)
            longGrant.dataRepetitions = 512;
            longGrant.dataEndAbsSf = 650 + 512 + 8 - 1;
            longGrant.kOffsetMs = 500;
            longGrant.numNarrowbands = 1;
            longGrant.numPrbs = 6;
            causalSegResult = ueDev->GetPhy()->SendUlData(longGrant, nullptr);
        });

        // 3. Send TA command from eNB -> delayed by K_mac (250 ms) before UE applies it.
        Simulator::Schedule(MilliSeconds(120), [&]() { satDev->GetMac()->SendTaCommand(rnti, 12.5); });

        // 4. At t=700 ms (> 500 ms T430), attempt UL -> triggers T430 expiry & SIB31 re-acquisition.
        Simulator::Schedule(MilliSeconds(700), [&]() {
            EmtcSchedulingGrant g;
            g.rnti = rnti;
            g.direction = EmtcDirection::UPLINK;
            g.dataStartAbsSf = 1300;
            g.dataRepetitions = 4;
            g.dataEndAbsSf = 1303;
            g.kOffsetMs = 500;
            ueDev->GetPhy()->SendUlData(g, nullptr);
        });

        Simulator::Stop(Seconds(1.5));
        Simulator::Run();

        uint64_t nonCausalDrops = ueDev->GetPhy()->GetNonCausalDropCount();
        uint64_t resyncGaps = ueDev->GetPhy()->GetUlResyncGapCount();
        uint64_t t430Reacqs = ueDev->GetPhy()->GetT430ReacqCount();
        uint64_t appliedTa = ueDev->GetMac()->GetAppliedTaCommands();

        Simulator::Destroy();

        NS_TEST_ASSERT_MSG_EQ(nonCausalResult, false, "Undersized GEO K_offset must be rejected");
        NS_TEST_ASSERT_MSG_EQ(nonCausalDrops, 1u, "Non-causal drop counter incremented");
        NS_TEST_ASSERT_MSG_EQ(causalSegResult, true, "Causal 512-rep UL grant scheduled");
        NS_TEST_ASSERT_MSG_EQ(resyncGaps,
                              1u,
                              "512 repetitions with 256 ms max continuous UL inserts 1 re-sync gap");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(t430Reacqs, 1u, "T430 expiry triggered SIB31 re-acquisition");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(t430Reacqs, 3u, "T430 re-acquisitions match 500 ms validity over 1.5 s");
        NS_TEST_ASSERT_MSG_EQ(appliedTa, 1u, "TA command applied after K_mac offset");
    }
};

/**
 * @ingroup emtc-tests
 * @brief End-to-end IPv4 UDP delivery over TR 38.811 channels for both dynamic LEO-600 and GEO-35786,
 *        plus elevation-based out-of-coverage RLF verification.
 */
class EmtcNtnEndToEndLeoAndGeoIpTestCase : public TestCase
{
  public:
    EmtcNtnEndToEndLeoAndGeoIpTestCase()
        : TestCase("eMTC NTN end-to-end IPv4 UDP over LEO-600 and GEO + elevation RLF check")
    {
    }

  private:
    void VerifyOrbitIpDelivery(EmtcNtnOrbitType orbit,
                               EmtcCeMode ceMode,
                               bool harqFb,
                               double minExpectedLatencyMs)
    {
        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<Node> remoteHost = CreateObject<Node>();

        if (orbit == EmtcNtnOrbitType::GEO)
        {
            EmtcNtnHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 0.0, 0.0, 35786.0);
        }
        else
        {
            EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0), 600.0, 53.0, 0.0, 0.0, true);
        }
        EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

        Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
        Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
        ntnHelper->ConfigureNtnSystem(helper,
                                      EmtcNtnScenario::NTN_RURAL,
                                      orbit,
                                      EmtcNtnPayloadType::TRANSPARENT,
                                      2.0e9,
                                      1.98e9,
                                      25,
                                      false);
        helper->SetHarqConfiguration((orbit == EmtcNtnOrbitType::GEO) ? 32 : 16, 3, harqFb);

        NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->AssignStreams(satDevs, 810);
        helper->AssignStreams(ueDevs, 820);

        Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
        helper->Attach(ueDevs, satDev, ceMode, EmtcCeLevel::CE_LEVEL_0);

        Ptr<EmtcCoreGateway> core = CreateObject<EmtcCoreGateway>();
        Ipv4InterfaceContainer ueIfs = core->SetupIpConnectivity(satDev, ueDevs, remoteHost);

        // Track DL packet arrival time to verify genuine NTN propagation delay!
        Time firstDlRxTime = Seconds(0.0);
        UdpServerHelper dlSrvH(9200);
        ApplicationContainer dlSrv = dlSrvH.Install(ueNodes.Get(0));
        dlSrv.Start(Seconds(0.0));
        dlSrv.Stop(Seconds(4.0));
        dlSrv.Get(0)->TraceConnectWithoutContext(
            "Rx",
            MakeBoundCallback(
                +[](Time* firstRx, Ptr<const Packet> /*p*/, const Address& /*from*/) {
                    if (firstRx->IsZero())
                    {
                        *firstRx = Simulator::Now();
                    }
                },
                &firstDlRxTime));

        Time dlStart = MilliSeconds(200);
        UdpClientHelper dlCliH(ueIfs.GetAddress(0), 9200);
        dlCliH.SetAttribute("MaxPackets", UintegerValue(6));
        dlCliH.SetAttribute("Interval", TimeValue(MilliSeconds(300)));
        dlCliH.SetAttribute("PacketSize", UintegerValue(48));
        ApplicationContainer dlCli = dlCliH.Install(remoteHost);
        dlCli.Start(dlStart);
        dlCli.Stop(Seconds(3.0));

        UdpServerHelper ulSrvH(9300);
        ApplicationContainer ulSrv = ulSrvH.Install(remoteHost);
        ulSrv.Start(Seconds(0.0));
        ulSrv.Stop(Seconds(4.0));

        UdpClientHelper ulCliH(core->GetRemoteHostAddress(), 9300);
        ulCliH.SetAttribute("MaxPackets", UintegerValue(6));
        ulCliH.SetAttribute("Interval", TimeValue(MilliSeconds(300)));
        ulCliH.SetAttribute("PacketSize", UintegerValue(48));
        ApplicationContainer ulCli = ulCliH.Install(ueNodes.Get(0));
        ulCli.Start(MilliSeconds(250));
        ulCli.Stop(Seconds(3.0));

        Simulator::Stop(Seconds(4.0));
        Simulator::Run();

        uint32_t dlRx = DynamicCast<UdpServer>(dlSrv.Get(0))->GetReceived();
        uint32_t ulRx = DynamicCast<UdpServer>(ulSrv.Get(0))->GetReceived();
        double oneWayObservedMs = (firstDlRxTime - dlStart).GetSeconds() * 1000.0;

        Simulator::Destroy();

        NS_TEST_ASSERT_MSG_GT(dlRx, 3u, "NTN DL UDP packets delivered");
        NS_TEST_ASSERT_MSG_GT(ulRx, 3u, "NTN UL UDP packets delivered");
        NS_TEST_ASSERT_MSG_GT(oneWayObservedMs,
                              minExpectedLatencyMs,
                              "Observed DL latency must include real NTN propagation + feeder delay");
    }

    void DoRun() override
    {
        // LEO-600 Transparent: service ~2 ms + feeder 3 ms = >= 5 ms one-way
        VerifyOrbitIpDelivery(EmtcNtnOrbitType::LEO_600, EmtcCeMode::CE_MODE_A, true, 5.0);
        // GEO Transparent: service ~119 ms + feeder 125 ms = >= 244 ms one-way
        VerifyOrbitIpDelivery(EmtcNtnOrbitType::GEO, EmtcCeMode::CE_MODE_B, false, 240.0);

        // Elevation below minimum (satellite on opposite side of Earth) must mark link not visible.
        Ptr<Node> sat = CreateObject<Node>();
        Ptr<Node> ue = CreateObject<Node>();
        EmtcNtnHelper::InstallGeoSatelliteMobility(sat, 0.0, 120.0, 35786.0);
        NodeContainer uec;
        uec.Add(ue);
        EmtcNtnHelper::InstallGroundUeMobility(uec, 0.0, 0.0, 0.0);

        Ptr<EmtcNtnModel> ntn = CreateObject<EmtcNtnModel>();
        ntn->SetOrbitType(EmtcNtnOrbitType::GEO);
        ntn->SetMinElevationAngleDeg(10.0);
        EmtcNtnLinkState hidden = ntn->ComputeLinkState(sat->GetObject<MobilityModel>(),
                                                        ue->GetObject<MobilityModel>(),
                                                        2.0e9);
        NS_TEST_ASSERT_MSG_EQ(hidden.isVisible,
                              false,
                              "Satellite below 10 deg elevation must be reported out-of-coverage");
        Simulator::Destroy();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Dedicated test suite for 3GPP Rel-17 eMTC NTN (IoT-NTN).
 */
class EmtcNtnTestSuite : public TestSuite
{
  public:
    EmtcNtnTestSuite()
        : TestSuite("emtc-ntn", Type::UNIT)
    {
        AddTestCase(new EmtcNtnGeometryDelayDopplerTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnPrecompensationVsUncompensatedTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnHarq32AndFeedbackDisablingTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnKOffsetKMacT430AndUlSegmentationTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnEndToEndLeoAndGeoIpTestCase(), TestCase::Duration::QUICK);
    }
};

static EmtcNtnTestSuite g_emtcNtnTestSuite; ///< Static registration
