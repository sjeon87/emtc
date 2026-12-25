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

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <vector>

using namespace ns3;

namespace
{

/**
 * @brief RAII guard ensuring Simulator::Destroy() executes on every scope exit.
 */
struct EmtcNtnSimDestroyGuard
{
    ~EmtcNtnSimDestroyGuard()
    {
        Simulator::Destroy();
    }
};

/**
 * @brief Configure TS 36.331 T318 timer attribute on UE PHY or UE RRC via FailSafe lookup.
 *
 * @param ueDev Target eMTC UE device.
 * @param duration T318 duration to configure.
 * @return True if T318 attribute exists and was accepted on EmtcUePhy or EmtcUeRrc.
 */
bool
ConfigureUeT318(Ptr<EmtcUeNetDevice> ueDev, Time duration)
{
    if (!ueDev)
    {
        return false;
    }
    if (ueDev->GetPhy() && ueDev->GetPhy()->SetAttributeFailSafe("T318", TimeValue(duration)))
    {
        return true;
    }
    if (ueDev->GetRrc() && ueDev->GetRrc()->SetAttributeFailSafe("T318", TimeValue(duration)))
    {
        return true;
    }
    return false;
}

} // namespace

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
        NS_TEST_ASSERT_MSG_EQ(sib31.ntnEnabled, true, "SIB31 must indicate NTN enabled");
        NS_TEST_ASSERT_MSG_GT(sib31.commonTaSec,
                              0.48,
                              "Transparent GEO common TA must reflect service + feeder RTT");
        NS_TEST_ASSERT_MSG_GT(sib31.ulSyncValidityDuration,
                              Seconds(0.0),
                              "SIB31 ul-SyncValidityDuration (T317) must be positive");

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
 * @brief Verify LTE eMTC HARQ process limits (8/10/2) and Rel-17 HARQ feedback disabling
 *        under GEO RTT stalling conditions (TS 36.213 / TR 36.763).
 */
class EmtcNtnHarqAndFeedbackDisablingTestCase : public TestCase
{
  public:
    EmtcNtnHarqAndFeedbackDisablingTestCase()
        : TestCase("eMTC NTN GEO LTE HARQ limits (8, 10, 2) and HARQ feedback disabling")
    {
    }

  private:
    void DoRun() override
    {
        // Unit-level HARQ throughput / stall test under GEO RTT (K_offset = 500 ms).
        Ptr<EmtcHarqEntity> harq8Fb = CreateObject<EmtcHarqEntity>();
        harq8Fb->Configure(8, 3, true);

        Ptr<EmtcHarqEntity> harq10Fb = CreateObject<EmtcHarqEntity>();
        harq10Fb->Configure(10, 3, true);

        Ptr<EmtcHarqEntity> harq2Fb = CreateObject<EmtcHarqEntity>();
        harq2Fb->Configure(2, 3, true);

        Ptr<EmtcHarqEntity> harqOverCapFb = CreateObject<EmtcHarqEntity>();
        harqOverCapFb->Configure(32, 3, true);

        Ptr<EmtcHarqEntity> harq8NoFb = CreateObject<EmtcHarqEntity>();
        harq8NoFb->Configure(8, 3, false);

        Ptr<EmtcHarqEntity> harq2NoFb = CreateObject<EmtcHarqEntity>();
        harq2NoFb->Configure(2, 3, false);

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
        EmtcHarqStats s10Fb = runWindow(harq10Fb);
        EmtcHarqStats s2Fb = runWindow(harq2Fb);
        EmtcHarqStats sOverCapFb = runWindow(harqOverCapFb);
        EmtcHarqStats s8NoFb = runWindow(harq8NoFb);
        EmtcHarqStats s2NoFb = runWindow(harq2NoFb);

        // Over 400 ms (40 TX opportunities at 10 ms spacing) with 500 ms GEO RTT:
        // - CE Mode A default (8 HARQ + feedback): 8 TBs sent, 32 stalls.
        // - CE Mode A HD-FDD max (10 HARQ + feedback): 10 TBs sent, 30 stalls.
        // - CE Mode B (2 HARQ + feedback): 2 TBs sent, 38 stalls.
        // - Over-cap request (32): clamped to LTE eMTC max 10 (NOT NR-NTN 32).
        // - Rel-17 HARQ feedback disabled (8 or 2 HARQ): all 40 TBs sent, 0 stalls.
        NS_TEST_EXPECT_MSG_EQ(s8Fb.newTxCount, 8u, "8 HARQ w/ feedback caps at 8 in-flight TBs");
        NS_TEST_EXPECT_MSG_EQ(s8Fb.stallSubframes,
                              32u,
                              "8 HARQ w/ feedback stalls 32 times over GEO");
        NS_TEST_EXPECT_MSG_EQ(s10Fb.newTxCount,
                              10u,
                              "10 HARQ (HD-FDD max) w/ feedback caps at 10 in-flight TBs");
        NS_TEST_EXPECT_MSG_EQ(s10Fb.stallSubframes,
                              30u,
                              "10 HARQ w/ feedback stalls 30 times over GEO");
        NS_TEST_EXPECT_MSG_EQ(s2Fb.newTxCount,
                              2u,
                              "CE Mode B 2 HARQ w/ feedback caps at 2 in-flight TBs");
        NS_TEST_EXPECT_MSG_EQ(s2Fb.stallSubframes,
                              38u,
                              "CE Mode B 2 HARQ w/ feedback stalls 38 times over GEO");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(harqOverCapFb->GetNumProcesses()),
                              10u,
                              "LTE eMTC HARQ entity must clamp 32-process request to max 10");
        NS_TEST_EXPECT_MSG_EQ(sOverCapFb.newTxCount,
                              10u,
                              "Clamped HARQ entity transmits at most 10 in-flight TBs");
        NS_TEST_EXPECT_MSG_EQ(s8NoFb.newTxCount,
                              40u,
                              "8 HARQ w/ feedback disabled transmits all 40 TBs");
        NS_TEST_EXPECT_MSG_EQ(s8NoFb.stallSubframes,
                              0u,
                              "8 HARQ w/ feedback disabled has zero stalls");
        NS_TEST_EXPECT_MSG_EQ(s8NoFb.feedbackDisabledTxCount,
                              40u,
                              "Tracks feedback-disabled TBs for 8-process entity");
        NS_TEST_EXPECT_MSG_EQ(s2NoFb.newTxCount,
                              40u,
                              "CE Mode B 2 HARQ w/ feedback disabled transmits all 40 TBs");
        NS_TEST_EXPECT_MSG_EQ(s2NoFb.stallSubframes,
                              0u,
                              "CE Mode B 2 HARQ w/ feedback disabled has zero stalls");
        NS_TEST_EXPECT_MSG_EQ(s2NoFb.feedbackDisabledTxCount,
                              40u,
                              "Tracks feedback-disabled TBs for 2-process entity");
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify K_offset causality enforcement, K_mac TA activation, T317 expiry with real OTA
 *        SIB31 re-acquisition, and 256 ms UL segmentation.
 */
class EmtcNtnKOffsetKMacT317AndUlSegmentationTestCase : public TestCase
{
  public:
    EmtcNtnKOffsetKMacT317AndUlSegmentationTestCase()
        : TestCase("eMTC NTN K_offset causality, K_mac TA, T317 OTA SIB31 reacq, and 256 ms UL seg")
    {
    }

  private:
    void DoRun() override
    {
        bool nonCausalResult = true;
        bool causalSegResult = false;
        bool syncedAt800Ms = true;
        bool ulAt800Ms = true;
        bool syncedAt920Ms = true;
        bool ulAt920Ms = true;
        bool syncedAt1300Ms = false;
        bool ulAt1300Ms = false;
        Time epochAt920Ms = Seconds(0.0);
        Time epochAt1300Ms = Seconds(0.0);
        uint64_t nonCausalDrops = 0;
        uint64_t resyncGaps = 0;
        uint64_t appliedTa = 0;

        {
            EmtcNtnSimDestroyGuard simGuard;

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
            // Short T317 validity timer (500 ms) so expiry & real OTA SIB31 reacq are tested.
            ntn->SetUlSyncValidityDuration(MilliSeconds(500));
            ntn->SetMaxUlContTxDurationMs(256);
            ntn->SetUlResyncGapMs(8);

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));

            // Keep T318 long enough for the delayed GEO OTA SIB31 broadcast at t=950 ms (~1194 ms RX).
            ConfigureUeT318(ueDev, Seconds(2.0));
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

            // Suppress automatic SIB broadcasts after t=0 so T317 expires cleanly before t=800 ms.
            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_B, EmtcCeLevel::CE_LEVEL_2);

            uint16_t rnti = ueDev->GetRrc()->GetRnti();

            // 1. Test non-causal K_offset (grant at t=50 ms asking for arrival at t=60 ms while
            //    GEO one-way delay is ~244 ms).
            Simulator::Schedule(MilliSeconds(50), [&]() {
                EmtcSchedulingGrant badGrant;
                badGrant.rnti = rnti;
                badGrant.direction = EmtcDirection::UPLINK;
                badGrant.ceMode = EmtcCeMode::CE_MODE_B;
                badGrant.dataStartAbsSf = 60;
                badGrant.dataEndAbsSf = 63;
                badGrant.dataRepetitions = 4;
                badGrant.kOffsetMs = 10; // Far too small for GEO
                nonCausalResult = ueDev->GetPhy()->SendUlData(badGrant, nullptr);
            });

            // 2. Test causal 512-rep UL PUSCH -> must insert 1 Rel-17 256 ms re-sync gap.
            Simulator::Schedule(MilliSeconds(100), [&]() {
                EmtcSchedulingGrant longGrant;
                longGrant.rnti = rnti;
                longGrant.direction = EmtcDirection::UPLINK;
                longGrant.ceMode = EmtcCeMode::CE_MODE_B;
                longGrant.dataStartAbsSf = 650; // 650 ms - 244 ms = 406 ms > 100 ms (causal)
                longGrant.dataRepetitions = 512;
                longGrant.dataEndAbsSf = 650 + 512 + 8 - 1;
                longGrant.kOffsetMs = 500;
                longGrant.numNarrowbands = 1;
                longGrant.numPrbs = 6;
                causalSegResult = ueDev->GetPhy()->SendUlData(longGrant, nullptr);
            });

            // 3. Send TA command from eNB -> delayed by K_mac (250 ms) before UE applies it.
            Simulator::Schedule(MilliSeconds(120),
                                [&]() { satDev->GetMac()->SendTaCommand(rnti, 12.5); });

            // 4. At t=800 ms (past T317=500 ms from both t=0 epoch and t=244 ms initial OTA RX),
            //    UL must be unsynchronized and rejected.
            Simulator::Schedule(MilliSeconds(800), [&]() {
                syncedAt800Ms = ueDev->GetPhy()->IsUlSynchronized();
                EmtcSchedulingGrant g;
                g.rnti = rnti;
                g.direction = EmtcDirection::UPLINK;
                g.dataStartAbsSf = 1400;
                g.dataRepetitions = 4;
                g.dataEndAbsSf = 1403;
                g.kOffsetMs = 500;
                ulAt800Ms = ueDev->GetPhy()->SendUlData(g, nullptr);
            });

            // 5. At t=920 ms (>80 ms after t=800 ms, still NO OTA SIB31): UE must remain
            //    unsynchronized (no fake 80 ms timer-only auto-reset).
            Simulator::Schedule(MilliSeconds(920), [&]() {
                syncedAt920Ms = ueDev->GetPhy()->IsUlSynchronized();
                epochAt920Ms = ueDev->GetPhy()->GetSib31Config().ephemerisEpoch;
                EmtcSchedulingGrant g;
                g.rnti = rnti;
                g.direction = EmtcDirection::UPLINK;
                g.dataStartAbsSf = 1500;
                g.dataRepetitions = 4;
                g.dataEndAbsSf = 1503;
                g.kOffsetMs = 500;
                ulAt920Ms = ueDev->GetPhy()->SendUlData(g, nullptr);
            });

            // 6. Broadcast real OTA SIB31 at t=950 ms (arrives at UE at ~1194 ms over GEO).
            Simulator::Schedule(MilliSeconds(950),
                                &EmtcEnbPhy::BroadcastSystemInfo,
                                satDev->GetPhy());

            // 7. At t=1300 ms (after real OTA SIB31 decode): UL sync must be restored.
            Simulator::Schedule(MilliSeconds(1300), [&]() {
                syncedAt1300Ms = ueDev->GetPhy()->IsUlSynchronized();
                epochAt1300Ms = ueDev->GetPhy()->GetSib31Config().ephemerisEpoch;
                EmtcSchedulingGrant g;
                g.rnti = rnti;
                g.direction = EmtcDirection::UPLINK;
                g.dataStartAbsSf = 1850;
                g.dataRepetitions = 4;
                g.dataEndAbsSf = 1853;
                g.kOffsetMs = 500;
                ulAt1300Ms = ueDev->GetPhy()->SendUlData(g, nullptr);
            });

            Simulator::Stop(Seconds(1.5));
            Simulator::Run();

            nonCausalDrops = ueDev->GetPhy()->GetNonCausalDropCount();
            resyncGaps = ueDev->GetPhy()->GetUlResyncGapCount();
            appliedTa = ueDev->GetMac()->GetAppliedTaCommands();
        }

        NS_TEST_EXPECT_MSG_EQ(nonCausalResult, false, "Undersized GEO K_offset must be rejected");
        NS_TEST_EXPECT_MSG_EQ(nonCausalDrops, 1u, "Non-causal drop counter incremented");
        NS_TEST_EXPECT_MSG_EQ(causalSegResult, true, "Causal 512-rep UL grant scheduled");
        NS_TEST_EXPECT_MSG_EQ(resyncGaps,
                              1u,
                              "512 repetitions with 256 ms max continuous UL inserts 1 re-sync gap");
        NS_TEST_EXPECT_MSG_EQ(appliedTa, 1u, "TA command applied after K_mac offset");
        NS_TEST_EXPECT_MSG_EQ(syncedAt800Ms, false, "T317 expiry must clear UL sync at t=800 ms");
        NS_TEST_EXPECT_MSG_EQ(ulAt800Ms, false, "UL TX must be rejected after T317 expiry");
        NS_TEST_EXPECT_MSG_EQ(syncedAt920Ms,
                              false,
                              "UE must not fake-reset UL sync after 80 ms without OTA SIB31");
        NS_TEST_EXPECT_MSG_EQ(ulAt920Ms,
                              false,
                              "UL TX must remain blocked at t=920 ms without OTA SIB31");
        NS_TEST_EXPECT_MSG_EQ(epochAt920Ms,
                              Seconds(0.0),
                              "Cached SIB31 epoch must stay stale without OTA SIB31");
        NS_TEST_EXPECT_MSG_EQ(syncedAt1300Ms,
                              true,
                              "Real OTA SIB31 broadcast must restore UL sync");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(epochAt1300Ms,
                                    MilliSeconds(950),
                                    "OTA SIB31 re-acquisition must update ephemerisEpoch");
        NS_TEST_EXPECT_MSG_EQ(ulAt1300Ms, true, "UL TX must succeed after real OTA SIB31 reacq");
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
        helper->SetHarqConfiguration((ceMode == EmtcCeMode::CE_MODE_B) ? 2 : 8, 3, harqFb);

        NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->AssignStreams(satDevs, 810);
        helper->AssignStreams(ueDevs, 820);

        Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
        helper->Attach(ueDevs, satDev, ceMode, EmtcCeLevel::CE_LEVEL_0);

        Ptr<EmtcCoreGateway> core = CreateObject<EmtcCoreGateway>();
        Ipv4InterfaceContainer ueIfs = core->SetupIpConnectivity(satDev, ueDevs, remoteHost);

        // Track DL packet arrival time to verify genuine NTN propagation delay!
        // CE Mode B uses 2 LTE eMTC HARQ processes (TS 36.213), requiring >10 s over 500 ms GEO RTT
        // to pipeline multi-TB segmented UL UDP packets.
        const Time simStop = (orbit == EmtcNtnOrbitType::GEO && ceMode == EmtcCeMode::CE_MODE_B)
                                 ? Seconds(24.0)
                                 : Seconds(4.0);
        Time firstDlRxTime = Seconds(0.0);
        UdpServerHelper dlSrvH(9200);
        ApplicationContainer dlSrv = dlSrvH.Install(ueNodes.Get(0));
        dlSrv.Start(Seconds(0.0));
        dlSrv.Stop(simStop);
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
        ulSrv.Stop(simStop);

        UdpClientHelper ulCliH(core->GetRemoteHostAddress(), 9300);
        ulCliH.SetAttribute("MaxPackets", UintegerValue(6));
        ulCliH.SetAttribute("Interval", TimeValue(MilliSeconds(300)));
        ulCliH.SetAttribute("PacketSize", UintegerValue(48));
        ApplicationContainer ulCli = ulCliH.Install(ueNodes.Get(0));
        ulCli.Start(MilliSeconds(250));
        ulCli.Stop(Seconds(3.0));

        Simulator::Stop(simStop);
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
 * @brief Verify LTE eMTC HARQ process limits (CE Mode A: 8, HD-FDD max: 10, CE Mode B: 2),
 *        EmtcNtnHelper orbit presets, and clean 3GPP TS 36.331 SIB31 schema (no non-standard
 *        HARQ or feeder-link fields).
 */
class EmtcNtnLteHarqAndSib31SchemaTestCase : public TestCase
{
  public:
    EmtcNtnLteHarqAndSib31SchemaTestCase()
        : TestCase("eMTC NTN LTE HARQ limits (8, 10, 2), orbit presets, and TS 36.331 SIB31 schema")
    {
    }

  private:
    /**
     * @brief Verify EMTC_MAX_HARQ_PROCESSES, attribute bounds, and clamping on EmtcHarqEntity
     *        and EmtcEnbMac (TS 36.213 / TR 36.763).
     */
    void VerifyHarqConstantAndAttributeBounds()
    {
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(EMTC_MAX_HARQ_PROCESSES),
                              10u,
                              "LTE eMTC max HARQ processes must be 10 (HD-FDD CE Mode A cap), not 32");

        Ptr<EmtcHarqEntity> harq = CreateObject<EmtcHarqEntity>();
        NS_TEST_EXPECT_MSG_EQ(harq->SetAttributeFailSafe("NumProcesses", UintegerValue(32)),
                              false,
                              "EmtcHarqEntity NumProcesses must reject NR-NTN value 32");
        NS_TEST_EXPECT_MSG_EQ(harq->SetAttributeFailSafe("NumProcesses", UintegerValue(16)),
                              false,
                              "EmtcHarqEntity NumProcesses must reject NR value 16");
        NS_TEST_EXPECT_MSG_EQ(harq->SetAttributeFailSafe("NumProcesses", UintegerValue(11)),
                              false,
                              "EmtcHarqEntity NumProcesses must reject >10");
        NS_TEST_EXPECT_MSG_EQ(harq->SetAttributeFailSafe("NumProcesses", UintegerValue(10)),
                              true,
                              "EmtcHarqEntity NumProcesses must accept HD-FDD max 10");
        NS_TEST_EXPECT_MSG_EQ(harq->SetAttributeFailSafe("NumProcesses", UintegerValue(8)),
                              true,
                              "EmtcHarqEntity NumProcesses must accept CE Mode A default 8");
        NS_TEST_EXPECT_MSG_EQ(harq->SetAttributeFailSafe("NumProcesses", UintegerValue(2)),
                              true,
                              "EmtcHarqEntity NumProcesses must accept CE Mode B count 2");

        TypeId::AttributeInformation numProcAttr;
        NS_TEST_ASSERT_MSG_EQ(
            EmtcHarqEntity::GetTypeId().LookupAttributeByName("NumProcesses", &numProcAttr),
            true,
            "EmtcHarqEntity must expose NumProcesses attribute");
        NS_TEST_EXPECT_MSG_EQ(numProcAttr.help.find("32"),
                              std::string::npos,
                              "EmtcHarqEntity NumProcesses help must not advertise NR-NTN 32 HARQ");

        harq->Configure(32, 3, true);
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(harq->GetNumProcesses()),
                              10u,
                              "EmtcHarqEntity::Configure(32) must clamp to 10");
        harq->Configure(16, 3, true);
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(harq->GetNumProcesses()),
                              10u,
                              "EmtcHarqEntity::Configure(16) must clamp to 10");
        harq->Configure(10, 3, true);
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(harq->GetNumProcesses()),
                              10u,
                              "EmtcHarqEntity::Configure(10) must set 10");
        harq->Configure(8, 3, true);
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(harq->GetNumProcesses()),
                              8u,
                              "EmtcHarqEntity::Configure(8) must set 8");
        harq->Configure(2, 3, true);
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(harq->GetNumProcesses()),
                              2u,
                              "EmtcHarqEntity::Configure(2) must set 2");

        Ptr<EmtcEnbMac> mac = CreateObject<EmtcEnbMac>();
        NS_TEST_EXPECT_MSG_EQ(mac->SetAttributeFailSafe("DefaultHarqProcesses", UintegerValue(32)),
                              false,
                              "EmtcEnbMac DefaultHarqProcesses must reject NR-NTN value 32");
        NS_TEST_EXPECT_MSG_EQ(mac->SetAttributeFailSafe("DefaultHarqProcesses", UintegerValue(16)),
                              false,
                              "EmtcEnbMac DefaultHarqProcesses must reject NR value 16");
        NS_TEST_EXPECT_MSG_EQ(mac->SetAttributeFailSafe("DefaultHarqProcesses", UintegerValue(11)),
                              false,
                              "EmtcEnbMac DefaultHarqProcesses must reject >10");
        NS_TEST_EXPECT_MSG_EQ(mac->SetAttributeFailSafe("DefaultHarqProcesses", UintegerValue(10)),
                              true,
                              "EmtcEnbMac DefaultHarqProcesses must accept 10");
        NS_TEST_EXPECT_MSG_EQ(mac->SetAttributeFailSafe("DefaultHarqProcesses", UintegerValue(8)),
                              true,
                              "EmtcEnbMac DefaultHarqProcesses must accept 8");
        NS_TEST_EXPECT_MSG_EQ(mac->SetAttributeFailSafe("DefaultHarqProcesses", UintegerValue(2)),
                              true,
                              "EmtcEnbMac DefaultHarqProcesses must accept 2");
        mac->Dispose();
    }

    /**
     * @brief Verify EmtcNtnHelper::ConfigureNtnSystem configures LTE eMTC HARQ defaults (<=10,
     *        never 16 or 32) across GEO, LEO-1200, and LEO-600 presets.
     */
    void VerifyNtnHelperOrbitDefaults()
    {
        const std::vector<std::pair<EmtcNtnOrbitType, std::string>> orbits = {
            {EmtcNtnOrbitType::GEO, "GEO"},
            {EmtcNtnOrbitType::LEO_1200, "LEO_1200"},
            {EmtcNtnOrbitType::LEO_600, "LEO_600"},
        };

        for (const auto& [orbit, label] : orbits)
        {
            uint64_t defaultHarqProcs = 0;
            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                if (orbit == EmtcNtnOrbitType::GEO)
                {
                    EmtcNtnHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 0.0, 0.0, 35786.0);
                }
                else
                {
                    double altKm = (orbit == EmtcNtnOrbitType::LEO_1200) ? 1200.0 : 600.0;
                    EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                               altKm,
                                                               53.0,
                                                               0.0,
                                                               0.0,
                                                               false);
                }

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

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                UintegerValue val;
                satDev->GetMac()->GetAttribute("DefaultHarqProcesses", val);
                defaultHarqProcs = val.Get();
            }

            NS_TEST_EXPECT_MSG_GT_OR_EQ(defaultHarqProcs,
                                        8u,
                                        label << " preset must configure at least 8 HARQ processes");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                defaultHarqProcs,
                10u,
                label << " preset must not configure NR/NR-NTN 16 or 32 HARQ processes");
        }
    }

    /**
     * @brief Verify actual per-UE DL/UL in-flight HARQ process caps under GEO Transparent NTN:
     *        CE Mode A FD-FDD = 8, CE Mode A HD-FDD up to 10, CE Mode B = 2 (direct attach & RACH).
     */
    void VerifyPerModeScheduledHarqCaps()
    {
        auto runGeoDlCase = [&](EmtcCeMode ceMode,
                                EmtcDuplexMode duplex,
                                std::optional<uint8_t> requestedHarq,
                                uint32_t expectedHarq,
                                const std::string& label) {
            std::set<uint8_t> usedDlHarqIds;
            EmtcHarqStats dlStats;

            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);

                EmtcNtnHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 0.0, 0.0, 35786.0);
                EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

                Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
                Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
                ntnHelper->ConfigureNtnSystem(helper,
                                              EmtcNtnScenario::NTN_RURAL,
                                              EmtcNtnOrbitType::GEO,
                                              EmtcNtnPayloadType::TRANSPARENT,
                                              2.0e9,
                                              1.98e9,
                                              25,
                                              false);
                helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, duplex);
                if (requestedHarq.has_value())
                {
                    helper->SetHarqConfiguration(*requestedHarq, 3, true);
                }

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 510);
                helper->AssignStreams(ueDevs, 520);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                EmtcCeLevel ceLevel = (ceMode == EmtcCeMode::CE_MODE_B) ? EmtcCeLevel::CE_LEVEL_2
                                                                        : EmtcCeLevel::CE_LEVEL_0;
                helper->Attach(ueDevs, satDev, ceMode, ceLevel);

                uint16_t rnti = ueDev->GetRrc()->GetRnti();
                satDev->GetMac()->SetUeLinkAdaptationOverride(rnti, 0, 1);

                satDev->GetMac()->TraceConnectWithoutContext(
                    "Scheduling",
                    MakeBoundCallback(
                        +[](std::set<uint8_t>* outIds,
                            uint64_t /*absSf*/,
                            uint16_t /*rnti*/,
                            bool isUl,
                            uint8_t /*mcs*/,
                            uint16_t /*tbsBytes*/,
                            uint16_t /*reps*/,
                            uint8_t harqId) {
                            if (!isUl)
                            {
                                outIds->insert(harqId);
                            }
                        },
                        &usedDlHarqIds));

                // Enqueue 400 B at t=20 ms (~45 TBs at MCS 0); stop at t=450 ms before first GEO
                // HARQ-ACK can return (~518 ms), so every available HARQ process fills and stalls.
                Simulator::Schedule(MilliSeconds(20), [satDev, rnti]() {
                    satDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(400));
                });

                Simulator::Stop(MilliSeconds(450));
                Simulator::Run();

                dlStats = satDev->GetMac()->GetUeDlHarqStats(rnti);
            }

            uint8_t maxHarqId = usedDlHarqIds.empty() ? 255 : *usedDlHarqIds.rbegin();
            NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount,
                                  expectedHarq,
                                  label << ": DL in-flight HARQ TB count mismatch");
            NS_TEST_EXPECT_MSG_EQ(usedDlHarqIds.size(),
                                  expectedHarq,
                                  label << ": Distinct DL HARQ process IDs mismatch");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(maxHarqId),
                                  expectedHarq - 1u,
                                  label << ": Max DL HARQ ID must be expectedHarq - 1");
            NS_TEST_EXPECT_MSG_GT(dlStats.stallSubframes,
                                  0u,
                                  label << ": GEO window must reach HARQ stall at cap");
        };

        // (i) CE Mode A + FD-FDD: strictly capped at 8 (default GEO and explicit request=10).
        runGeoDlCase(EmtcCeMode::CE_MODE_A,
                     EmtcDuplexMode::FD_FDD,
                     std::nullopt,
                     8u,
                     "GEO CE Mode A FD-FDD default");
        runGeoDlCase(EmtcCeMode::CE_MODE_A,
                     EmtcDuplexMode::FD_FDD,
                     10,
                     8u,
                     "GEO CE Mode A FD-FDD request=10");

        // (ii) CE Mode A + HD-FDD: supports up to 10 (and clamps 32 -> 10).
        runGeoDlCase(EmtcCeMode::CE_MODE_A,
                     EmtcDuplexMode::HD_FDD,
                     10,
                     10u,
                     "GEO CE Mode A HD-FDD request=10");
        runGeoDlCase(EmtcCeMode::CE_MODE_A,
                     EmtcDuplexMode::HD_FDD,
                     32,
                     10u,
                     "GEO CE Mode A HD-FDD request=32");

        // (iii) CE Mode B (HD-FDD and FD-FDD): strictly capped at 2 HARQ processes.
        runGeoDlCase(EmtcCeMode::CE_MODE_B,
                     EmtcDuplexMode::HD_FDD,
                     std::nullopt,
                     2u,
                     "GEO CE Mode B HD-FDD default");
        runGeoDlCase(EmtcCeMode::CE_MODE_B,
                     EmtcDuplexMode::FD_FDD,
                     10,
                     2u,
                     "GEO CE Mode B FD-FDD request=10");

        // (iv) UL HARQ process caps under GEO Transparent NTN (CE Mode A FD-FDD=8, CE Mode B=2).
        auto runGeoUlCase = [&](EmtcCeMode ceMode, uint32_t expectedHarq, const std::string& label) {
            std::set<uint8_t> usedUlHarqIds;
            EmtcHarqStats ulStats;

            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);

                EmtcNtnHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 0.0, 0.0, 35786.0);
                EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

                Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
                Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
                ntnHelper->ConfigureNtnSystem(helper,
                                              EmtcNtnScenario::NTN_RURAL,
                                              EmtcNtnOrbitType::GEO,
                                              EmtcNtnPayloadType::TRANSPARENT,
                                              2.0e9,
                                              1.98e9,
                                              25,
                                              false);
                helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
                helper->SetHarqConfiguration(10, 3, true);

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 530);
                helper->AssignStreams(ueDevs, 540);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                EmtcCeLevel ceLevel = (ceMode == EmtcCeMode::CE_MODE_B) ? EmtcCeLevel::CE_LEVEL_2
                                                                        : EmtcCeLevel::CE_LEVEL_0;
                helper->Attach(ueDevs, satDev, ceMode, ceLevel);

                uint16_t rnti = ueDev->GetRrc()->GetRnti();
                satDev->GetMac()->SetUeLinkAdaptationOverride(rnti, 0, 1);

                satDev->GetMac()->TraceConnectWithoutContext(
                    "Scheduling",
                    MakeBoundCallback(
                        +[](std::set<uint8_t>* outIds,
                            uint64_t /*absSf*/,
                            uint16_t /*rnti*/,
                            bool isUl,
                            uint8_t /*mcs*/,
                            uint16_t /*tbsBytes*/,
                            uint16_t /*reps*/,
                            uint8_t harqId) {
                            if (isUl)
                            {
                                outIds->insert(harqId);
                            }
                        },
                        &usedUlHarqIds));

                // Enqueue 600 B at UE at t=10 ms: BSR reaches eNB at ~257 ms, UL grants run
                // during [258, 600] ms before earliest UL PUSCH arrives at eNB (~754 ms).
                Simulator::Schedule(MilliSeconds(10), [ueDev]() {
                    ueDev->GetRrc()->SendUlData(Create<Packet>(600));
                });

                Simulator::Stop(MilliSeconds(600));
                Simulator::Run();

                ulStats = satDev->GetMac()->GetUeUlHarqStats(rnti);
            }

            uint8_t maxHarqId = usedUlHarqIds.empty() ? 255 : *usedUlHarqIds.rbegin();
            NS_TEST_EXPECT_MSG_EQ(ulStats.newTxCount,
                                  expectedHarq,
                                  label << ": UL in-flight HARQ TB count mismatch");
            NS_TEST_EXPECT_MSG_EQ(usedUlHarqIds.size(),
                                  expectedHarq,
                                  label << ": Distinct UL HARQ process IDs mismatch");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(maxHarqId),
                                  expectedHarq - 1u,
                                  label << ": Max UL HARQ ID must be expectedHarq - 1");
            NS_TEST_EXPECT_MSG_GT(ulStats.stallSubframes,
                                  0u,
                                  label << ": GEO UL window must stall at HARQ cap");
        };

        runGeoUlCase(EmtcCeMode::CE_MODE_A, 8u, "GEO UL CE Mode A FD-FDD");
        runGeoUlCase(EmtcCeMode::CE_MODE_B, 2u, "GEO UL CE Mode B FD-FDD");

        // (v) 4-step RACH admission for CE Mode B (CE_LEVEL_2) must also enforce 2-HARQ cap.
        {
            std::set<uint8_t> usedDlHarqIds;
            EmtcHarqStats dlStats;
            EmtcRrcState finalState = EmtcRrcState::RRC_IDLE;

            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);

                EmtcNtnHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 0.0, 0.0, 35786.0);
                EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

                Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
                Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
                ntnHelper->ConfigureNtnSystem(helper,
                                              EmtcNtnScenario::NTN_RURAL,
                                              EmtcNtnOrbitType::GEO,
                                              EmtcNtnPayloadType::TRANSPARENT,
                                              2.0e9,
                                              1.98e9,
                                              25,
                                              false);

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 550);
                helper->AssignStreams(ueDevs, 560);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

                // Start RACH at t=300 ms after OTA SIB31 from t=0 arrives at ~244 ms.
                helper->AttachViaRach(ueDevs,
                                      satDev,
                                      MilliSeconds(300),
                                      MilliSeconds(0),
                                      EmtcCeLevel::CE_LEVEL_2);

                satDev->GetMac()->TraceConnectWithoutContext(
                    "Scheduling",
                    MakeBoundCallback(
                        +[](std::set<uint8_t>* outIds,
                            uint64_t /*absSf*/,
                            uint16_t /*rnti*/,
                            bool isUl,
                            uint8_t /*mcs*/,
                            uint16_t /*tbsBytes*/,
                            uint16_t /*reps*/,
                            uint8_t harqId) {
                            if (!isUl)
                            {
                                outIds->insert(harqId);
                            }
                        },
                        &usedDlHarqIds));

                Simulator::Schedule(MilliSeconds(1600), [satDev, ueDev]() {
                    uint16_t rnti = ueDev->GetRrc()->GetRnti();
                    if (rnti != 0)
                    {
                        satDev->GetMac()->SetUeLinkAdaptationOverride(rnti, 0, 1);
                        satDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(400));
                    }
                });

                Simulator::Stop(MilliSeconds(1950));
                Simulator::Run();

                finalState = ueDev->GetRrc()->GetState();
                uint16_t rnti = ueDev->GetRrc()->GetRnti();
                if (rnti != 0)
                {
                    dlStats = satDev->GetMac()->GetUeDlHarqStats(rnti);
                }
            }

            uint8_t maxHarqId = usedDlHarqIds.empty() ? 255 : *usedDlHarqIds.rbegin();
            NS_TEST_EXPECT_MSG_EQ(finalState,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "GEO RACH CE_LEVEL_2 UE must reach RRC_CONNECTED");
            NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount,
                                  2u,
                                  "RACH-admitted CE Mode B UE must cap DL HARQ at 2 processes");
            NS_TEST_EXPECT_MSG_EQ(usedDlHarqIds.size(),
                                  2u,
                                  "RACH-admitted CE Mode B UE must use only 2 DL HARQ IDs");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(maxHarqId),
                                  1u,
                                  "RACH-admitted CE Mode B UE max DL HARQ ID must be 1");
        }
    }

    /**
     * @brief Verify EmtcNtnSib31Config excludes non-standard fields (numHarqProcesses,
     *        defaultHarqFeedbackEnabled, feederLinkDelay, feederLinkDopplerHz, orbitType,
     *        payloadType) while populating standard TS 36.331 Sec. 6.3.1 SIB31 fields.
     */
    void VerifySib31StandardSchema()
    {
        constexpr bool hasNumHarqProcesses =
            []<typename T>(const T*) { return requires(const T& s) { s.numHarqProcesses; }; }(
                static_cast<const EmtcNtnSib31Config*>(nullptr));
        constexpr bool hasDefaultHarqFeedbackEnabled =
            []<typename T>(const T*) {
                return requires(const T& s) { s.defaultHarqFeedbackEnabled; };
            }(static_cast<const EmtcNtnSib31Config*>(nullptr));
        constexpr bool hasFeederLinkDelay =
            []<typename T>(const T*) { return requires(const T& s) { s.feederLinkDelay; }; }(
                static_cast<const EmtcNtnSib31Config*>(nullptr));
        constexpr bool hasFeederLinkDopplerHz =
            []<typename T>(const T*) { return requires(const T& s) { s.feederLinkDopplerHz; }; }(
                static_cast<const EmtcNtnSib31Config*>(nullptr));
        constexpr bool hasOrbitType =
            []<typename T>(const T*) { return requires(const T& s) { s.orbitType; }; }(
                static_cast<const EmtcNtnSib31Config*>(nullptr));
        constexpr bool hasPayloadType =
            []<typename T>(const T*) { return requires(const T& s) { s.payloadType; }; }(
                static_cast<const EmtcNtnSib31Config*>(nullptr));

        NS_TEST_EXPECT_MSG_EQ(
            hasNumHarqProcesses,
            false,
            "TS 36.331 SIB31 must not include non-standard numHarqProcesses field");
        NS_TEST_EXPECT_MSG_EQ(
            hasDefaultHarqFeedbackEnabled,
            false,
            "TS 36.331 SIB31 must not include non-standard defaultHarqFeedbackEnabled field");
        NS_TEST_EXPECT_MSG_EQ(
            hasFeederLinkDelay,
            false,
            "TS 36.331 SIB31 must not include non-standard feederLinkDelay field");
        NS_TEST_EXPECT_MSG_EQ(
            hasFeederLinkDopplerHz,
            false,
            "TS 36.331 SIB31 must not include non-standard feederLinkDopplerHz field");
        NS_TEST_EXPECT_MSG_EQ(hasOrbitType,
                              false,
                              "TS 36.331 SIB31 must not include non-standard orbitType field");
        NS_TEST_EXPECT_MSG_EQ(hasPayloadType,
                              false,
                              "TS 36.331 SIB31 must not include non-standard payloadType field");

        // Verify standard TS 36.331 Sec. 6.3.1 SIB31 fields are populated cleanly.
        {
            EmtcNtnSimDestroyGuard simGuard;

            Ptr<Node> sat = CreateObject<Node>();
            Ptr<Node> ue = CreateObject<Node>();
            EmtcNtnHelper::InstallLeoSatelliteMobility(sat, 600.0, 53.0, 0.0, 5.0, true);
            NodeContainer uec;
            uec.Add(ue);
            EmtcNtnHelper::InstallGroundUeMobility(uec, 0.0, 0.0, 0.0);

            Ptr<EmtcNtnModel> ntn = CreateObject<EmtcNtnModel>();
            ntn->SetOrbitType(EmtcNtnOrbitType::LEO_600);
            ntn->SetPayloadType(EmtcNtnPayloadType::TRANSPARENT);
            ntn->SetFeederLinkDelay(MilliSeconds(3));
            ntn->SetUlSyncValidityDuration(Seconds(30.0));

            EmtcNtnSib31Config sib31 =
                ntn->BuildSib31Config(sat->GetObject<MobilityModel>(),
                                      EmtcNtnModel::GetEcefPosition(ue->GetObject<MobilityModel>()),
                                      2.0e9);

            NS_TEST_EXPECT_MSG_EQ(sib31.ntnEnabled, true, "SIB31 ntnEnabled must be true");
            NS_TEST_EXPECT_MSG_GT(sib31.satPositionEcef.GetLength(),
                                  6.9e6,
                                  "SIB31 satPositionEcef must carry ECEF position");
            NS_TEST_EXPECT_MSG_GT(sib31.satVelocityEcef.GetLength(),
                                  1000.0,
                                  "SIB31 satVelocityEcef must carry LEO orbital velocity");
            NS_TEST_EXPECT_MSG_EQ(sib31.ephemerisEpoch,
                                  Seconds(0.0),
                                  "SIB31 ephemerisEpoch must match build time");
            NS_TEST_EXPECT_MSG_GT(sib31.commonTaSec,
                                  0.008,
                                  "SIB31 commonTaSec must include service + transparent feeder RTT");
            NS_TEST_EXPECT_MSG_NE(sib31.commonTaDriftSecPerSec,
                                  0.0,
                                  "SIB31 commonTaDriftSecPerSec must be nonzero for moving LEO");
            NS_TEST_EXPECT_MSG_GT(sib31.kCellOffsetMs, 0u, "SIB31 kCellOffsetMs must be > 0");
            NS_TEST_EXPECT_MSG_EQ(sib31.kMacMs, 6u, "SIB31 kMacMs must equal 2 * 3 ms feeder RTT");
            NS_TEST_EXPECT_MSG_EQ(sib31.ulSyncValidityDuration,
                                  Seconds(30.0),
                                  "SIB31 ulSyncValidityDuration must match T317 setting");
        }
    }

    void DoRun() override
    {
        VerifyHarqConstantAndAttributeBounds();
        VerifyNtnHelperOrbitDefaults();
        VerifyPerModeScheduledHarqCaps();
        VerifySib31StandardSchema();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify LTE IoT-NTN timers T317 and T318 (replacing NR-NTN T430) and genuine OTA SIB31
 *        re-acquisition (removing fake 80 ms CompleteSib31Reacquisition) per TS 36.331 Sec.
 *        5.2.2.25 and Sec. 7.3.
 */
class EmtcNtnT317T318AndOtaSib31ReacqTestCase : public TestCase
{
  public:
    EmtcNtnT317T318AndOtaSib31ReacqTestCase()
        : TestCase("eMTC NTN LTE timers T317 and T318 with real OTA SIB31 re-acquisition")
    {
    }

  private:
    /**
     * @brief Build a causal LEO-600 UL scheduling grant arriving at targetSf.
     *
     * @param rnti Target UE C-RNTI.
     * @param targetSf Target eNB arrival subframe.
     * @return Populated UL EmtcSchedulingGrant.
     */
    static EmtcSchedulingGrant MakeLeoUlGrant(uint16_t rnti, uint64_t targetSf)
    {
        EmtcSchedulingGrant g;
        g.rnti = rnti;
        g.direction = EmtcDirection::UPLINK;
        g.ceMode = EmtcCeMode::CE_MODE_A;
        g.dataStartAbsSf = targetSf;
        g.dataEndAbsSf = targetSf;
        g.dataRepetitions = 1;
        g.kOffsetMs = 10;
        g.numNarrowbands = 1;
        g.numPrbs = EMTC_PRBS_PER_NARROWBAND;
        return g;
    }

    /**
     * @brief Verify TypeId metadata and C++ API use T317/T318 rather than NR-NTN T430 and
     *        remove the fake fixed-duration Sib31ReacqDuration attribute.
     */
    void VerifyT317T318MetadataAndApi()
    {
        TypeId ntnTid = EmtcNtnModel::GetTypeId();
        TypeId::AttributeInformation ulSyncAttr;
        NS_TEST_ASSERT_MSG_EQ(ntnTid.LookupAttributeByName("UlSyncValidityDuration", &ulSyncAttr),
                              true,
                              "EmtcNtnModel must expose UlSyncValidityDuration attribute");
        NS_TEST_EXPECT_MSG_EQ(
            ulSyncAttr.help.find("T430"),
            std::string::npos,
            "EmtcNtnModel UlSyncValidityDuration help must not reference NR-NTN T430");
        NS_TEST_EXPECT_MSG_NE(
            ulSyncAttr.help.find("T317"),
            std::string::npos,
            "EmtcNtnModel UlSyncValidityDuration help must reference TS 36.331 T317");

        TypeId uePhyTid = EmtcUePhy::GetTypeId();
        TypeId::AttributeInformation fakeAttr;
        NS_TEST_EXPECT_MSG_EQ(
            uePhyTid.LookupAttributeByName("Sib31ReacqDuration", &fakeAttr),
            false,
            "EmtcUePhy must remove fake fixed-duration Sib31ReacqDuration attribute");
        for (uint32_t i = 0; i < uePhyTid.GetAttributeN(); ++i)
        {
            const TypeId::AttributeInformation info = uePhyTid.GetAttribute(i);
            NS_TEST_EXPECT_MSG_EQ(info.name.find("T430"),
                                  std::string::npos,
                                  "EmtcUePhy attribute name must not reference T430: "
                                      << info.name);
            NS_TEST_EXPECT_MSG_EQ(info.help.find("T430"),
                                  std::string::npos,
                                  "EmtcUePhy attribute help must not reference T430: "
                                      << info.name);
        }

        constexpr bool hasLegacyT430Method =
            []<typename T>(const T*) { return requires(const T& phy) { phy.GetT430ReacqCount(); }; }(
                static_cast<const EmtcUePhy*>(nullptr));
        NS_TEST_EXPECT_MSG_EQ(hasLegacyT430Method,
                              false,
                              "EmtcUePhy must remove NR-NTN GetT430ReacqCount() method");

        TypeId::AttributeInformation t318Attr;
        const bool hasT318Attr =
            uePhyTid.LookupAttributeByName("T318", &t318Attr) ||
            EmtcUeRrc::GetTypeId().LookupAttributeByName("T318", &t318Attr);
        NS_TEST_EXPECT_MSG_EQ(
            hasT318Attr,
            true,
            "LTE IoT-NTN must expose TS 36.331 T318 timer attribute on EmtcUePhy or EmtcUeRrc");
    }

    /**
     * @brief Verify T317 expiry without OTA SIB31 blocks all UL channels (PUSCH/PRACH/PUCCH),
     *        never auto-resets after 80 ms, and triggers RLF upon T318 expiry.
     */
    void VerifyT317NoFakeResetAndT318Rlf()
    {
        bool t318Configured = false;
        bool syncedAt300 = false;
        bool ulAt300 = false;
        bool syncedAt550 = true;
        bool ulAt550 = true;
        bool ctrlAt550 = true;
        uint32_t prachTxDuringT317Expiry = 999;
        EmtcRrcState stateAt550 = EmtcRrcState::RRC_IDLE;
        uint64_t rlfAt550 = 999;
        bool syncedAt700 = true;
        bool ulAt700 = true;
        Time epochAt700 = Seconds(99.0);
        uint64_t rlfAt700 = 999;
        bool syncedAt1100 = true;
        bool ulAt1100 = true;
        EmtcRrcState stateAt1100 = EmtcRrcState::RRC_CONNECTED;
        uint64_t rlfAt1100 = 0;

        {
            EmtcNtnSimDestroyGuard simGuard;

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            // Static zenith LEO-600 Regenerative: 2.0 ms one-way delay.
            EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                       600.0,
                                                       53.0,
                                                       0.0,
                                                       0.0,
                                                       false);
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
            ntn->SetUlSyncValidityDuration(MilliSeconds(500));

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 610);
            helper->AssignStreams(ueDevs, 620);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            t318Configured = ConfigureUeT318(ueDev, MilliSeconds(400));
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

            uint16_t rnti = ueDev->GetRrc()->GetRnti();
            uint32_t ulPrachTxCount = 0;
            helper->GetUlChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeBoundCallback(
                    +[](uint32_t* count, Ptr<SpectrumSignalParameters> p) {
                        auto emtcSig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                        if (emtcSig && emtcSig->signalType == EmtcSignalType::UL_PRACH)
                        {
                            ++(*count);
                        }
                    },
                    &ulPrachTxCount));

            // t=300 ms (< T317=500 ms): UL synchronized and TX succeeds.
            Simulator::Schedule(MilliSeconds(300), [&]() {
                syncedAt300 = ueDev->GetPhy()->IsUlSynchronized();
                ulAt300 = ueDev->GetPhy()->SendUlData(MakeLeoUlGrant(rnti, 310), nullptr);
            });

            // t=550 ms (> T317=500 ms, T318=400 ms running): UL blocked, no RLF yet.
            Simulator::Schedule(MilliSeconds(550), [&]() {
                syncedAt550 = ueDev->GetPhy()->IsUlSynchronized();
                ulAt550 = ueDev->GetPhy()->SendUlData(MakeLeoUlGrant(rnti, 560), nullptr);
                auto cqi = Create<EmtcCqiReportMessage>();
                cqi->rnti = rnti;
                ctrlAt550 = ueDev->GetPhy()->SendUlControl(cqi, 560, 1, EmtcCeMode::CE_MODE_A);

                uint32_t beforePrach = ulPrachTxCount;
                auto prach = Create<EmtcRachPreambleMessage>();
                prach->imsi = ueDev->GetImsi();
                prach->preambleId = 1;
                prach->startAbsSf = 550;
                prach->repetitions = 1;
                ueDev->GetPhy()->SendPrachPreamble(prach, 0);
                prachTxDuringT317Expiry = ulPrachTxCount - beforePrach;

                stateAt550 = ueDev->GetRrc()->GetState();
                rlfAt550 = ueDev->GetRrc()->GetNtnRlfCount();
            });

            // t=700 ms (>80 ms past t=550 ms, still < T317+T318=900 ms, NO OTA SIB31):
            // Must NOT fake-reset UL sync after 80 ms.
            Simulator::Schedule(MilliSeconds(700), [&]() {
                syncedAt700 = ueDev->GetPhy()->IsUlSynchronized();
                ulAt700 = ueDev->GetPhy()->SendUlData(MakeLeoUlGrant(rnti, 710), nullptr);
                epochAt700 = ueDev->GetPhy()->GetSib31Config().ephemerisEpoch;
                rlfAt700 = ueDev->GetRrc()->GetNtnRlfCount();
            });

            // t=1100 ms (> T317+T318=900 ms, still NO OTA SIB31): T318 expiry declares RLF.
            Simulator::Schedule(MilliSeconds(1100), [&]() {
                syncedAt1100 = ueDev->GetPhy()->IsUlSynchronized();
                ulAt1100 = ueDev->GetPhy()->SendUlData(MakeLeoUlGrant(rnti, 1110), nullptr);
                stateAt1100 = ueDev->GetRrc()->GetState();
                rlfAt1100 = ueDev->GetRrc()->GetNtnRlfCount();
            });

            Simulator::Stop(MilliSeconds(1200));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(t318Configured, true, "T318 timer attribute must be configurable");
        NS_TEST_EXPECT_MSG_EQ(syncedAt300, true, "UE must be UL-synced before T317 expiry");
        NS_TEST_EXPECT_MSG_EQ(ulAt300, true, "Causal UL TX must succeed before T317 expiry");
        NS_TEST_EXPECT_MSG_EQ(syncedAt550, false, "UE must lose UL sync upon T317 expiry");
        NS_TEST_EXPECT_MSG_EQ(ulAt550, false, "UL PUSCH must be rejected after T317 expiry");
        NS_TEST_EXPECT_MSG_EQ(ctrlAt550, false, "UL PUCCH must be rejected after T317 expiry");
        NS_TEST_EXPECT_MSG_EQ(prachTxDuringT317Expiry,
                              0u,
                              "UL PRACH must not transmit after T317 expiry");
        NS_TEST_EXPECT_MSG_EQ(stateAt550,
                              EmtcRrcState::RRC_CONNECTED,
                              "UE must remain RRC_CONNECTED while T318 is running");
        NS_TEST_EXPECT_MSG_EQ(rlfAt550, 0u, "No RLF before T318 expires");
        NS_TEST_EXPECT_MSG_EQ(syncedAt700,
                              false,
                              "UL sync must NOT fake-reset after 80 ms without OTA SIB31");
        NS_TEST_EXPECT_MSG_EQ(ulAt700,
                              false,
                              "UL TX must remain rejected at t=700 ms without OTA SIB31");
        NS_TEST_EXPECT_MSG_EQ(epochAt700,
                              Seconds(0.0),
                              "ephemerisEpoch must stay stale without OTA SIB31");
        NS_TEST_EXPECT_MSG_EQ(rlfAt700, 0u, "No RLF at t=700 ms before T318=400 ms expires");
        NS_TEST_EXPECT_MSG_EQ(syncedAt1100,
                              false,
                              "UE must remain unsynchronized after T318 expiry");
        NS_TEST_EXPECT_MSG_EQ(ulAt1100, false, "UL TX must fail after T318 expiry");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(rlfAt1100,
                                    1u,
                                    "TS 36.331 T318 expiry without OTA SIB31 must declare RLF");
        NS_TEST_EXPECT_MSG_NE(stateAt1100,
                              EmtcRrcState::RRC_CONNECTED,
                              "T318 RLF must transition UE out of RRC_CONNECTED");
    }

    /**
     * @brief Verify failed/corrupted OTA SIB31 broadcasts (under 80 dB DL outage) do NOT restore
     *        UL sync or stop T318 from declaring RLF.
     */
    void VerifyFailedOtaSib31DoesNotRestoreSync()
    {
        bool syncedAt750 = true;
        bool ulAt750 = true;
        Time epochAt750 = Seconds(99.0);
        uint64_t rlfAt1150 = 0;
        EmtcRrcState stateAt1150 = EmtcRrcState::RRC_CONNECTED;

        {
            EmtcNtnSimDestroyGuard simGuard;

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                       600.0,
                                                       53.0,
                                                       0.0,
                                                       0.0,
                                                       false);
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
            ntn->SetUlSyncValidityDuration(MilliSeconds(500));

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 630);
            helper->AssignStreams(ueDevs, 640);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            ConfigureUeT318(ueDev, MilliSeconds(400));
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            uint16_t rnti = ueDev->GetRrc()->GetRnti();

            // Inject 80 dB DL outage at t=400 ms so subsequent OTA SIB31 broadcasts fail BLER.
            Simulator::Schedule(MilliSeconds(400), [ueDev]() {
                ueDev->GetPhy()->GetDlSpectrumPhy()->SetExtraRxLossDb(80.0);
            });
            Simulator::Schedule(MilliSeconds(600),
                                &EmtcEnbPhy::BroadcastSystemInfo,
                                satDev->GetPhy());
            Simulator::Schedule(MilliSeconds(650),
                                &EmtcEnbPhy::BroadcastSystemInfo,
                                satDev->GetPhy());

            Simulator::Schedule(MilliSeconds(750), [&]() {
                syncedAt750 = ueDev->GetPhy()->IsUlSynchronized();
                ulAt750 = ueDev->GetPhy()->SendUlData(MakeLeoUlGrant(rnti, 760), nullptr);
                epochAt750 = ueDev->GetPhy()->GetSib31Config().ephemerisEpoch;
            });

            Simulator::Schedule(MilliSeconds(1150), [&]() {
                rlfAt1150 = ueDev->GetRrc()->GetNtnRlfCount();
                stateAt1150 = ueDev->GetRrc()->GetState();
            });

            Simulator::Stop(MilliSeconds(1200));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(syncedAt750,
                              false,
                              "BLER-failed OTA SIB31 must not restore UL synchronization");
        NS_TEST_EXPECT_MSG_EQ(ulAt750, false, "UL TX must stay rejected after failed OTA SIB31");
        NS_TEST_EXPECT_MSG_EQ(epochAt750,
                              Seconds(0.0),
                              "Failed OTA SIB31 must not update ephemerisEpoch");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(rlfAt1150,
                                    1u,
                                    "T318 must expire and declare RLF when OTA SIB31 fails BLER");
        NS_TEST_EXPECT_MSG_NE(stateAt1150,
                              EmtcRrcState::RRC_CONNECTED,
                              "UE must leave RRC_CONNECTED after T318 RLF under SIB31 outage");
    }

    /**
     * @brief Verify real clean OTA SIB31 decoded before T318 expiry restores UL sync, updates
     *        ephemeris position/epoch, cancels T318 (no delayed RLF), and restarts T317.
     */
    void VerifyRealOtaSib31ReacqCancelsT318AndRestartsT317()
    {
        Vector initialSatPos(0.0, 0.0, 0.0);
        bool syncedAt550 = true;
        bool syncedAt680 = true;
        bool syncedAt750 = false;
        bool ulAt750 = false;
        Time epochAt750 = Seconds(0.0);
        Vector satPosAt750(0.0, 0.0, 0.0);
        uint64_t rlfAt750 = 999;
        EmtcRrcState stateAt750 = EmtcRrcState::RRC_IDLE;
        bool syncedAt1150 = false;
        uint64_t rlfAt1150 = 999;
        EmtcRrcState stateAt1150 = EmtcRrcState::RRC_IDLE;
        bool syncedAt1250 = true;
        bool ulAt1250 = true;

        {
            EmtcNtnSimDestroyGuard simGuard;

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            // Dynamic moving LEO-600 so ephemeris satPositionEcef advances >1 km by t=700 ms.
            EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                       600.0,
                                                       53.0,
                                                       0.0,
                                                       0.0,
                                                       true);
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
            ntn->SetUlSyncValidityDuration(MilliSeconds(500));

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 650);
            helper->AssignStreams(ueDevs, 660);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            ConfigureUeT318(ueDev, MilliSeconds(500));
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            uint16_t rnti = ueDev->GetRrc()->GetRnti();
            initialSatPos = ueDev->GetPhy()->GetSib31Config().satPositionEcef;

            // t=550 ms: T317 expired.
            Simulator::Schedule(MilliSeconds(550), [&]() {
                syncedAt550 = ueDev->GetPhy()->IsUlSynchronized();
                ueDev->GetPhy()->SendUlData(MakeLeoUlGrant(rnti, 560), nullptr);
            });

            // t=680 ms (>80 ms past t=550 ms, before T318 expiry at ~1000 ms, still no OTA SIB31).
            Simulator::Schedule(MilliSeconds(680), [&]() {
                syncedAt680 = ueDev->GetPhy()->IsUlSynchronized();
            });

            // t=700 ms: real clean OTA SIB31 broadcast arrives at UE at ~702 ms.
            Simulator::Schedule(MilliSeconds(700),
                                &EmtcEnbPhy::BroadcastSystemInfo,
                                satDev->GetPhy());

            // t=750 ms: sync restored, ephemeris updated, T318 cancelled.
            Simulator::Schedule(MilliSeconds(750), [&]() {
                syncedAt750 = ueDev->GetPhy()->IsUlSynchronized();
                ulAt750 = ueDev->GetPhy()->SendUlData(MakeLeoUlGrant(rnti, 760), nullptr);
                epochAt750 = ueDev->GetPhy()->GetSib31Config().ephemerisEpoch;
                satPosAt750 = ueDev->GetPhy()->GetSib31Config().satPositionEcef;
                rlfAt750 = ueDev->GetRrc()->GetNtnRlfCount();
                stateAt750 = ueDev->GetRrc()->GetState();
            });

            // t=1150 ms (> original T317+T318=1000 ms, < restarted T317=1200 ms): still connected,
            // proving T318 was genuinely stopped upon OTA SIB31 acquisition.
            Simulator::Schedule(MilliSeconds(1150), [&]() {
                syncedAt1150 = ueDev->GetPhy()->IsUlSynchronized();
                rlfAt1150 = ueDev->GetRrc()->GetNtnRlfCount();
                stateAt1150 = ueDev->GetRrc()->GetState();
            });

            // t=1250 ms (> restarted T317=1200..1202 ms): T317 expires a second time.
            Simulator::Schedule(MilliSeconds(1250), [&]() {
                syncedAt1250 = ueDev->GetPhy()->IsUlSynchronized();
                ulAt1250 = ueDev->GetPhy()->SendUlData(MakeLeoUlGrant(rnti, 1260), nullptr);
            });

            Simulator::Stop(MilliSeconds(1300));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(syncedAt550, false, "T317 must expire before t=550 ms");
        NS_TEST_EXPECT_MSG_EQ(syncedAt680,
                              false,
                              "UL sync must stay false at t=680 ms before OTA SIB31");
        NS_TEST_EXPECT_MSG_EQ(syncedAt750,
                              true,
                              "Clean OTA SIB31 at t=700 ms must restore UL synchronization");
        NS_TEST_EXPECT_MSG_EQ(ulAt750, true, "UL TX must succeed after real OTA SIB31 decode");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(epochAt750,
                                    MilliSeconds(700),
                                    "OTA SIB31 re-acquisition must advance ephemerisEpoch");
        NS_TEST_EXPECT_MSG_GT((satPosAt750 - initialSatPos).GetLength(),
                              1000.0,
                              "OTA SIB31 re-acquisition must apply fresh LEO ephemeris position");
        NS_TEST_EXPECT_MSG_EQ(rlfAt750, 0u, "No RLF when OTA SIB31 arrives before T318 expiry");
        NS_TEST_EXPECT_MSG_EQ(stateAt750,
                              EmtcRrcState::RRC_CONNECTED,
                              "UE must remain RRC_CONNECTED after timely OTA SIB31 reacq");
        NS_TEST_EXPECT_MSG_EQ(syncedAt1150,
                              true,
                              "Restarted T317 must remain valid at t=1150 ms");
        NS_TEST_EXPECT_MSG_EQ(rlfAt1150,
                              0u,
                              "Stopped T318 must not fire delayed RLF past original T317+T318");
        NS_TEST_EXPECT_MSG_EQ(stateAt1150,
                              EmtcRrcState::RRC_CONNECTED,
                              "UE must stay RRC_CONNECTED past original T317+T318");
        NS_TEST_EXPECT_MSG_EQ(syncedAt1250,
                              false,
                              "Restarted T317 must expire again once new validity elapses");
        NS_TEST_EXPECT_MSG_EQ(ulAt1250,
                              false,
                              "UL TX must be rejected after restarted T317 expires");
    }

    /**
     * @brief Verify proactive T317 expiry (firing NtnSyncStatusCallback without UL TX polling)
     *        and continuous T317 renewal under periodic OTA SIB31 broadcasts.
     */
    void VerifyProactiveT317ExpiryAndPeriodicOtaRenewal()
    {
        // Part A: Proactive T317 expiry with zero UL TX calls.
        {
            struct SyncStatusEvent
            {
                Time at;          ///< Event timestamp
                bool isVisible;   ///< Reported satellite visibility
                bool isUlSynced;  ///< Reported UL synchronization flag
            };

            std::vector<SyncStatusEvent> syncEvents;
            bool syncedAt50 = false;
            bool syncedAt450 = true;

            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);

                EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                           600.0,
                                                           53.0,
                                                           0.0,
                                                           0.0,
                                                           false);
                EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

                Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
                Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
                Ptr<EmtcNtnModel> ntn =
                    ntnHelper->ConfigureNtnSystem(helper,
                                                  EmtcNtnScenario::NTN_RURAL,
                                                  EmtcNtnOrbitType::LEO_600,
                                                  EmtcNtnPayloadType::REGENERATIVE,
                                                  2.0e9,
                                                  1.98e9,
                                                  25,
                                                  false);
                ntn->SetUlSyncValidityDuration(MilliSeconds(300));

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 670);
                helper->AssignStreams(ueDevs, 680);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));

                // Keep UE MAC IDLE (no Attach -> no periodic BSR/CQI UL calls) and stop automatic
                // eNB subframe ticks so ONLY a single OTA SIB31 broadcast occurs at t=10 ms.
                satDev->GetPhy()->Stop();
                ueDev->GetPhy()->SetCellId(satDev->GetCellId());
                ueDev->GetPhy()->SetServingEnbMobility(satNodes.Get(0)->GetObject<MobilityModel>());
                ueDev->GetPhy()->SetNtnSyncStatusCallback(MakeBoundCallback(
                    +[](std::vector<SyncStatusEvent>* out, bool visible, bool ulSynced) {
                        out->push_back(SyncStatusEvent{Simulator::Now(), visible, ulSynced});
                    },
                    &syncEvents));

                Simulator::Schedule(MilliSeconds(10),
                                    &EmtcEnbPhy::BroadcastSystemInfo,
                                    satDev->GetPhy());
                Simulator::Schedule(MilliSeconds(50), [&]() {
                    syncedAt50 = ueDev->GetPhy()->IsUlSynchronized();
                });
                Simulator::Schedule(MilliSeconds(450), [&]() {
                    syncedAt450 = ueDev->GetPhy()->IsUlSynchronized();
                });

                Simulator::Stop(MilliSeconds(500));
                Simulator::Run();
            }

            bool sawProactiveExpiry = false;
            for (const auto& ev : syncEvents)
            {
                if (ev.isVisible && !ev.isUlSynced && ev.at >= MilliSeconds(309) &&
                    ev.at <= MilliSeconds(330))
                {
                    sawProactiveExpiry = true;
                }
            }

            NS_TEST_EXPECT_MSG_EQ(syncedAt50,
                                  true,
                                  "Initial OTA SIB31 at t=10 ms must establish UL sync by t=50 ms");
            NS_TEST_EXPECT_MSG_EQ(
                sawProactiveExpiry,
                true,
                "T317 must fire NtnSyncStatusCallback(true, false) proactively at expiry without UL TX");
            NS_TEST_EXPECT_MSG_EQ(syncedAt450,
                                  false,
                                  "UL sync must stay false at t=450 ms without another OTA SIB31");
        }

        // Part B: Periodic OTA SIB31 broadcasts (< T317) keep UE continuously UL synchronized.
        {
            std::vector<bool> syncSamples;
            Time finalEpoch = Seconds(0.0);
            uint64_t finalRlf = 999;
            EmtcRrcState finalState = EmtcRrcState::RRC_IDLE;

            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);

                EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                           600.0,
                                                           53.0,
                                                           0.0,
                                                           0.0,
                                                           true);
                EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

                Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
                Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
                Ptr<EmtcNtnModel> ntn =
                    ntnHelper->ConfigureNtnSystem(helper,
                                                  EmtcNtnScenario::NTN_RURAL,
                                                  EmtcNtnOrbitType::LEO_600,
                                                  EmtcNtnPayloadType::REGENERATIVE,
                                                  2.0e9,
                                                  1.98e9,
                                                  25,
                                                  false);
                ntn->SetUlSyncValidityDuration(MilliSeconds(500));

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 690);
                helper->AssignStreams(ueDevs, 700);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                ConfigureUeT318(ueDev, MilliSeconds(300));
                ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

                satDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(200));
                helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

                for (uint64_t sampleMs : {400u, 700u, 1000u, 1300u, 1450u})
                {
                    Simulator::Schedule(MilliSeconds(sampleMs), [&]() {
                        syncSamples.push_back(ueDev->GetPhy()->IsUlSynchronized());
                    });
                }

                Simulator::Stop(Seconds(1.5));
                Simulator::Run();

                finalEpoch = ueDev->GetPhy()->GetSib31Config().ephemerisEpoch;
                finalRlf = ueDev->GetRrc()->GetNtnRlfCount();
                finalState = ueDev->GetRrc()->GetState();
            }

            NS_TEST_ASSERT_MSG_EQ(syncSamples.size(), 5u, "Expected 5 periodic sync samples");
            for (std::size_t i = 0; i < syncSamples.size(); ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(syncSamples[i],
                                      true,
                                      "Periodic OTA SIB31 must keep T317 continuously valid (sample "
                                          << i << ")");
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(finalEpoch,
                                        Seconds(1.0),
                                        "Periodic OTA SIB31 broadcasts must continuously advance epoch");
            NS_TEST_EXPECT_MSG_EQ(finalRlf, 0u, "Zero RLF under healthy periodic OTA SIB31");
            NS_TEST_EXPECT_MSG_EQ(finalState,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "UE must stay RRC_CONNECTED under healthy periodic OTA SIB31");
        }
    }

    void DoRun() override
    {
        VerifyT317T318MetadataAndApi();
        VerifyT317NoFakeResetAndT318Rlf();
        VerifyFailedOtaSib31DoesNotRestoreSync();
        VerifyRealOtaSib31ReacqCancelsT318AndRestartsT317();
        VerifyProactiveT317ExpiryAndPeriodicOtaRenewal();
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
        AddTestCase(new EmtcNtnHarqAndFeedbackDisablingTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnKOffsetKMacT317AndUlSegmentationTestCase(),
                    TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnEndToEndLeoAndGeoIpTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnLteHarqAndSib31SchemaTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnT317T318AndOtaSib31ReacqTestCase(), TestCase::Duration::QUICK);
    }
};

static EmtcNtnTestSuite g_emtcNtnTestSuite; ///< Static registration
