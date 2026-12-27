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
 * @brief Verify 3GPP TS 36.213 Rel-17 NTN and TS 36.331 SIB31 alignment for:
 *        (1) UE-specific K_offset sign (K_offset = max(0, K_cell_offset - K_UE_offset)),
 *        (2) closed-loop Timing Advance (m_closedLoopTaUs) application on UL PUSCH/PUCCH, and
 *        (3) SIB31 ephemeris (satPositionEcef, satVelocityEcef, commonTaSec) usage instead of
 *            bypassing via live m_servingEnbMobility oracle.
 */
class EmtcNtnKOffsetClosedLoopTaAndEphemerisTestCase : public TestCase
{
  public:
    EmtcNtnKOffsetClosedLoopTaAndEphemerisTestCase()
        : TestCase("eMTC NTN K_offset sign (K_cell - K_UE), closed-loop TA, and SIB31 ephemeris")
    {
    }

  private:
    /**
     * @brief Captured MPDCCH DCI grant emitted on the DL spectrum channel.
     */
    struct CapturedGrant
    {
        Time txTime;               ///< Transmission timestamp on DL spectrum channel
        EmtcSchedulingGrant grant; ///< Decoded DL or UL scheduling grant
    };

    /**
     * @brief Captured UL signal pre-compensation and residual offsets.
     */
    struct CapturedUlSig
    {
        EmtcSignalType signalType{EmtcSignalType::UL_PUSCH}; ///< UL physical channel type
        uint64_t logicalSubframe{0};                         ///< Scheduled eNB-reference subframe
        double appliedPrecompFreqHz{0.0};                    ///< Applied Doppler pre-comp (Hz)
        double residualFreqOffsetHz{0.0};                    ///< Residual frequency offset (Hz)
        double residualTimingOffsetUs{0.0};                  ///< Residual timing offset (us)
    };

    /**
     * @brief Captured eNB UL PUSCH decode metrics from UlPhyRx trace.
     */
    struct CapturedUlRx
    {
        uint16_t rnti{0};      ///< UE C-RNTI
        uint8_t mcs{0};        ///< Scheduled MCS index
        double sinrDb{0.0};    ///< Effective SINR at eNB receiver (dB)
        double bler{0.0};      ///< Computed BLER at eNB receiver
        bool decodedOk{false}; ///< True if transport block decoded cleanly
    };

    /**
     * @brief Aggregated results for a simultaneous PRACH, PUCCH, and PUSCH probe run.
     */
    struct UlTripletRunResult
    {
        double trueDopplerHz{0.0};           ///< True physical service-link Doppler (Hz)
        EmtcNtnPrecompResult lastPrecomp;    ///< UE PHY GetLastPrecompResult() after PUSCH
        std::optional<CapturedUlSig> pusch;  ///< Captured UL_PUSCH signal metrics
        std::optional<CapturedUlSig> pucch;  ///< Captured UL_PUCCH signal metrics
        std::optional<CapturedUlSig> prach;  ///< Captured UL_PRACH signal metrics
        std::optional<CapturedUlRx> puschRx; ///< Captured eNB UL_PUSCH decode metrics
    };

    /**
     * @brief Build a deterministic Cat-M1 CE Mode A single-rep UL PUSCH grant (MCS 7).
     *
     * @param rnti Target UE C-RNTI.
     * @param targetSf Target eNB arrival subframe index.
     * @param harqId Distinct HARQ process ID (0..7) to avoid cross-probe soft combining.
     * @return Populated EmtcSchedulingGrant.
     */
    static EmtcSchedulingGrant MakeProbeUlGrant(uint16_t rnti, uint64_t targetSf, uint8_t harqId)
    {
        EmtcSchedulingGrant g;
        g.rnti = rnti;
        g.direction = EmtcDirection::UPLINK;
        g.ceMode = EmtcCeMode::CE_MODE_A;
        g.harqProcessId = harqId;
        g.ndi = true;
        g.mcs = 7;
        g.tbsBytes = EmtcCommon::GetTbsBytes(7,
                                             EMTC_PRBS_PER_NARROWBAND,
                                             EmtcUeCategory::CAT_M1,
                                             EmtcCeMode::CE_MODE_A,
                                             EmtcDirection::UPLINK);
        g.startNarrowband = 0;
        g.numNarrowbands = 1;
        g.numPrbs = EMTC_PRBS_PER_NARROWBAND;
        g.dataRepetitions = 1;
        g.dataStartAbsSf = targetSf;
        g.dataEndAbsSf = targetSf;
        g.kOffsetMs = 20;
        return g;
    }

    /**
     * @brief Verify TS 36.213 K_offset = max(0, K_cell_offset - K_UE_offset) for DL and UL grants,
     *        including zero clamping and dynamic updates via EmtcEnbMac::SetUeKOffsetMs().
     */
    void VerifyUeKOffsetSign()
    {
        uint16_t kCellOffsetMs = 0;
        uint16_t rnti1 = 0;
        uint16_t rnti2 = 0;
        uint16_t rnti3 = 0;
        uint16_t kUe2 = 10;
        uint16_t kUe3 = 0;
        uint16_t kUe1Updated = 12;
        std::vector<CapturedGrant> dlDciGrants;
        std::vector<CapturedGrant> ulDciGrants;
        uint64_t ue2NonCausalDrops = 999;
        uint64_t ue3NonCausalDrops = 0;
        uint32_t ue2UlRxPackets = 0;

        {
            EmtcNtnSimDestroyGuard simGuard;

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(3);

            // Static zenith LEO-600 Transparent (~10 ms RTT) with 20 ms margin -> kCellOffset ~ 31 ms.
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
                                                                  EmtcNtnPayloadType::TRANSPARENT,
                                                                  2.0e9,
                                                                  1.98e9,
                                                                  25,
                                                                  false);
            ntn->SetKOffsetMarginMs(20);
            ntn->SetAttribute("GnssPositionErrorStdMeters", DoubleValue(0.0));
            ntn->SetAttribute("GnssVelocityErrorStdMps", DoubleValue(0.0));
            ntn->SetAttribute("OscillatorAccuracyPpm", DoubleValue(0.0));

            helper->SetEnbAntennaGainDbi(38.0);
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
            helper->SetHarqConfiguration(8, 3, true);

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 710);
            helper->AssignStreams(ueDevs, 720);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ue1 = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            Ptr<EmtcUeNetDevice> ue2 = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(1));
            Ptr<EmtcUeNetDevice> ue3 = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(2));

            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

            kCellOffsetMs = satDev->GetPhy()->GetSib31Config().kCellOffsetMs;
            kUe3 = static_cast<uint16_t>(kCellOffsetMs + 10);

            rnti1 = ue1->GetRrc()->GetRnti();
            rnti2 = ue2->GetRrc()->GetRnti();
            rnti3 = ue3->GetRrc()->GetRnti();

            for (Ptr<EmtcUeNetDevice> u : {ue1, ue2, ue3})
            {
                u->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                satDev->GetMac()->SetUeLinkAdaptationOverride(u->GetRrc()->GetRnti(), 0, 1);
            }

            // UE 1: default K_UE_offset = 0; UE 2: subtract 10 ms; UE 3: exceed K_cell (clamp 0).
            satDev->GetMac()->SetUeKOffsetMs(rnti2, kUe2);
            satDev->GetMac()->SetUeKOffsetMs(rnti3, kUe3);

            satDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                +[](uint16_t targetRnti, uint32_t* count, Ptr<Packet> /*pkt*/, uint16_t rnti) {
                    if (rnti == targetRnti)
                    {
                        ++(*count);
                    }
                },
                rnti2,
                &ue2UlRxPackets));

            helper->GetDlChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeBoundCallback(
                    +[](std::vector<CapturedGrant>* dlOut,
                        std::vector<CapturedGrant>* ulOut,
                        Ptr<SpectrumSignalParameters> p) {
                        auto sig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                        if (!sig || sig->signalType != EmtcSignalType::DL_MPDCCH)
                        {
                            return;
                        }
                        for (const auto& msg : sig->ctrlMsgList)
                        {
                            if (!msg)
                            {
                                continue;
                            }
                            if (msg->GetMessageType() ==
                                EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
                            {
                                auto dci = DynamicCast<EmtcMpdcchDciMessage>(msg);
                                if (dci)
                                {
                                    dlOut->push_back(CapturedGrant{Simulator::Now(), dci->grant});
                                }
                            }
                            else if (msg->GetMessageType() ==
                                     EmtcControlMessage::MessageType::MPDCCH_UL_DCI)
                            {
                                auto dci = DynamicCast<EmtcMpdcchDciMessage>(msg);
                                if (dci)
                                {
                                    ulOut->push_back(CapturedGrant{Simulator::Now(), dci->grant});
                                }
                            }
                        }
                    },
                    &dlDciGrants,
                    &ulDciGrants));

            // Phase 1: DL grants at t=50 ms, UL grants via BSR at t=120 ms for all 3 UEs.
            Simulator::Schedule(MilliSeconds(50), [satDev, rnti1, rnti2, rnti3]() {
                satDev->GetRrc()->SendDlDataToRnti(rnti1, Create<Packet>(15));
                satDev->GetRrc()->SendDlDataToRnti(rnti2, Create<Packet>(15));
                satDev->GetRrc()->SendDlDataToRnti(rnti3, Create<Packet>(15));
            });
            Simulator::Schedule(MilliSeconds(120), [ue1, ue2, ue3]() {
                ue1->GetRrc()->SendUlData(Create<Packet>(15));
                ue2->GetRrc()->SendUlData(Create<Packet>(15));
                ue3->GetRrc()->SendUlData(Create<Packet>(15));
            });

            // Phase 2: Dynamically update UE 1 K_UE_offset from 0 to 12 ms at t=220 ms.
            Simulator::Schedule(MilliSeconds(220), [satDev, rnti1, kUe1Updated]() {
                satDev->GetMac()->SetUeKOffsetMs(rnti1, kUe1Updated);
            });
            Simulator::Schedule(MilliSeconds(230), [satDev, rnti1]() {
                satDev->GetRrc()->SendDlDataToRnti(rnti1, Create<Packet>(15));
            });
            Simulator::Schedule(MilliSeconds(260), [ue1]() {
                ue1->GetRrc()->SendUlData(Create<Packet>(15));
            });

            Simulator::Stop(MilliSeconds(350));
            Simulator::Run();

            ue2NonCausalDrops = ue2->GetPhy()->GetNonCausalDropCount();
            ue3NonCausalDrops = ue3->GetPhy()->GetNonCausalDropCount();
        }

        NS_TEST_ASSERT_MSG_GT_OR_EQ(kCellOffsetMs,
                                    25u,
                                    "SIB31 K_cell_offset with 20 ms margin must be >= 25 ms");

        const uint16_t expectedUe1Phase1 = kCellOffsetMs;
        const uint16_t expectedUe1Phase2 = static_cast<uint16_t>(kCellOffsetMs - kUe1Updated);
        const uint16_t expectedUe2 = static_cast<uint16_t>(kCellOffsetMs - kUe2);
        const uint16_t expectedUe3 = 0;

        auto findGrant = [](const std::vector<CapturedGrant>& grants,
                            uint16_t rnti,
                            Time minTime,
                            Time maxTime) -> std::optional<EmtcSchedulingGrant> {
            for (const auto& cg : grants)
            {
                if (cg.grant.rnti == rnti && cg.txTime >= minTime && cg.txTime < maxTime)
                {
                    return cg.grant;
                }
            }
            return std::nullopt;
        };

        // UE 1 phase 1 (K_UE_offset = 0 -> K_offset = K_cell_offset).
        auto ue1Dl1 = findGrant(dlDciGrants, rnti1, MilliSeconds(40), MilliSeconds(200));
        auto ue1Ul1 = findGrant(ulDciGrants, rnti1, MilliSeconds(110), MilliSeconds(200));
        NS_TEST_ASSERT_MSG_EQ(ue1Dl1.has_value(), true, "UE1 phase-1 DL DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(ue1Ul1.has_value(), true, "UE1 phase-1 UL DCI must be scheduled");
        NS_TEST_EXPECT_MSG_EQ(ue1Dl1->kOffsetMs,
                              expectedUe1Phase1,
                              "UE1 (K_UE=0) DL K_offset must equal K_cell_offset");
        NS_TEST_EXPECT_MSG_EQ(ue1Dl1->harqFeedbackAbsSf,
                              ue1Dl1->dataEndAbsSf + 4 + expectedUe1Phase1,
                              "UE1 (K_UE=0) DL HARQ-ACK timing must use K_cell_offset");
        NS_TEST_EXPECT_MSG_EQ(ue1Ul1->kOffsetMs,
                              expectedUe1Phase1,
                              "UE1 (K_UE=0) UL K_offset must equal K_cell_offset");
        NS_TEST_EXPECT_MSG_EQ(ue1Ul1->dataStartAbsSf,
                              ue1Ul1->mpdcchEndAbsSf + 4 + expectedUe1Phase1,
                              "UE1 (K_UE=0) UL PUSCH timing must use K_cell_offset");

        // UE 2 (K_UE_offset = 10 -> K_offset = K_cell_offset - 10, still causal).
        auto ue2Dl = findGrant(dlDciGrants, rnti2, MilliSeconds(40), MilliSeconds(200));
        auto ue2Ul = findGrant(ulDciGrants, rnti2, MilliSeconds(110), MilliSeconds(200));
        NS_TEST_ASSERT_MSG_EQ(ue2Dl.has_value(), true, "UE2 DL DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(ue2Ul.has_value(), true, "UE2 UL DCI must be scheduled");
        NS_TEST_EXPECT_MSG_EQ(ue2Dl->kOffsetMs,
                              expectedUe2,
                              "TS 36.213: DL K_offset must equal K_cell_offset - K_UE_offset");
        NS_TEST_EXPECT_MSG_EQ(ue2Dl->harqFeedbackAbsSf,
                              ue2Dl->dataEndAbsSf + 4 + expectedUe2,
                              "TS 36.213: DL HARQ-ACK timing must subtract K_UE_offset");
        NS_TEST_EXPECT_MSG_EQ(ue2Ul->kOffsetMs,
                              expectedUe2,
                              "TS 36.213: UL K_offset must equal K_cell_offset - K_UE_offset");
        NS_TEST_EXPECT_MSG_EQ(ue2Ul->dataStartAbsSf,
                              ue2Ul->mpdcchEndAbsSf + 4 + expectedUe2,
                              "TS 36.213: UL PUSCH timing must subtract K_UE_offset");
        NS_TEST_EXPECT_MSG_EQ(ue2NonCausalDrops,
                              0u,
                              "UE2 reduced K_offset (> RTT) must remain causally transmittable");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(ue2UlRxPackets,
                                    1u,
                                    "UE2 UL packet with reduced K_offset must be received at eNB");

        // UE 3 (K_UE_offset = K_cell_offset + 10 -> clamped to 0, no unsigned underflow).
        auto ue3Dl = findGrant(dlDciGrants, rnti3, MilliSeconds(40), MilliSeconds(200));
        auto ue3Ul = findGrant(ulDciGrants, rnti3, MilliSeconds(110), MilliSeconds(200));
        NS_TEST_ASSERT_MSG_EQ(ue3Dl.has_value(), true, "UE3 DL DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(ue3Ul.has_value(), true, "UE3 UL DCI must be scheduled");
        NS_TEST_EXPECT_MSG_EQ(ue3Dl->kOffsetMs,
                              expectedUe3,
                              "DL K_offset must clamp to 0 when K_UE_offset > K_cell_offset");
        NS_TEST_EXPECT_MSG_EQ(ue3Dl->harqFeedbackAbsSf,
                              ue3Dl->dataEndAbsSf + 4,
                              "Clamped K_offset=0 DL HARQ-ACK must land at dataEnd + 4");
        NS_TEST_EXPECT_MSG_EQ(ue3Ul->kOffsetMs,
                              expectedUe3,
                              "UL K_offset must clamp to 0 when K_UE_offset > K_cell_offset");
        NS_TEST_EXPECT_MSG_EQ(ue3Ul->dataStartAbsSf,
                              ue3Ul->mpdcchEndAbsSf + 4,
                              "Clamped K_offset=0 UL PUSCH must land at mpdcchEnd + 4");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ue3NonCausalDrops,
            1u,
            "Clamped K_offset=0 (< 10 ms LEO RTT) must trigger non-causal drop at UE3 PHY");

        // UE 1 phase 2 (dynamic update to K_UE_offset = 12 -> K_offset = K_cell_offset - 12).
        auto ue1Dl2 = findGrant(dlDciGrants, rnti1, MilliSeconds(225), MilliSeconds(350));
        auto ue1Ul2 = findGrant(ulDciGrants, rnti1, MilliSeconds(255), MilliSeconds(350));
        NS_TEST_ASSERT_MSG_EQ(ue1Dl2.has_value(), true, "UE1 phase-2 DL DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(ue1Ul2.has_value(), true, "UE1 phase-2 UL DCI must be scheduled");
        NS_TEST_EXPECT_MSG_EQ(ue1Dl2->kOffsetMs,
                              expectedUe1Phase2,
                              "Dynamic SetUeKOffsetMs must subtract K_UE_offset on DL grants");
        NS_TEST_EXPECT_MSG_EQ(ue1Dl2->harqFeedbackAbsSf,
                              ue1Dl2->dataEndAbsSf + 4 + expectedUe1Phase2,
                              "Dynamic SetUeKOffsetMs DL HARQ-ACK must use K_cell - K_UE");
        NS_TEST_EXPECT_MSG_EQ(ue1Ul2->kOffsetMs,
                              expectedUe1Phase2,
                              "Dynamic SetUeKOffsetMs must subtract K_UE_offset on UL grants");
        NS_TEST_EXPECT_MSG_EQ(ue1Ul2->dataStartAbsSf,
                              ue1Ul2->mpdcchEndAbsSf + 4 + expectedUe1Phase2,
                              "Dynamic SetUeKOffsetMs UL PUSCH must use K_cell - K_UE");
    }

    /**
     * @brief Part 2A: Verify SendTaCommand(+40 us) takes effect after K_mac (not before),
     *        shifts UL PUSCH and PUCCH residualTimingOffsetUs by 40 us to break eNB decoding,
     *        and a cancelling SendTaCommand(-40 us) restores 0 us timing and clean UL decoding.
     */
    void VerifyTaCommandDegradesAndRecoversAlignedLink()
    {
        std::vector<CapturedUlSig> ulSigs;
        std::vector<CapturedUlRx> ulRxs;
        uint64_t appliedBeforeKmac = 999;
        uint64_t appliedAfterPlus40 = 0;
        uint64_t appliedAfterMinus40 = 0;

        {
            EmtcNtnSimDestroyGuard simGuard;

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            // Static zenith LEO-600 Transparent: service ~2 ms + feeder 3 ms = 5 ms, K_mac = 6 ms.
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
                                                                  EmtcNtnPayloadType::TRANSPARENT,
                                                                  2.0e9,
                                                                  1.98e9,
                                                                  25,
                                                                  false);
            ntn->SetPreCompensationEnabled(true);
            ntn->SetAttribute("GnssPositionErrorStdMeters", DoubleValue(0.0));
            ntn->SetAttribute("GnssVelocityErrorStdMps", DoubleValue(0.0));
            ntn->SetAttribute("OscillatorAccuracyPpm", DoubleValue(0.0));

            helper->SetEnbAntennaGainDbi(38.0);
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 730);
            helper->AssignStreams(ueDevs, 740);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

            const uint16_t rnti = ueDev->GetRrc()->GetRnti();

            helper->GetUlChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeBoundCallback(
                    +[](std::vector<CapturedUlSig>* out, Ptr<SpectrumSignalParameters> p) {
                        auto sig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                        if (sig && (sig->signalType == EmtcSignalType::UL_PUSCH ||
                                    sig->signalType == EmtcSignalType::UL_PUCCH))
                        {
                            out->push_back(CapturedUlSig{sig->signalType,
                                                         sig->logicalSubframe,
                                                         sig->appliedPrecompFreqHz,
                                                         sig->residualFreqOffsetHz,
                                                         sig->residualTimingOffsetUs});
                        }
                    },
                    &ulSigs));

            satDev->GetPhy()->TraceConnectWithoutContext(
                "UlPhyRx",
                MakeBoundCallback(
                    +[](std::vector<CapturedUlRx>* out,
                        uint16_t /*cellId*/,
                        uint16_t rxRnti,
                        uint8_t mcs,
                        uint16_t /*reps*/,
                        double sinrDb,
                        double bler,
                        bool ok) {
                        out->push_back(CapturedUlRx{rxRnti, mcs, sinrDb, bler, ok});
                    },
                    &ulRxs));

            auto sendProbes = [ueDev, rnti](uint64_t puschSf, uint64_t pucchSf, uint8_t harqId) {
                EmtcSchedulingGrant g = MakeProbeUlGrant(rnti, puschSf, harqId);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                ueDev->GetPhy()->SendUlData(g, burst);
                if (pucchSf > 0)
                {
                    auto cqi = Create<EmtcCqiReportMessage>();
                    cqi->rnti = rnti;
                    ueDev->GetPhy()->SendUlControl(cqi, pucchSf, 1, EmtcCeMode::CE_MODE_A);
                }
            };

            // Stage A0 (t=30 ms): Baseline aligned link (m_closedLoopTaUs = 0).
            Simulator::Schedule(MilliSeconds(30), [sendProbes]() { sendProbes(60, 65, 0); });

            // Stage A1 (t=100.1 ms): SendTaCommand(+40 us); activationAbsSf = 100 + 6 + 6 = 112 ms.
            Simulator::Schedule(MilliSeconds(100) + MicroSeconds(100),
                                [satDev, rnti]() { satDev->GetMac()->SendTaCommand(rnti, 40.0); });

            // Pre-activation probe at t=108 ms (after DL RX at ~106 ms, before K_mac activation).
            Simulator::Schedule(MilliSeconds(108), [&]() {
                appliedBeforeKmac = ueDev->GetMac()->GetAppliedTaCommands();
                sendProbes(135, 0, 1);
            });

            // Post-activation probe at t=140 ms (m_closedLoopTaUs = +40 us -> exceeds CP & half symbol).
            Simulator::Schedule(MilliSeconds(140), [&]() {
                appliedAfterPlus40 = ueDev->GetMac()->GetAppliedTaCommands();
                sendProbes(170, 175, 2);
            });

            // Stage A2 (t=200.1 ms): Send cancelling TA command (-40 us); activation at ~212 ms.
            Simulator::Schedule(MilliSeconds(200) + MicroSeconds(100),
                                [satDev, rnti]() { satDev->GetMac()->SendTaCommand(rnti, -40.0); });

            // Recovery probe at t=240 ms (cumulative m_closedLoopTaUs = 0 us).
            Simulator::Schedule(MilliSeconds(240), [&]() {
                appliedAfterMinus40 = ueDev->GetMac()->GetAppliedTaCommands();
                sendProbes(270, 275, 3);
            });

            Simulator::Stop(MilliSeconds(310));
            Simulator::Run();
        }

        auto findSig = [&](EmtcSignalType type, uint64_t sf) -> std::optional<CapturedUlSig> {
            for (const auto& s : ulSigs)
            {
                if (s.signalType == type && s.logicalSubframe == sf)
                {
                    return s;
                }
            }
            return std::nullopt;
        };

        NS_TEST_EXPECT_MSG_EQ(appliedBeforeKmac,
                              0u,
                              "TA command must not activate before K_mac + 6 ms");
        NS_TEST_EXPECT_MSG_EQ(appliedAfterPlus40,
                              1u,
                              "First TA command (+40 us) must activate after K_mac + 6 ms");
        NS_TEST_EXPECT_MSG_EQ(appliedAfterMinus40,
                              2u,
                              "Second TA command (-40 us) must activate after K_mac + 6 ms");

        auto pusch0 = findSig(EmtcSignalType::UL_PUSCH, 60);
        auto pucch0 = findSig(EmtcSignalType::UL_PUCCH, 65);
        auto puschPre = findSig(EmtcSignalType::UL_PUSCH, 135);
        auto pusch40 = findSig(EmtcSignalType::UL_PUSCH, 170);
        auto pucch40 = findSig(EmtcSignalType::UL_PUCCH, 175);
        auto puschRec = findSig(EmtcSignalType::UL_PUSCH, 270);
        auto pucchRec = findSig(EmtcSignalType::UL_PUCCH, 275);

        NS_TEST_ASSERT_MSG_EQ(pusch0.has_value(), true, "Baseline PUSCH signal captured");
        NS_TEST_ASSERT_MSG_EQ(pucch0.has_value(), true, "Baseline PUCCH signal captured");
        NS_TEST_ASSERT_MSG_EQ(puschPre.has_value(), true, "Pre-K_mac PUSCH signal captured");
        NS_TEST_ASSERT_MSG_EQ(pusch40.has_value(), true, "Post-+40us PUSCH signal captured");
        NS_TEST_ASSERT_MSG_EQ(pucch40.has_value(), true, "Post-+40us PUCCH signal captured");
        NS_TEST_ASSERT_MSG_EQ(puschRec.has_value(), true, "Recovered PUSCH signal captured");
        NS_TEST_ASSERT_MSG_EQ(pucchRec.has_value(), true, "Recovered PUCCH signal captured");
        NS_TEST_ASSERT_MSG_EQ(ulRxs.size(), 4u, "Expected 4 eNB UL PUSCH decode evaluations");

        // Stage A0: Baseline 0 us residual.
        NS_TEST_EXPECT_MSG_LT(std::abs(pusch0->residualTimingOffsetUs),
                              0.5,
                              "Baseline PUSCH residual timing must be ~0 us");
        NS_TEST_EXPECT_MSG_LT(std::abs(pucch0->residualTimingOffsetUs),
                              0.5,
                              "Baseline PUCCH residual timing must be ~0 us");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[0].decodedOk, true, "Baseline UL PUSCH must decode");
        NS_TEST_EXPECT_MSG_LT(ulRxs[0].bler, 0.01, "Baseline UL PUSCH BLER < 0.01");
        const double cleanSinrDb = ulRxs[0].sinrDb;
        NS_TEST_EXPECT_MSG_GT(cleanSinrDb, 10.0, "Baseline UL PUSCH clean SINR > 10 dB");

        // Pre-K_mac: TA command not yet applied.
        NS_TEST_EXPECT_MSG_LT(std::abs(puschPre->residualTimingOffsetUs),
                              0.5,
                              "Pre-K_mac PUSCH must still have ~0 us residual timing");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[1].decodedOk, true, "Pre-K_mac UL PUSCH must still decode");

        // Stage A1: +40 us closed-loop TA applied -> 40 us residual timing & ISI failure.
        NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(pusch40->residualTimingOffsetUs),
                                  40.0,
                                  1.0,
                                  "Applied +40 us closed-loop TA must shift PUSCH residual timing");
        NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(pucch40->residualTimingOffsetUs),
                                  40.0,
                                  1.0,
                                  "Applied +40 us closed-loop TA must shift PUCCH residual timing");
        NS_TEST_EXPECT_MSG_LT(ulRxs[2].sinrDb,
                              cleanSinrDb - 20.0,
                              "+40 us closed-loop TA mismatch must collapse eNB UL SINR via ISI");
        NS_TEST_EXPECT_MSG_GT(ulRxs[2].bler, 0.99, "+40 us TA mismatch UL BLER > 0.99");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[2].decodedOk, false, "+40 us TA mismatch must fail UL decode");

        // Stage A2: -40 us cancels +40 us -> back to 0 us residual timing and clean decode.
        NS_TEST_EXPECT_MSG_LT(std::abs(puschRec->residualTimingOffsetUs),
                              0.5,
                              "Cancelling -40 us TA must restore PUSCH residual timing to ~0 us");
        NS_TEST_EXPECT_MSG_LT(std::abs(pucchRec->residualTimingOffsetUs),
                              0.5,
                              "Cancelling -40 us TA must restore PUCCH residual timing to ~0 us");
        NS_TEST_EXPECT_MSG_EQ_TOL(ulRxs[3].sinrDb,
                                  cleanSinrDb,
                                  0.5,
                                  "Cancelling -40 us TA must restore clean eNB UL SINR");
        NS_TEST_EXPECT_MSG_LT(ulRxs[3].bler, 0.01, "Recovered UL PUSCH BLER < 0.01");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[3].decodedOk, true, "Recovered UL PUSCH must decode");
    }

    /**
     * @brief Part B: Verify TS 36.213 Sec. 4.2.3 closed-loop TA sign convention:
     *        When open-loop SIB31 TA underestimates true RTT by +30.02 us (UL arrives late),
     *        a positive TA command (+30.02 us, advance UL TX) cancels the error to ~0 us and
     *        recovers UL decoding, whereas a negative net TA (-30.02 us) doubles the error.
     */
    void VerifyClosedLoopTaSignCancelsLateArrival()
    {
        const double expectedLateUs = (2.0 * 4500.0 / EMTC_SPEED_OF_LIGHT_MPS) * 1e6;
        std::vector<CapturedUlSig> ulSigs;
        std::vector<CapturedUlRx> ulRxs;

        {
            EmtcNtnSimDestroyGuard simGuard;

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);
            Ptr<Node> closerVirtualSat = CreateObject<Node>();

            // True satellite at 600 km zenith; virtual closer SIB31 ephemeris at 595.5 km (-4500 m).
            EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                       600.0,
                                                       53.0,
                                                       0.0,
                                                       0.0,
                                                       false);
            EmtcNtnHelper::InstallLeoSatelliteMobility(closerVirtualSat,
                                                       595.5,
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
            ntn->SetPreCompensationEnabled(true);
            ntn->SetAttribute("GnssPositionErrorStdMeters", DoubleValue(0.0));
            ntn->SetAttribute("GnssVelocityErrorStdMps", DoubleValue(0.0));
            ntn->SetAttribute("OscillatorAccuracyPpm", DoubleValue(0.0));

            helper->SetEnbAntennaGainDbi(38.0);
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 750);
            helper->AssignStreams(ueDevs, 760);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

            const uint16_t rnti = ueDev->GetRrc()->GetRnti();

            helper->GetUlChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeBoundCallback(
                    +[](std::vector<CapturedUlSig>* out, Ptr<SpectrumSignalParameters> p) {
                        auto sig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                        if (sig && sig->signalType == EmtcSignalType::UL_PUSCH)
                        {
                            out->push_back(CapturedUlSig{sig->signalType,
                                                         sig->logicalSubframe,
                                                         sig->appliedPrecompFreqHz,
                                                         sig->residualFreqOffsetHz,
                                                         sig->residualTimingOffsetUs});
                        }
                    },
                    &ulSigs));

            satDev->GetPhy()->TraceConnectWithoutContext(
                "UlPhyRx",
                MakeBoundCallback(
                    +[](std::vector<CapturedUlRx>* out,
                        uint16_t /*cellId*/,
                        uint16_t rxRnti,
                        uint8_t mcs,
                        uint16_t /*reps*/,
                        double sinrDb,
                        double bler,
                        bool ok) {
                        out->push_back(CapturedUlRx{rxRnti, mcs, sinrDb, bler, ok});
                    },
                    &ulRxs));

            auto sendPusch = [ueDev, rnti](uint64_t targetSf, uint8_t harqId) {
                EmtcSchedulingGrant g = MakeProbeUlGrant(rnti, targetSf, harqId);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                ueDev->GetPhy()->SendUlData(g, burst);
            };

            // At t=20 ms (after t=0 initial SIB31 RX), install SIB31 built from 595.5 km sat
            // so UE open-loop TA underestimates true RTT by +30.02 us (UL arrives 30.02 us late).
            Simulator::Schedule(MilliSeconds(20), [ntn, closerVirtualSat, ueNodes, ueDev]() {
                EmtcNtnSib31Config offsetSib31 = ntn->BuildSib31Config(
                    closerVirtualSat->GetObject<MobilityModel>(),
                    EmtcNtnModel::GetEcefPosition(ueNodes.Get(0)->GetObject<MobilityModel>()),
                    2.0e9);
                ueDev->GetPhy()->ApplySib31Config(offsetSib31);
            });

            // Stage B1 (t=30 ms): m_closedLoopTaUs = 0 -> ~30.02 us late arrival -> decode fails.
            Simulator::Schedule(MilliSeconds(30), [sendPusch]() { sendPusch(60, 0); });

            // Stage B2 (t=80.1 ms): Positive TA (+30.02 us) advances UL TX -> cancels late arrival.
            Simulator::Schedule(MilliSeconds(80) + MicroSeconds(100),
                                [satDev, rnti, expectedLateUs]() {
                                    satDev->GetMac()->SendTaCommand(rnti, expectedLateUs);
                                });
            Simulator::Schedule(MilliSeconds(110), [sendPusch]() { sendPusch(140, 1); });

            // Stage B3 (t=160.1 ms): Negative TA (-60.04 us, net -30.02 us) delays UL TX further.
            Simulator::Schedule(MilliSeconds(160) + MicroSeconds(100),
                                [satDev, rnti, expectedLateUs]() {
                                    satDev->GetMac()->SendTaCommand(rnti, -2.0 * expectedLateUs);
                                });
            Simulator::Schedule(MilliSeconds(190), [sendPusch]() { sendPusch(220, 2); });

            Simulator::Stop(MilliSeconds(260));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(ulSigs.size(), 3u, "Expected 3 PUSCH probe transmissions");
        NS_TEST_ASSERT_MSG_EQ(ulRxs.size(), 3u, "Expected 3 eNB UL PUSCH decode evaluations");

        // Stage B1: Uncorrected +30.02 us open-loop underestimate -> ISI collapse.
        NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(ulSigs[0].residualTimingOffsetUs),
                                  expectedLateUs,
                                  0.5,
                                  "Stage B1: 4.5 km closer SIB31 must leave ~30.02 us residual TA");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[0].decodedOk,
                              false,
                              "Stage B1: 30.02 us late arrival must fail UL PUSCH decode");
        NS_TEST_EXPECT_MSG_GT(ulRxs[0].bler, 0.99, "Stage B1: 30.02 us residual TA BLER > 0.99");

        // Stage B2: Positive closed-loop TA (+30.02 us) advances TX and cancels late arrival.
        NS_TEST_EXPECT_MSG_LT(
            std::abs(ulSigs[1].residualTimingOffsetUs),
            0.5,
            "Stage B2: Positive +30.02 us TA command must cancel late arrival to ~0 us");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[1].decodedOk,
                              true,
                              "Stage B2: Positive TA correction must recover UL PUSCH decoding");
        NS_TEST_EXPECT_MSG_LT(ulRxs[1].bler, 0.01, "Stage B2: Corrected UL PUSCH BLER < 0.01");
        NS_TEST_EXPECT_MSG_GT(ulRxs[1].sinrDb,
                              ulRxs[0].sinrDb + 15.0,
                              "Stage B2: Positive TA correction must improve UL SINR by > 15 dB");

        // Stage B3: Net negative closed-loop TA (-30.02 us) doubles the late arrival to ~60.04 us.
        NS_TEST_EXPECT_MSG_EQ_TOL(
            std::abs(ulSigs[2].residualTimingOffsetUs),
            2.0 * expectedLateUs,
            1.0,
            "Stage B3: Negative net TA (-30.02 us) must double residual timing error to ~60.04 us");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[2].decodedOk,
                              false,
                              "Stage B3: Wrong-sign negative TA must fail UL PUSCH decode");
        NS_TEST_EXPECT_MSG_GT(ulRxs[2].bler, 0.99, "Stage B3: Doubled timing error BLER > 0.99");
    }

    /**
     * @brief Part 3A: Verify perturbing ONLY m_sib31.satVelocityEcef at dt=0 (while live satellite
     *        mobility is unchanged) shifts appliedPrecompFreqHz and residualFreqOffsetHz across
     *        UL_PUSCH, UL_PUCCH, and UL_PRACH and collapses eNB UL decoding via OFDM ICI.
     */
    void VerifyVelocityEphemerisUsedAcrossUlChannels()
    {
        constexpr double kUlFreqHz = 1.98e9;
        constexpr double kDeltaVRadMps = 1500.0;
        const double expectedDeltaFreqHz =
            (kDeltaVRadMps / EMTC_SPEED_OF_LIGHT_MPS) * kUlFreqHz;

        auto runCase = [&](bool perturbVelocity) -> UlTripletRunResult {
            UlTripletRunResult res;
            std::vector<CapturedUlSig> sigs;
            std::vector<CapturedUlRx> rxs;

            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);

                // Moving off-zenith LEO-600 (argOfLat=6 deg) -> strong true Doppler > 15 kHz.
                EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                           600.0,
                                                           53.0,
                                                           0.0,
                                                           6.0,
                                                           true);
                EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

                Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
                Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
                Ptr<EmtcNtnModel> ntn =
                    ntnHelper->ConfigureNtnSystem(helper,
                                                  EmtcNtnScenario::NTN_RURAL,
                                                  EmtcNtnOrbitType::LEO_600,
                                                  EmtcNtnPayloadType::TRANSPARENT,
                                                  2.0e9,
                                                  kUlFreqHz,
                                                  25,
                                                  false);
                ntn->SetPreCompensationEnabled(true);
                ntn->SetAttribute("GnssPositionErrorStdMeters", DoubleValue(0.0));
                ntn->SetAttribute("GnssVelocityErrorStdMps", DoubleValue(0.0));
                ntn->SetAttribute("OscillatorAccuracyPpm", DoubleValue(0.0));

                helper->SetEnbAntennaGainDbi(38.0);
                helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 770);
                helper->AssignStreams(ueDevs, 780);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
                helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

                const uint16_t rnti = ueDev->GetRrc()->GetRnti();

                helper->GetUlChannel()->TraceConnectWithoutContext(
                    "TxSigParams",
                    MakeBoundCallback(
                        +[](std::vector<CapturedUlSig>* out, Ptr<SpectrumSignalParameters> p) {
                            auto sig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                            if (sig)
                            {
                                out->push_back(CapturedUlSig{sig->signalType,
                                                             sig->logicalSubframe,
                                                             sig->appliedPrecompFreqHz,
                                                             sig->residualFreqOffsetHz,
                                                             sig->residualTimingOffsetUs});
                            }
                        },
                        &sigs));

                satDev->GetPhy()->TraceConnectWithoutContext(
                    "UlPhyRx",
                    MakeBoundCallback(
                        +[](std::vector<CapturedUlRx>* out,
                            uint16_t /*cellId*/,
                            uint16_t rxRnti,
                            uint8_t mcs,
                            uint16_t /*reps*/,
                            double sinrDb,
                            double bler,
                            bool ok) {
                            out->push_back(CapturedUlRx{rxRnti, mcs, sinrDb, bler, ok});
                        },
                        &rxs));

                Simulator::Schedule(MilliSeconds(20), [&]() {
                    Ptr<MobilityModel> satMob = satNodes.Get(0)->GetObject<MobilityModel>();
                    Ptr<MobilityModel> ueMob = ueNodes.Get(0)->GetObject<MobilityModel>();
                    Vector satPos = EmtcNtnModel::GetEcefPosition(satMob);
                    Vector uePos = EmtcNtnModel::GetEcefPosition(ueMob);
                    Vector rel = satPos - uePos;
                    double dist = rel.GetLength();
                    Vector losUnit(rel.x / dist, rel.y / dist, rel.z / dist);

                    EmtcNtnLinkState trueLink = ntn->ComputeLinkState(satMob, ueMob, kUlFreqHz);
                    res.trueDopplerHz = trueLink.dopplerShiftHz;

                    EmtcNtnSib31Config sib31 = ntn->BuildSib31Config(satMob, uePos, 2.0e9);
                    if (perturbVelocity)
                    {
                        // Perturb ONLY SIB31 satellite velocity along LOS while live satMob is fixed.
                        sib31.satVelocityEcef = sib31.satVelocityEcef + (losUnit * kDeltaVRadMps);
                    }
                    ueDev->GetPhy()->ApplySib31Config(sib31);

                    // Transmit PRACH, PUCCH, and PUSCH at dt = 0.
                    auto prach = Create<EmtcRachPreambleMessage>();
                    prach->imsi = ueDev->GetImsi();
                    prach->preambleId = 5;
                    prach->startAbsSf = 20;
                    prach->repetitions = 1;
                    ueDev->GetPhy()->SendPrachPreamble(prach, 0);

                    auto cqi = Create<EmtcCqiReportMessage>();
                    cqi->rnti = rnti;
                    ueDev->GetPhy()->SendUlControl(cqi, 48, 1, EmtcCeMode::CE_MODE_A);

                    EmtcSchedulingGrant g = MakeProbeUlGrant(rnti, 45, 0);
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(g.tbsBytes));
                    ueDev->GetPhy()->SendUlData(g, burst);
                    res.lastPrecomp = ueDev->GetPhy()->GetLastPrecompResult();
                });

                Simulator::Stop(MilliSeconds(80));
                Simulator::Run();
            }

            for (const auto& s : sigs)
            {
                if (s.signalType == EmtcSignalType::UL_PUSCH && s.logicalSubframe == 45)
                {
                    res.pusch = s;
                }
                else if (s.signalType == EmtcSignalType::UL_PUCCH && s.logicalSubframe == 48)
                {
                    res.pucch = s;
                }
                else if (s.signalType == EmtcSignalType::UL_PRACH && s.logicalSubframe == 20)
                {
                    res.prach = s;
                }
            }
            if (!rxs.empty())
            {
                res.puschRx = rxs.front();
            }
            return res;
        };

        UlTripletRunResult accurate = runCase(false);
        UlTripletRunResult perturbed = runCase(true);

        NS_TEST_ASSERT_MSG_GT(std::abs(accurate.trueDopplerHz),
                              15000.0,
                              "Moving off-zenith LEO-600 must exhibit > 15 kHz true Doppler");
        NS_TEST_ASSERT_MSG_EQ(accurate.pusch.has_value(), true, "Accurate PUSCH captured");
        NS_TEST_ASSERT_MSG_EQ(accurate.pucch.has_value(), true, "Accurate PUCCH captured");
        NS_TEST_ASSERT_MSG_EQ(accurate.prach.has_value(), true, "Accurate PRACH captured");
        NS_TEST_ASSERT_MSG_EQ(accurate.puschRx.has_value(), true, "Accurate PUSCH RX captured");

        NS_TEST_ASSERT_MSG_EQ(perturbed.pusch.has_value(), true, "Perturbed PUSCH captured");
        NS_TEST_ASSERT_MSG_EQ(perturbed.pucch.has_value(), true, "Perturbed PUCCH captured");
        NS_TEST_ASSERT_MSG_EQ(perturbed.prach.has_value(), true, "Perturbed PRACH captured");
        NS_TEST_ASSERT_MSG_EQ(perturbed.puschRx.has_value(), true, "Perturbed PUSCH RX captured");

        // Accurate SIB31 at dt=0: pre-compensation cancels true LEO Doppler across all UL channels.
        NS_TEST_EXPECT_MSG_LT(std::abs(accurate.pusch->residualFreqOffsetHz),
                              25.0,
                              "Accurate SIB31 PUSCH residual CFO must be < 25 Hz");
        NS_TEST_EXPECT_MSG_LT(std::abs(accurate.pucch->residualFreqOffsetHz),
                              25.0,
                              "Accurate SIB31 PUCCH residual CFO must be < 25 Hz");
        NS_TEST_EXPECT_MSG_LT(std::abs(accurate.prach->residualFreqOffsetHz),
                              25.0,
                              "Accurate SIB31 PRACH residual CFO must be < 25 Hz");
        NS_TEST_EXPECT_MSG_LT(std::abs(accurate.pusch->appliedPrecompFreqHz + accurate.trueDopplerHz),
                              50.0,
                              "Accurate SIB31 precomp Doppler must cancel true LEO Doppler");
        NS_TEST_EXPECT_MSG_EQ(accurate.puschRx->decodedOk,
                              true,
                              "Accurate SIB31 UL PUSCH must decode cleanly");
        NS_TEST_EXPECT_MSG_LT(accurate.puschRx->bler, 0.01, "Accurate SIB31 UL PUSCH BLER < 0.01");

        // Perturbed sib31.satVelocityEcef (+1500 m/s radial -> ~9907 Hz Doppler error):
        // Must shift precomp & residual CFO across PUSCH, PUCCH, and PRACH (no live oracle!).
        NS_TEST_EXPECT_MSG_EQ_TOL(
            std::abs(perturbed.pusch->residualFreqOffsetHz),
            expectedDeltaFreqHz,
            100.0,
            "PUSCH must derive Doppler pre-comp from SIB31 satVelocityEcef, not live oracle");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            std::abs(perturbed.pucch->residualFreqOffsetHz),
            expectedDeltaFreqHz,
            100.0,
            "PUCCH must derive Doppler pre-comp from SIB31 satVelocityEcef, not live oracle");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            std::abs(perturbed.prach->residualFreqOffsetHz),
            expectedDeltaFreqHz,
            100.0,
            "PRACH must derive Doppler pre-comp from SIB31 satVelocityEcef, not live oracle");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            perturbed.pusch->appliedPrecompFreqHz - accurate.pusch->appliedPrecompFreqHz,
            expectedDeltaFreqHz,
            100.0,
            "PUSCH appliedPrecompFreqHz must track SIB31 satVelocityEcef change");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            std::abs(perturbed.lastPrecomp.residualFreqOffsetHz),
            expectedDeltaFreqHz,
            100.0,
            "GetLastPrecompResult() must reflect SIB31 satVelocityEcef residual CFO");
        NS_TEST_EXPECT_MSG_LT(perturbed.puschRx->sinrDb,
                              accurate.puschRx->sinrDb - 20.0,
                              "~9.9 kHz SIB31 velocity error must collapse UL SINR via OFDM ICI");
        NS_TEST_EXPECT_MSG_GT(perturbed.puschRx->bler,
                              0.99,
                              "~9.9 kHz SIB31 velocity error BLER > 0.99");
        NS_TEST_EXPECT_MSG_EQ(perturbed.puschRx->decodedOk,
                              false,
                              "~9.9 kHz SIB31 velocity error must fail UL PUSCH decoding");
    }

    /**
     * @brief Part B: Verify perturbing ONLY m_sib31.satPositionEcef for an off-reference-point UE
     *        (keeping commonTaSec, referencePointEcef, and live satMobility unchanged) produces
     *        a large residual timing error across UL_PUSCH, UL_PUCCH, and UL_PRACH and fails UL
     *        decoding, proving satPositionEcef is actively used for UE-specific TA.
     */
    void VerifyPositionEphemerisUsedForOffRefUe()
    {
        double singleRangeDiffUs = 0.0;

        auto runCase = [&](bool perturbPosition) -> UlTripletRunResult {
            UlTripletRunResult res;
            std::vector<CapturedUlSig> sigs;
            std::vector<CapturedUlRx> rxs;

            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);
                NodeContainer refNodes;
                refNodes.Create(1);
                Ptr<Node> shiftedVirtualSat = CreateObject<Node>();

                // True satellite at (0, 0, 600 km); reference point at (0, 0, 0);
                // ground UE off-reference at (0.8 deg N, 0, 0) (~89 km from nadir).
                EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                           600.0,
                                                           53.0,
                                                           0.0,
                                                           0.0,
                                                           false);
                EmtcNtnHelper::InstallLeoSatelliteMobility(shiftedVirtualSat,
                                                           600.0,
                                                           53.0,
                                                           0.0,
                                                           0.8,
                                                           false);
                EmtcNtnHelper::InstallGroundUeMobility(refNodes, 0.0, 0.0, 0.0);
                EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.8, 0.0, 0.0);

                Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
                Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
                Ptr<EmtcNtnModel> ntn =
                    ntnHelper->ConfigureNtnSystem(helper,
                                                  EmtcNtnScenario::NTN_RURAL,
                                                  EmtcNtnOrbitType::LEO_600,
                                                  EmtcNtnPayloadType::TRANSPARENT,
                                                  2.0e9,
                                                  1.98e9,
                                                  25,
                                                  false);
                ntn->SetPreCompensationEnabled(true);
                ntn->SetAttribute("GnssPositionErrorStdMeters", DoubleValue(0.0));
                ntn->SetAttribute("GnssVelocityErrorStdMps", DoubleValue(0.0));
                ntn->SetAttribute("OscillatorAccuracyPpm", DoubleValue(0.0));

                helper->SetEnbAntennaGainDbi(38.0);
                helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 790);
                helper->AssignStreams(ueDevs, 800);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
                helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

                const uint16_t rnti = ueDev->GetRrc()->GetRnti();

                helper->GetUlChannel()->TraceConnectWithoutContext(
                    "TxSigParams",
                    MakeBoundCallback(
                        +[](std::vector<CapturedUlSig>* out, Ptr<SpectrumSignalParameters> p) {
                            auto sig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                            if (sig)
                            {
                                out->push_back(CapturedUlSig{sig->signalType,
                                                             sig->logicalSubframe,
                                                             sig->appliedPrecompFreqHz,
                                                             sig->residualFreqOffsetHz,
                                                             sig->residualTimingOffsetUs});
                            }
                        },
                        &sigs));

                satDev->GetPhy()->TraceConnectWithoutContext(
                    "UlPhyRx",
                    MakeBoundCallback(
                        +[](std::vector<CapturedUlRx>* out,
                            uint16_t /*cellId*/,
                            uint16_t rxRnti,
                            uint8_t mcs,
                            uint16_t /*reps*/,
                            double sinrDb,
                            double bler,
                            bool ok) {
                            out->push_back(CapturedUlRx{rxRnti, mcs, sinrDb, bler, ok});
                        },
                        &rxs));

                Simulator::Schedule(MilliSeconds(20), [&]() {
                    Ptr<MobilityModel> satMob = satNodes.Get(0)->GetObject<MobilityModel>();
                    Ptr<MobilityModel> ueMob = ueNodes.Get(0)->GetObject<MobilityModel>();
                    Ptr<MobilityModel> refMob = refNodes.Get(0)->GetObject<MobilityModel>();
                    Ptr<MobilityModel> shiftedMob = shiftedVirtualSat->GetObject<MobilityModel>();

                    Vector trueSatPos = EmtcNtnModel::GetEcefPosition(satMob);
                    Vector shiftedSatPos = EmtcNtnModel::GetEcefPosition(shiftedMob);
                    Vector uePos = EmtcNtnModel::GetEcefPosition(ueMob);
                    Vector refPt = EmtcNtnModel::GetEcefPosition(refMob);

                    double distTrue = (trueSatPos - uePos).GetLength();
                    double distShifted = (shiftedSatPos - uePos).GetLength();
                    singleRangeDiffUs =
                        (2.0 * std::abs(distTrue - distShifted) / EMTC_SPEED_OF_LIGHT_MPS) * 1e6;

                    EmtcNtnSib31Config sib31 = ntn->BuildSib31Config(satMob, refPt, 2.0e9);
                    if (perturbPosition)
                    {
                        // Perturb ONLY satPositionEcef (leave commonTaSec and refPt intact).
                        sib31.satPositionEcef = shiftedSatPos;
                    }
                    ueDev->GetPhy()->ApplySib31Config(sib31);

                    auto prach = Create<EmtcRachPreambleMessage>();
                    prach->imsi = ueDev->GetImsi();
                    prach->preambleId = 6;
                    prach->startAbsSf = 20;
                    prach->repetitions = 1;
                    ueDev->GetPhy()->SendPrachPreamble(prach, 0);

                    auto cqi = Create<EmtcCqiReportMessage>();
                    cqi->rnti = rnti;
                    ueDev->GetPhy()->SendUlControl(cqi, 48, 1, EmtcCeMode::CE_MODE_A);

                    EmtcSchedulingGrant g = MakeProbeUlGrant(rnti, 45, 0);
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(g.tbsBytes));
                    ueDev->GetPhy()->SendUlData(g, burst);
                    res.lastPrecomp = ueDev->GetPhy()->GetLastPrecompResult();
                });

                Simulator::Stop(MilliSeconds(80));
                Simulator::Run();
            }

            for (const auto& s : sigs)
            {
                if (s.signalType == EmtcSignalType::UL_PUSCH && s.logicalSubframe == 45)
                {
                    res.pusch = s;
                }
                else if (s.signalType == EmtcSignalType::UL_PUCCH && s.logicalSubframe == 48)
                {
                    res.pucch = s;
                }
                else if (s.signalType == EmtcSignalType::UL_PRACH && s.logicalSubframe == 20)
                {
                    res.prach = s;
                }
            }
            if (!rxs.empty())
            {
                res.puschRx = rxs.front();
            }
            return res;
        };

        UlTripletRunResult accurate = runCase(false);
        UlTripletRunResult perturbed = runCase(true);

        NS_TEST_ASSERT_MSG_GT(singleRangeDiffUs,
                              35.0,
                              "89 km off-reference UE must have > 35 us differential slant-range TA");
        NS_TEST_ASSERT_MSG_EQ(accurate.pusch.has_value(), true, "Accurate off-ref PUSCH captured");
        NS_TEST_ASSERT_MSG_EQ(accurate.pucch.has_value(), true, "Accurate off-ref PUCCH captured");
        NS_TEST_ASSERT_MSG_EQ(accurate.prach.has_value(), true, "Accurate off-ref PRACH captured");
        NS_TEST_ASSERT_MSG_EQ(accurate.puschRx.has_value(), true, "Accurate off-ref RX captured");

        NS_TEST_ASSERT_MSG_EQ(perturbed.pusch.has_value(), true, "Perturbed off-ref PUSCH captured");
        NS_TEST_ASSERT_MSG_EQ(perturbed.pucch.has_value(), true, "Perturbed off-ref PUCCH captured");
        NS_TEST_ASSERT_MSG_EQ(perturbed.prach.has_value(), true, "Perturbed off-ref PRACH captured");
        NS_TEST_ASSERT_MSG_EQ(perturbed.puschRx.has_value(), true, "Perturbed off-ref RX captured");

        // Accurate SIB31: off-ref UE computes exact UE-specific TA -> ~0 us residual & clean decode.
        NS_TEST_EXPECT_MSG_LT(std::abs(accurate.pusch->residualTimingOffsetUs),
                              0.5,
                              "Accurate SIB31 off-ref PUSCH residual TA must be < 0.5 us");
        NS_TEST_EXPECT_MSG_LT(std::abs(accurate.pucch->residualTimingOffsetUs),
                              0.5,
                              "Accurate SIB31 off-ref PUCCH residual TA must be < 0.5 us");
        NS_TEST_EXPECT_MSG_LT(std::abs(accurate.prach->residualTimingOffsetUs),
                              0.5,
                              "Accurate SIB31 off-ref PRACH residual TA must be < 0.5 us");
        NS_TEST_EXPECT_MSG_EQ(accurate.puschRx->decodedOk,
                              true,
                              "Accurate SIB31 off-ref UL PUSCH must decode cleanly");
        NS_TEST_EXPECT_MSG_LT(accurate.puschRx->bler, 0.01, "Accurate off-ref UL BLER < 0.01");

        // Perturbed sib31.satPositionEcef only: residual TA must reflect shifted satellite position
        // across all 3 UL channels and collapse eNB UL decoding (proving no live oracle!).
        const double minExpectedErrUs = singleRangeDiffUs - 1.0;
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            std::abs(perturbed.pusch->residualTimingOffsetUs),
            minExpectedErrUs,
            "PUSCH must compute UE-specific TA from SIB31 satPositionEcef, not live oracle");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            std::abs(perturbed.pucch->residualTimingOffsetUs),
            minExpectedErrUs,
            "PUCCH must compute UE-specific TA from SIB31 satPositionEcef, not live oracle");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            std::abs(perturbed.prach->residualTimingOffsetUs),
            minExpectedErrUs,
            "PRACH must compute UE-specific TA from SIB31 satPositionEcef, not live oracle");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            std::abs(perturbed.lastPrecomp.residualTimingErrorUs),
            minExpectedErrUs,
            "GetLastPrecompResult() must reflect SIB31 satPositionEcef residual timing error");
        NS_TEST_EXPECT_MSG_LT(perturbed.puschRx->sinrDb,
                              accurate.puschRx->sinrDb - 20.0,
                              "Shifted SIB31 satPositionEcef must collapse UL SINR via ISI");
        NS_TEST_EXPECT_MSG_GT(perturbed.puschRx->bler,
                              0.99,
                              "Shifted SIB31 satPositionEcef UL BLER > 0.99");
        NS_TEST_EXPECT_MSG_EQ(perturbed.puschRx->decodedOk,
                              false,
                              "Shifted SIB31 satPositionEcef must fail UL PUSCH decoding");
    }

    /**
     * @brief Part C: Verify genuine ephemeris aging over 40 s on a dynamic LEO-600 Transparent
     *        orbit without SIB31 refresh degrades UL timing (> 10 us) and collapses eNB UL
     *        decoding even while T317 (60 s) is valid, and a fresh OTA SIB31 broadcast restores
     *        clean UL synchronization and decoding.
     */
    void VerifyDynamicLeoEphemerisAgingAndOtaRefresh()
    {
        std::vector<CapturedUlSig> ulSigs;
        std::vector<CapturedUlRx> ulRxs;
        bool syncedAt40s = false;
        double elevAt40s = 0.0;
        Time epochAt40p6s = Seconds(0.0);

        {
            EmtcNtnSimDestroyGuard simGuard;

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            // Dynamic LEO-600 Transparent starting at zenith (still > 60 deg elev at t=40 s).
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
                                                                  EmtcNtnPayloadType::TRANSPARENT,
                                                                  2.0e9,
                                                                  1.98e9,
                                                                  25,
                                                                  false);
            ntn->SetPreCompensationEnabled(true);
            ntn->SetUlSyncValidityDuration(Seconds(60.0));
            ntn->SetAttribute("GnssPositionErrorStdMeters", DoubleValue(0.0));
            ntn->SetAttribute("GnssVelocityErrorStdMps", DoubleValue(0.0));
            ntn->SetAttribute("OscillatorAccuracyPpm", DoubleValue(0.0));

            helper->SetEnbAntennaGainDbi(38.0);
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 830);
            helper->AssignStreams(ueDevs, 840);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(100.0));
            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(100.0));
            // Stop automatic subframe ticks so no extra SIB31 broadcasts occur during 40 s aging.
            satDev->GetPhy()->Stop();

            const uint16_t rnti = ueDev->GetRrc()->GetRnti();

            helper->GetUlChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeBoundCallback(
                    +[](std::vector<CapturedUlSig>* out, Ptr<SpectrumSignalParameters> p) {
                        auto sig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                        if (sig && sig->signalType == EmtcSignalType::UL_PUSCH)
                        {
                            out->push_back(CapturedUlSig{sig->signalType,
                                                         sig->logicalSubframe,
                                                         sig->appliedPrecompFreqHz,
                                                         sig->residualFreqOffsetHz,
                                                         sig->residualTimingOffsetUs});
                        }
                    },
                    &ulSigs));

            satDev->GetPhy()->TraceConnectWithoutContext(
                "UlPhyRx",
                MakeBoundCallback(
                    +[](std::vector<CapturedUlRx>* out,
                        uint16_t /*cellId*/,
                        uint16_t rxRnti,
                        uint8_t mcs,
                        uint16_t /*reps*/,
                        double sinrDb,
                        double bler,
                        bool ok) { out->push_back(CapturedUlRx{rxRnti, mcs, sinrDb, bler, ok}); },
                    &ulRxs));

            auto sendPusch = [ueDev, rnti](uint64_t targetSf, uint8_t harqId) {
                EmtcSchedulingGrant g = MakeProbeUlGrant(rnti, targetSf, harqId);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                ueDev->GetPhy()->SendUlData(g, burst);
            };

            // Probe 1 (t=50 ms): Fresh ephemeris from t=0.
            Simulator::Schedule(MilliSeconds(50), [sendPusch]() { sendPusch(80, 0); });

            // Probe 2 (t=40.0 s): Aged 40 s SIB31 ephemeris while T317 (60 s) is still valid.
            Simulator::Schedule(Seconds(40.0), [&]() {
                syncedAt40s = ueDev->GetPhy()->IsUlSynchronized();
                elevAt40s = ueDev->GetPhy()->GetCurrentNtnLinkState().elevationAngleDeg;
                sendPusch(40030, 1);
            });

            // Real fresh OTA SIB31 broadcast at t=40.5 s (arrives at UE at ~40.506 s).
            Simulator::Schedule(MilliSeconds(40500),
                                &EmtcEnbPhy::BroadcastSystemInfo,
                                satDev->GetPhy());

            // Probe 3 (t=40.6 s): Freshly refreshed OTA SIB31 restores clean UL timing & decode.
            Simulator::Schedule(MilliSeconds(40600), [&]() {
                epochAt40p6s = ueDev->GetPhy()->GetSib31Config().ephemerisEpoch;
                sendPusch(40630, 2);
            });

            Simulator::Stop(MilliSeconds(40800));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(syncedAt40s, true, "T317 (60 s) must still be valid at t=40 s");
        NS_TEST_EXPECT_MSG_GT(elevAt40s, 50.0, "LEO-600 satellite must remain well visible at 40 s");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(epochAt40p6s,
                                    MilliSeconds(40500),
                                    "OTA SIB31 broadcast at t=40.5 s must refresh ephemerisEpoch");
        NS_TEST_ASSERT_MSG_EQ(ulSigs.size(), 3u, "Expected 3 PUSCH aging probes");
        NS_TEST_ASSERT_MSG_EQ(ulRxs.size(), 3u, "Expected 3 eNB UL PUSCH decode evaluations");

        // Probe 1: Fresh ephemeris (dt = 0.05 s) -> clean timing & decode.
        NS_TEST_EXPECT_MSG_LT(std::abs(ulSigs[0].residualTimingOffsetUs),
                              0.5,
                              "Fresh LEO-600 ephemeris (50 ms) must have < 0.5 us residual TA");
        NS_TEST_EXPECT_MSG_LT(std::abs(ulSigs[0].residualFreqOffsetHz),
                              25.0,
                              "Fresh LEO-600 ephemeris (50 ms) must have < 25 Hz residual CFO");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[0].decodedOk, true, "Fresh ephemeris UL PUSCH must decode");
        NS_TEST_EXPECT_MSG_LT(ulRxs[0].bler, 0.01, "Fresh ephemeris UL PUSCH BLER < 0.01");

        // Probe 2: 40 s aged SIB31 ephemeris -> non-zero aging error (> 10 us) collapses UL decode.
        NS_TEST_EXPECT_MSG_GT(
            std::abs(ulSigs[1].residualTimingOffsetUs),
            10.0,
            "40 s aged LEO-600 SIB31 ephemeris must accumulate > 10 us residual TA (not 0 oracle)");
        NS_TEST_EXPECT_MSG_LT(ulRxs[1].sinrDb,
                              ulRxs[0].sinrDb - 8.0,
                              "40 s ephemeris aging must degrade eNB UL SINR by > 8 dB");
        NS_TEST_EXPECT_MSG_GT(ulRxs[1].bler, 0.5, "40 s ephemeris aging must cause UL BLER > 0.5");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[1].decodedOk,
                              false,
                              "40 s ephemeris aging must fail UL PUSCH decoding");

        // Probe 3: Fresh OTA SIB31 refresh at t=40.5 s -> recovers clean timing and UL decode.
        NS_TEST_EXPECT_MSG_LT(std::abs(ulSigs[2].residualTimingOffsetUs),
                              0.5,
                              "Fresh OTA SIB31 refresh must restore < 0.5 us residual TA");
        NS_TEST_EXPECT_MSG_LT(std::abs(ulSigs[2].residualFreqOffsetHz),
                              25.0,
                              "Fresh OTA SIB31 refresh must restore < 25 Hz residual CFO");
        NS_TEST_EXPECT_MSG_GT(ulRxs[2].sinrDb,
                              ulRxs[1].sinrDb + 8.0,
                              "Fresh OTA SIB31 refresh must recover eNB UL SINR by > 8 dB");
        NS_TEST_EXPECT_MSG_LT(ulRxs[2].bler, 0.01, "Refreshed OTA SIB31 UL BLER < 0.01");
        NS_TEST_EXPECT_MSG_EQ(ulRxs[2].decodedOk,
                              true,
                              "Fresh OTA SIB31 refresh must restore clean UL PUSCH decoding");
    }

    void DoRun() override
    {
        VerifyUeKOffsetSign();
        VerifyTaCommandDegradesAndRecoversAlignedLink();
        VerifyClosedLoopTaSignCancelsLateArrival();
        VerifyVelocityEphemerisUsedAcrossUlChannels();
        VerifyPositionEphemerisUsedForOffRefUe();
        VerifyDynamicLeoEphemerisAgingAndOtaRefresh();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify Rel-17 NTN UL HARQ feedback disabling (UL HARQ Mode B, 3GPP TR 36.763
 *        Sec. 7.3.1.2, TS 36.321 Sec. 5.4.2.1, TS 36.331 ul-HARQ-Mode-r17) eliminates full
 *        K_offset RTT stalling while preserving Mode A RTT semantics, per-process mixed
 *        Mode A/B operation, UE MAC wrapped-NDI hygiene, and eNB RX soft-buffer isolation.
 */
class EmtcNtnUlHarqFeedbackDisablingTestCase : public TestCase
{
  public:
    EmtcNtnUlHarqFeedbackDisablingTestCase()
        : TestCase("eMTC Rel-17 NTN UL HARQ feedback disabling (Mode B) without K_offset RTT stall")
    {
    }

  private:
    /**
     * @brief Build a realistic UL scheduling grant with eNB MPDCCH and K_offset-shifted PUSCH.
     *
     * @param rnti UE C-RNTI.
     * @param harqId UL HARQ process ID.
     * @param sf Current eNB scheduling subframe (MPDCCH start).
     * @param mpdcchReps MPDCCH repetition factor.
     * @param dataReps PUSCH repetition factor.
     * @param kOffsetMs Effective Rel-17 NTN K_offset in ms.
     * @param feedbackEnabled True for HARQ Mode A, false for HARQ Mode B.
     * @return Populated UL EmtcSchedulingGrant.
     */
    static EmtcSchedulingGrant MakeUlGrant(uint16_t rnti,
                                           uint8_t harqId,
                                           uint64_t sf,
                                           uint16_t mpdcchReps,
                                           uint16_t dataReps,
                                           uint16_t kOffsetMs,
                                           bool feedbackEnabled)
    {
        EmtcSchedulingGrant g;
        g.rnti = rnti;
        g.direction = EmtcDirection::UPLINK;
        g.ceMode = EmtcCeMode::CE_MODE_B;
        g.harqProcessId = harqId;
        g.mcs = 0;
        g.tbsBytes = 19;
        g.numNarrowbands = 1;
        g.numPrbs = EMTC_PRBS_PER_NARROWBAND;
        g.mpdcchRepetitions = mpdcchReps;
        g.dataRepetitions = dataReps;
        g.mpdcchStartAbsSf = sf;
        g.mpdcchEndAbsSf = sf + mpdcchReps - 1;
        g.dataStartAbsSf = g.mpdcchEndAbsSf + 4 + kOffsetMs;
        g.dataEndAbsSf = g.dataStartAbsSf + dataReps - 1;
        g.harqFeedbackAbsSf = g.dataEndAbsSf + 2;
        g.kOffsetMs = kOffsetMs;
        g.harqFeedbackEnabled = feedbackEnabled;
        return g;
    }

    /**
     * @brief Part 1: Verify EmtcHarqEntity UL Mode B releases processes without waiting for
     *        K_offset RTT, while Mode A continues to stall across GEO RTT and per-process
     *        mixed Mode A/B (ul-HARQ-Mode-r17) isolates each process cleanly.
     */
    void VerifyUlHarqEntityModeBVsModeA()
    {
        auto runUlGeoWindow = [](uint8_t numProcs, bool feedbackEnabled) {
            Ptr<EmtcHarqEntity> h = CreateObject<EmtcHarqEntity>();
            h->Configure(numProcs, 3, feedbackEnabled);

            for (uint64_t sf = 0; sf < 400; sf += 10)
            {
                h->UpdateSubframe(sf);
                auto pid = h->AllocateIdleProcess();
                if (!pid.has_value())
                {
                    h->RecordStallSubframe();
                    continue;
                }
                EmtcSchedulingGrant g =
                    MakeUlGrant(1, *pid, sf, 2, 4, 500, h->IsProcessFeedbackEnabled(*pid));
                Ptr<PacketBurst> b = CreateObject<PacketBurst>();
                b->AddPacket(Create<Packet>(1));
                h->StartNewTransmission(*pid, g, b);
            }
            return h->GetStats();
        };

        EmtcHarqStats ul8ModeA = runUlGeoWindow(8, true);
        EmtcHarqStats ul2ModeA = runUlGeoWindow(2, true);
        EmtcHarqStats ul8ModeB = runUlGeoWindow(8, false);
        EmtcHarqStats ul2ModeB = runUlGeoWindow(2, false);

        // Mode A (feedback enabled) must remain RTT-bound over 500 ms GEO K_offset.
        NS_TEST_EXPECT_MSG_EQ(ul8ModeA.newTxCount,
                              8u,
                              "UL CE Mode A (8 HARQ, Mode A) must cap at 8 in-flight TBs over GEO");
        NS_TEST_EXPECT_MSG_EQ(ul8ModeA.stallSubframes,
                              32u,
                              "UL CE Mode A (8 HARQ, Mode A) must stall 32 times over GEO window");
        NS_TEST_EXPECT_MSG_EQ(ul8ModeA.feedbackDisabledTxCount,
                              0u,
                              "UL Mode A must record 0 feedback-disabled transmissions");
        NS_TEST_EXPECT_MSG_EQ(ul2ModeA.newTxCount,
                              2u,
                              "UL CE Mode B (2 HARQ, Mode A) must cap at 2 in-flight TBs over GEO");
        NS_TEST_EXPECT_MSG_EQ(ul2ModeA.stallSubframes,
                              38u,
                              "UL CE Mode B (2 HARQ, Mode A) must stall 38 times over GEO window");

        // Mode B (Rel-17 feedback disabled) must NOT stall for GEO K_offset = 500 ms.
        NS_TEST_EXPECT_MSG_EQ(
            ul8ModeB.newTxCount,
            40u,
            "UL CE Mode A (8 HARQ, Mode B) must transmit all 40 TBs without K_offset stall");
        NS_TEST_EXPECT_MSG_EQ(ul8ModeB.stallSubframes,
                              0u,
                              "UL CE Mode A (8 HARQ, Mode B) must have zero HARQ stalls over GEO");
        NS_TEST_EXPECT_MSG_EQ(ul8ModeB.feedbackDisabledTxCount,
                              40u,
                              "UL CE Mode A (Mode B) must track all 40 feedback-disabled UL TBs");
        NS_TEST_EXPECT_MSG_EQ(
            ul2ModeB.newTxCount,
            40u,
            "UL CE Mode B (2 HARQ, Mode B) must transmit all 40 TBs without K_offset stall");
        NS_TEST_EXPECT_MSG_EQ(ul2ModeB.stallSubframes,
                              0u,
                              "UL CE Mode B (2 HARQ, Mode B) must have zero HARQ stalls over GEO");
        NS_TEST_EXPECT_MSG_EQ(ul2ModeB.feedbackDisabledTxCount,
                              40u,
                              "UL CE Mode B (Mode B) must track all 40 feedback-disabled UL TBs");

        // Tight release-timing and NDI-toggle verification on a 1-process UL Mode B entity
        // (must not impose K_offset or terrestrial +4 PUSCH offset on Mode B reuse).
        {
            Ptr<EmtcHarqEntity> h1 = CreateObject<EmtcHarqEntity>();
            h1->Configure(1, 3, false);

            Ptr<PacketBurst> b = CreateObject<PacketBurst>();
            b->AddPacket(Create<Packet>(1));

            // 1-rep MPDCCH / 1-rep PUSCH at sf=0 with GEO K_offset=500 -> PUSCH at sf=504.
            EmtcSchedulingGrant g0 = MakeUlGrant(1, 0, 0, 1, 1, 500, false);
            h1->StartNewTransmission(0, g0, b);
            const bool ndi0 = h1->GetTxProcess(0).ndi;

            h1->UpdateSubframe(1);
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(h1->GetTxProcess(0).state),
                static_cast<uint32_t>(EmtcHarqTxState::IDLE),
                "1-rep UL Mode B process must release to IDLE by sf=1 (no K_offset or +4 stall)");
            NS_TEST_EXPECT_MSG_EQ(h1->AllocateIdleProcess().has_value(),
                                  true,
                                  "1-rep UL Mode B process must be reallocatable at sf=1");

            EmtcSchedulingGrant g1 = MakeUlGrant(1, 0, 1, 1, 1, 500, false);
            h1->StartNewTransmission(0, g1, b);
            const bool ndi1 = h1->GetTxProcess(0).ndi;
            NS_TEST_EXPECT_MSG_NE(ndi1,
                                  ndi0,
                                  "Consecutive UL Mode B reuse of process 0 must toggle NDI");

            // 2-rep MPDCCH / 4-rep PUSCH at sf=10 with GEO K_offset=500 -> PUSCH [515, 518].
            h1->UpdateSubframe(10);
            EmtcSchedulingGrant g2 = MakeUlGrant(1, 0, 10, 2, 4, 500, false);
            h1->StartNewTransmission(0, g2, b);
            const bool ndi2 = h1->GetTxProcess(0).ndi;
            NS_TEST_EXPECT_MSG_NE(ndi2, ndi1, "Second UL Mode B reuse must toggle NDI again");

            h1->UpdateSubframe(14);
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(h1->GetTxProcess(0).state),
                static_cast<uint32_t>(EmtcHarqTxState::IDLE),
                "4-rep UL Mode B process must release by sf=14 without waiting for K_offset");
        }

        // Per-process mixed ul-HARQ-Mode-r17: Process 0 = Mode A, Process 1 = Mode B.
        {
            Ptr<EmtcHarqEntity> mixed = CreateObject<EmtcHarqEntity>();
            mixed->Configure(2, 3, true);
            mixed->SetProcessFeedbackEnabled(1, false);

            uint32_t proc0Tx = 0;
            uint32_t proc1Tx = 0;
            for (uint64_t sf = 0; sf < 200; sf += 10)
            {
                mixed->UpdateSubframe(sf);
                auto pid = mixed->AllocateIdleProcess();
                if (!pid.has_value())
                {
                    mixed->RecordStallSubframe();
                    continue;
                }
                if (*pid == 0)
                {
                    ++proc0Tx;
                }
                else
                {
                    ++proc1Tx;
                }
                EmtcSchedulingGrant g =
                    MakeUlGrant(1, *pid, sf, 2, 4, 500, mixed->IsProcessFeedbackEnabled(*pid));
                Ptr<PacketBurst> b = CreateObject<PacketBurst>();
                b->AddPacket(Create<Packet>(1));
                mixed->StartNewTransmission(*pid, g, b);
            }

            EmtcHarqStats mixStats = mixed->GetStats();
            NS_TEST_EXPECT_MSG_EQ(proc0Tx,
                                  1u,
                                  "Mixed ul-HARQ-Mode-r17: Mode A proc 0 stays bound to GEO RTT");
            NS_TEST_EXPECT_MSG_EQ(proc1Tx,
                                  19u,
                                  "Mixed ul-HARQ-Mode-r17: Mode B proc 1 pipelines remaining TBs");
            NS_TEST_EXPECT_MSG_EQ(mixStats.newTxCount,
                                  20u,
                                  "Mixed Mode A/B must complete all 20 UL TX opportunities");
            NS_TEST_EXPECT_MSG_EQ(mixStats.feedbackDisabledTxCount,
                                  19u,
                                  "Mixed Mode A/B must count 19 feedback-disabled UL TBs");
            NS_TEST_EXPECT_MSG_EQ(mixStats.stallSubframes,
                                  0u,
                                  "Mixed Mode A/B must incur zero stalls while Mode B proc 1 runs");

            mixed->UpdateSubframe(200);
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(mixed->GetTxProcess(0).state),
                                  static_cast<uint32_t>(EmtcHarqTxState::TRANSMITTING),
                                  "Mode A proc 0 must still await GEO PUSCH arrival at sf=200");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(mixed->GetTxProcess(1).state),
                                  static_cast<uint32_t>(EmtcHarqTxState::IDLE),
                                  "Mode B proc 1 must already be IDLE at sf=200");

            // Spurious/late NACK delivered to Mode B proc 1 while active must be ignored.
            EmtcSchedulingGrant gModeB = MakeUlGrant(1, 1, 200, 2, 4, 500, false);
            Ptr<PacketBurst> bModeB = CreateObject<PacketBurst>();
            bModeB->AddPacket(Create<Packet>(1));
            mixed->StartNewTransmission(1, gModeB, bModeB);
            mixed->ReceiveFeedback(1, false);
            NS_TEST_EXPECT_MSG_EQ(mixed->GetStats().nackCount,
                                  0u,
                                  "Mode B process must ignore late/spurious HARQ NACK feedback");
            NS_TEST_EXPECT_MSG_EQ(mixed->GetPendingRetxProcess().has_value(),
                                  false,
                                  "Mode B process must never enter RETX_REQUIRED on late NACK");

            // Mode A proc 0 finishes PUSCH at sf=508 -> enters AWAITING_FEEDBACK at sf=509 -> NACK.
            mixed->UpdateSubframe(509);
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(mixed->GetTxProcess(0).state),
                                  static_cast<uint32_t>(EmtcHarqTxState::AWAITING_FEEDBACK),
                                  "Mode A proc 0 must transition to AWAITING_FEEDBACK at sf=509");
            mixed->ReceiveFeedback(0, false);
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(mixed->GetTxProcess(0).state),
                                  static_cast<uint32_t>(EmtcHarqTxState::RETX_REQUIRED),
                                  "Mode A proc 0 must enter RETX_REQUIRED upon NACK");
            NS_TEST_EXPECT_MSG_EQ(mixed->GetStats().nackCount,
                                  1u,
                                  "Mode A proc 0 NACK must be counted");
        }
    }

    /**
     * @brief Part 2: Verify EmtcScheduler pipelines UL Mode B grants over a 400 ms GEO window
     *        (K_offset = 500 ms) with zero HARQ stalls across CE Mode B (2 HARQ) FD-FDD/HD-FDD
     *        and CE Mode A (8 HARQ) FD-FDD, while preserving Mode A stalling caps.
     */
    void VerifySchedulerGeoUlModeBPipelining()
    {
        auto runGeoSchedWindow = [&](EmtcCeMode ceMode,
                                     EmtcDuplexMode duplex,
                                     uint8_t numHarq,
                                     uint16_t fixedReps,
                                     bool feedbackEnabled,
                                     std::vector<EmtcSchedulingGrant>& outGrants) {
            outGrants.clear();
            Ptr<EmtcRrScheduler> sched = CreateObject<EmtcRrScheduler>();
            sched->ConfigureCell(25, 256, 8);

            EmtcSchedulerUeInfo ue;
            ue.rnti = 1;
            ue.ueCategory = EmtcUeCategory::CAT_M1;
            ue.duplexMode = duplex;
            ue.ceMode = ceMode;
            ue.ceLevel =
                (ceMode == EmtcCeMode::CE_MODE_B) ? EmtcCeLevel::CE_LEVEL_2 : EmtcCeLevel::CE_LEVEL_0;
            ue.dlBufferBytes = 0;
            ue.ulBufferBytes = 100000;
            ue.isUlSynced = true;
            ue.kOffsetMs = 500;
            ue.oneWayPropDelayMs = 244.0;
            ue.fixedMcs = 0;
            ue.fixedReps = fixedReps;
            ue.dlHarq = CreateObject<EmtcHarqEntity>();
            ue.dlHarq->Configure(numHarq, 3, feedbackEnabled);
            ue.ulHarq = CreateObject<EmtcHarqEntity>();
            ue.ulHarq->Configure(numHarq, 3, feedbackEnabled);

            std::map<uint16_t, EmtcSchedulerUeInfo> ues;
            ues.emplace(1, ue);

            for (uint64_t sf = 0; sf < 400; ++sf)
            {
                ues[1].dlHarq->UpdateSubframe(sf);
                ues[1].ulHarq->UpdateSubframe(sf);

                std::vector<EmtcSchedulingGrant> dlGrants;
                std::vector<EmtcSchedulingGrant> ulGrants;
                sched->ScheduleSubframe(sf, ues, dlGrants, ulGrants);

                for (const auto& g : ulGrants)
                {
                    Ptr<PacketBurst> placeholder = CreateObject<PacketBurst>();
                    placeholder->AddPacket(Create<Packet>(1));
                    ues[1].ulHarq->StartNewTransmission(g.harqProcessId, g, placeholder);

                    EmtcSchedulingGrant finalGrant = g;
                    finalGrant.ndi = ues[1].ulHarq->GetTxProcess(g.harqProcessId).ndi;
                    outGrants.push_back(finalGrant);
                }
            }
            return ues[1].ulHarq->GetStats();
        };

        // 2A. GEO CE Mode B (2 HARQ), FD-FDD, R=4 (mpdcch=2), Mode B -> 100 pipelined UL grants.
        {
            std::vector<EmtcSchedulingGrant> grants;
            EmtcHarqStats stats = runGeoSchedWindow(EmtcCeMode::CE_MODE_B,
                                                    EmtcDuplexMode::FD_FDD,
                                                    2,
                                                    4,
                                                    false,
                                                    grants);
            NS_TEST_EXPECT_MSG_EQ(
                grants.size(),
                100u,
                "GEO CE Mode B (2 HARQ) FD-FDD R=4 Mode B must schedule 100 UL grants in 400 ms");
            NS_TEST_EXPECT_MSG_EQ(stats.stallSubframes,
                                  0u,
                                  "GEO CE Mode B FD-FDD Mode B must have zero HARQ stalls");
            NS_TEST_EXPECT_MSG_EQ(stats.feedbackDisabledTxCount,
                                  100u,
                                  "All 100 GEO CE Mode B UL grants must be feedback-disabled");

            std::map<uint8_t, bool> lastNdiByPid;
            uint64_t prevPuschEnd = 0;
            bool hasPrev = false;
            for (const auto& g : grants)
            {
                NS_TEST_EXPECT_MSG_EQ(g.harqFeedbackEnabled,
                                      false,
                                      "UL Mode B grant must carry harqFeedbackEnabled=false");
                NS_TEST_EXPECT_MSG_EQ(g.dataStartAbsSf,
                                      g.mpdcchEndAbsSf + 4 + 500,
                                      "UL Mode B grant must still honor K_offset PUSCH timing");
                if (hasPrev)
                {
                    NS_TEST_EXPECT_MSG_GT(g.dataStartAbsSf,
                                          prevPuschEnd,
                                          "Pipelined UL Mode B PUSCH bundles must not overlap");
                }
                prevPuschEnd = g.dataEndAbsSf;
                hasPrev = true;

                auto it = lastNdiByPid.find(g.harqProcessId);
                if (it != lastNdiByPid.end())
                {
                    NS_TEST_EXPECT_MSG_NE(g.ndi,
                                          it->second,
                                          "Reusing a UL Mode B HARQ process must toggle NDI");
                }
                lastNdiByPid[g.harqProcessId] = g.ndi;
            }
        }

        // 2B. GEO CE Mode B (2 HARQ), HD-FDD, R=4, Mode B -> pipelines well past 2 HARQ procs
        //     with zero HARQ stalls while preserving HD-FDD Type B 1-sf DL/UL guard.
        {
            std::vector<EmtcSchedulingGrant> grants;
            EmtcHarqStats stats = runGeoSchedWindow(EmtcCeMode::CE_MODE_B,
                                                    EmtcDuplexMode::HD_FDD,
                                                    2,
                                                    4,
                                                    false,
                                                    grants);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                grants.size(),
                30u,
                "GEO CE Mode B (2 HARQ) HD-FDD R=4 Mode B must pipeline >= 30 grants in 400 ms");
            NS_TEST_EXPECT_MSG_EQ(stats.stallSubframes,
                                  0u,
                                  "GEO CE Mode B HD-FDD Mode B must incur zero HARQ stalls");

            std::vector<std::pair<uint64_t, uint64_t>> ueDlWindows;
            std::vector<std::pair<uint64_t, uint64_t>> ueUlWindows;
            for (const auto& g : grants)
            {
                ueDlWindows.emplace_back(g.mpdcchStartAbsSf + 244, g.mpdcchEndAbsSf + 244);
                ueUlWindows.emplace_back(g.dataStartAbsSf - 244, g.dataEndAbsSf - 244);
            }
            for (const auto& dl : ueDlWindows)
            {
                for (const auto& ul : ueUlWindows)
                {
                    bool violatesGuard = !(dl.second + 1 < ul.first || ul.second + 1 < dl.first);
                    NS_TEST_EXPECT_MSG_EQ(
                        violatesGuard,
                        false,
                        "HD-FDD Mode B pipelining must preserve 1-sf UE-local DL/UL guard");
                }
            }
        }

        // 2C. GEO CE Mode A (8 HARQ), FD-FDD, R=1, Mode B -> 400 back-to-back grants, 0 stalls.
        {
            std::vector<EmtcSchedulingGrant> grants;
            EmtcHarqStats stats = runGeoSchedWindow(EmtcCeMode::CE_MODE_A,
                                                    EmtcDuplexMode::FD_FDD,
                                                    8,
                                                    1,
                                                    false,
                                                    grants);
            NS_TEST_EXPECT_MSG_EQ(
                grants.size(),
                400u,
                "GEO CE Mode A (8 HARQ) FD-FDD R=1 Mode B must schedule 400 UL grants in 400 ms");
            NS_TEST_EXPECT_MSG_EQ(stats.stallSubframes,
                                  0u,
                                  "GEO CE Mode A FD-FDD Mode B must have zero HARQ stalls");
        }

        // 2D. Regression controls: Mode A (feedbackEnabled=true) must still cap at 2 and 8.
        {
            std::vector<EmtcSchedulingGrant> grantsModeB;
            EmtcHarqStats statsModeB = runGeoSchedWindow(EmtcCeMode::CE_MODE_B,
                                                         EmtcDuplexMode::FD_FDD,
                                                         2,
                                                         4,
                                                         true,
                                                         grantsModeB);
            NS_TEST_EXPECT_MSG_EQ(grantsModeB.size(),
                                  2u,
                                  "GEO CE Mode B with Mode A enabled must still cap at 2 grants");
            NS_TEST_EXPECT_MSG_GT(statsModeB.stallSubframes,
                                  300u,
                                  "GEO CE Mode B with Mode A enabled must still stall over RTT");

            std::vector<EmtcSchedulingGrant> grantsModeA;
            EmtcHarqStats statsModeA = runGeoSchedWindow(EmtcCeMode::CE_MODE_A,
                                                         EmtcDuplexMode::FD_FDD,
                                                         8,
                                                         1,
                                                         true,
                                                         grantsModeA);
            NS_TEST_EXPECT_MSG_EQ(grantsModeA.size(),
                                  8u,
                                  "GEO CE Mode A with Mode A enabled must still cap at 8 grants");
            NS_TEST_EXPECT_MSG_GT(statsModeA.stallSubframes,
                                  300u,
                                  "GEO CE Mode A with Mode A enabled must still stall over RTT");
        }
    }

    /**
     * @brief Part 3: Verify TS 36.321 Sec. 5.4.2.1 UE MAC wrapped-NDI non-retransmission under
     *        UL HARQ Mode B and eNB UL RX soft-buffer isolation (no cross-TB combining in Mode B,
     *        while preserving Mode A retransmission and Chase combining).
     */
    void VerifyUeMacAndEnbRxModeBHygiene()
    {
        // 3A. UE MAC must treat every Mode B UL grant as a new TB (never retransmit a stale
        //     buffered TB on wrapped 1-bit NDI after a missed UL DCI), while Mode A still retxs.
        std::vector<uint32_t> rxSduSizes;
        uint32_t puschBeforeEmptyModeB = 0;
        uint32_t puschAfterEmptyModeB = 0;
        uint32_t puschAfterModeANew = 0;
        uint32_t puschAfterModeARetx = 0;
        uint32_t ueUlBufAfterDci3 = 999;

        {
            EmtcNtnSimDestroyGuard simGuard;

            NodeContainer enbNodes;
            enbNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            MobilityHelper mob;
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(enbNodes);
            mob.Install(ueNodes);
            enbNodes.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(0.0, 0.0, 15.0));
            ueNodes.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(100.0, 0.0, 1.5));

            Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
            helper->SetHarqConfiguration(8, 3, false);

            NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(enbDevs, 910);
            helper->AssignStreams(ueDevs, 920);

            Ptr<EmtcEnbNetDevice> enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            enbDev->GetPhy()->Stop();

            uint16_t rnti = ueDev->GetRrc()->GetRnti();

            enbDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                +[](std::vector<uint32_t>* out, Ptr<Packet> p, uint16_t /*rxRnti*/) {
                    if (p)
                    {
                        out->push_back(p->GetSize());
                    }
                },
                &rxSduSizes));

            uint32_t totalUlPusch = 0;
            enbDev->GetPhy()->TraceConnectWithoutContext(
                "UlPhyRx",
                MakeBoundCallback(
                    +[](uint32_t* count,
                        uint16_t /*cellId*/,
                        uint16_t /*rxRnti*/,
                        uint8_t /*mcs*/,
                        uint16_t /*reps*/,
                        double /*sinrDb*/,
                        double /*bler*/,
                        bool /*ok*/) { ++(*count); },
                    &totalUlPusch));

            // Enqueue SDU #1 (9 B) and SDU #2 (8 B); each fits in 19 B TBS (10 B RLC hdr + payload).
            ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(Create<Packet>(9));
            ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(Create<Packet>(8));

            auto scheduleDci = [enbDev, rnti](uint8_t harqId,
                                              bool ndi,
                                              uint64_t mpdcchSf,
                                              uint64_t puschSf,
                                              bool fbEnabled) {
                EmtcSchedulingGrant g;
                g.rnti = rnti;
                g.direction = EmtcDirection::UPLINK;
                g.ceMode = EmtcCeMode::CE_MODE_A;
                g.harqProcessId = harqId;
                g.ndi = ndi;
                g.mcs = 0;
                g.tbsBytes = 19;
                g.startNarrowband = 0;
                g.mpdcchStartNarrowband = 0;
                g.numNarrowbands = 1;
                g.numPrbs = EMTC_PRBS_PER_NARROWBAND;
                g.mpdcchRepetitions = 1;
                g.dataRepetitions = 1;
                g.mpdcchStartAbsSf = mpdcchSf;
                g.mpdcchEndAbsSf = mpdcchSf;
                g.dataStartAbsSf = puschSf;
                g.dataEndAbsSf = puschSf;
                g.harqFeedbackAbsSf = puschSf + 2;
                g.harqFeedbackEnabled = fbEnabled;

                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::UPLINK);
                dci->grant = g;
                enbDev->GetPhy()->SendMpdcchDci(dci);
            };

            // DCI #1 (Mode B, harq=0, ndi=false): delivers SDU #1 (9 B).
            scheduleDci(0, false, 10, 15, false);
            // DCI #2 (Mode B, harq=0, ndi=true) is lost on MPDCCH (not sent).
            // DCI #3 (Mode B, harq=0, ndi=false -- wrapped 1-bit NDI): must transmit SDU #2 (8 B).
            scheduleDci(0, false, 30, 35, false);
            Simulator::Schedule(MilliSeconds(45), [&]() {
                ueUlBufAfterDci3 = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                puschBeforeEmptyModeB = totalUlPusch;
            });

            // DCI #4 (Mode B, harq=0, ndi=false) with empty RLC: must NOT retransmit stale TB.
            scheduleDci(0, false, 50, 55, false);
            Simulator::Schedule(MilliSeconds(62), [&]() {
                puschAfterEmptyModeB = totalUlPusch;
                ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(Create<Packet>(7));
            });

            // Control check: Mode A (harq=1, feedbackEnabled=true) must still retransmit on same NDI.
            scheduleDci(1, false, 70, 75, true);
            Simulator::Schedule(MilliSeconds(82), [&]() { puschAfterModeANew = totalUlPusch; });
            scheduleDci(1, false, 90, 95, true);
            Simulator::Schedule(MilliSeconds(102), [&]() { puschAfterModeARetx = totalUlPusch; });

            Simulator::Stop(MilliSeconds(110));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(ueUlBufAfterDci3,
                              0u,
                              "Wrapped-NDI Mode B UL DCI must drain SDU #2 instead of retxing SDU #1");
        NS_TEST_EXPECT_MSG_EQ(rxSduSizes.size(),
                              3u,
                              "Expected SDU #1 (9 B), SDU #2 (8 B), and Mode A SDU #3 (7 B)");
        if (rxSduSizes.size() == 3u)
        {
            NS_TEST_EXPECT_MSG_EQ(rxSduSizes[0],
                                  9u,
                                  "First Mode B UL DCI must deliver SDU #1 (9 B)");
            NS_TEST_EXPECT_MSG_EQ(
                rxSduSizes[1],
                8u,
                "Wrapped-NDI Mode B UL DCI after lost DCI must deliver fresh SDU #2 (8 B)");
            NS_TEST_EXPECT_MSG_EQ(rxSduSizes[2], 7u, "Mode A UL DCI must deliver SDU #3 (7 B)");
        }
        NS_TEST_EXPECT_MSG_EQ(puschBeforeEmptyModeB, 2u, "Two Mode B UL PUSCH TBs before empty DCI");
        NS_TEST_EXPECT_MSG_EQ(
            puschAfterEmptyModeB,
            puschBeforeEmptyModeB,
            "Mode B UL DCI with empty RLC and matching NDI must not retransmit stale TB");
        NS_TEST_EXPECT_MSG_EQ(puschAfterModeANew,
                              puschAfterEmptyModeB + 1u,
                              "Mode A initial UL grant must send one PUSCH");
        NS_TEST_EXPECT_MSG_EQ(puschAfterModeARetx,
                              puschAfterModeANew + 1u,
                              "Mode A untoggled-NDI UL grant must still retransmit buffered TB");

        // 3B. eNB UL RX soft-buffer isolation: failed Mode B TB must NOT soft-combine with a later
        //     unrelated Mode B TB sharing the same wrapped 1-bit NDI, whereas Mode A combines.
        struct CapturedUlRx
        {
            double sinrDb{0.0};
            double bler{0.0};
            bool ok{false};
        };

        auto runSoftBufferProbe = [](bool feedbackEnabled,
                                     std::vector<CapturedUlRx>& outRxs,
                                     EmtcHarqStats& outStats) {
            outRxs.clear();
            EmtcNtnSimDestroyGuard simGuard;

            NodeContainer enbNodes;
            enbNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            MobilityHelper mob;
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(enbNodes);
            mob.Install(ueNodes);
            enbNodes.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(0.0, 0.0, 15.0));
            ueNodes.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(100.0, 0.0, 1.5));

            Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
            helper->SetEnbAntennaGainDbi(0.0);
            helper->SetUeAntennaGainDbi(0.0);
            helper->SetExtraChannelLossDb(28.0); // ~ -3 dB UL SINR -> deterministic MCS 9 failure
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
            helper->SetHarqConfiguration(8, 3, feedbackEnabled);

            NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(enbDevs, 930);
            helper->AssignStreams(ueDevs, 940);

            Ptr<EmtcEnbNetDevice> enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            enbDev->GetPhy()->Stop();

            uint16_t rnti = ueDev->GetRrc()->GetRnti();

            enbDev->GetPhy()->TraceConnectWithoutContext(
                "UlPhyRx",
                MakeBoundCallback(
                    +[](std::vector<CapturedUlRx>* out,
                        uint16_t /*cellId*/,
                        uint16_t /*rxRnti*/,
                        uint8_t /*mcs*/,
                        uint16_t /*reps*/,
                        double sinrDb,
                        double bler,
                        bool ok) { out->push_back(CapturedUlRx{sinrDb, bler, ok}); },
                    &outRxs));

            auto sendProbePusch = [ueDev, rnti, feedbackEnabled](uint64_t targetSf) {
                EmtcSchedulingGrant g;
                g.rnti = rnti;
                g.direction = EmtcDirection::UPLINK;
                g.ceMode = EmtcCeMode::CE_MODE_A;
                g.harqProcessId = 0;
                g.ndi = false;
                g.mcs = 9;
                g.tbsBytes = 117;
                g.startNarrowband = 0;
                g.numNarrowbands = 1;
                g.numPrbs = EMTC_PRBS_PER_NARROWBAND;
                g.dataRepetitions = 1;
                g.dataStartAbsSf = targetSf;
                g.dataEndAbsSf = targetSf;
                g.harqFeedbackEnabled = feedbackEnabled;

                Ptr<PacketBurst> b = CreateObject<PacketBurst>();
                b->AddPacket(Create<Packet>(g.tbsBytes));
                ueDev->GetPhy()->SendUlData(g, b);
            };

            Simulator::Schedule(MilliSeconds(10), [sendProbePusch]() { sendProbePusch(20); });
            Simulator::Schedule(MilliSeconds(30), [sendProbePusch]() { sendProbePusch(40); });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            outStats = enbDev->GetMac()->GetUeUlHarqStats(rnti);
        };

        std::vector<CapturedUlRx> modeBRxs;
        EmtcHarqStats modeBStats;
        runSoftBufferProbe(false, modeBRxs, modeBStats);

        NS_TEST_EXPECT_MSG_EQ(modeBRxs.size(), 2u, "Expected 2 Mode B UL PUSCH probes at eNB PHY");
        if (modeBRxs.size() == 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(modeBRxs[0].ok,
                                  false,
                                  "First low-SINR Mode B PUSCH must fail decode");
            NS_TEST_EXPECT_MSG_EQ(modeBRxs[1].ok,
                                  false,
                                  "Second low-SINR Mode B PUSCH must also fail decode");
            NS_TEST_EXPECT_MSG_LT(
                std::abs(modeBRxs[1].sinrDb - modeBRxs[0].sinrDb),
                0.1,
                "Failed Mode B UL TB must not soft-combine into a subsequent wrapped-NDI Mode B TB");
        }
        NS_TEST_EXPECT_MSG_EQ(modeBStats.nackCount,
                              0u,
                              "Failed Mode B UL TB must not trigger HARQ NACK");
        NS_TEST_EXPECT_MSG_EQ(modeBStats.retxCount,
                              0u,
                              "Failed Mode B UL TB must not trigger HARQ retransmission");

        std::vector<CapturedUlRx> modeARxs;
        EmtcHarqStats modeAStats;
        runSoftBufferProbe(true, modeARxs, modeAStats);

        NS_TEST_EXPECT_MSG_EQ(modeARxs.size(), 2u, "Expected 2 Mode A UL PUSCH probes at eNB PHY");
        if (modeARxs.size() == 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(modeARxs[0].ok,
                                  false,
                                  "First low-SINR Mode A PUSCH must fail decode");
            NS_TEST_EXPECT_MSG_GT(
                modeARxs[1].sinrDb,
                modeARxs[0].sinrDb + 2.5,
                "Mode A untoggled-NDI retransmission must preserve Chase soft combining");
        }
    }

    /**
     * @brief Part 4: Full-stack GEO Transparent and LEO-600 Transparent NTN end-to-end tests
     *        verifying pipelined UL Mode B scheduling and data delivery without K_offset RTT
     *        stalling (both via SetHarqConfiguration and dynamic SetUeHarqFeedbackEnabled, in
     *        FD-FDD and HD-FDD, including multi-packet IPv4 UDP delivery within 4.0 s over GEO).
     */
    void VerifyGeoAndLeoFullStackUlModeBDelivery()
    {
        // Helper for GEO/LEO full-stack UL burst delivery with mid-RTT snapshot check.
        auto runNtnUlBurstCase = [&](EmtcNtnOrbitType orbit,
                                     EmtcCeMode ceMode,
                                     bool configureDisabledAtAttach,
                                     uint32_t numSdus,
                                     uint32_t snapshotMs,
                                     uint32_t stopMs,
                                     uint32_t maxHarqIds,
                                     const std::string& label) {
            EmtcHarqStats snapshotStats;
            EmtcHarqStats finalStats;
            std::set<uint8_t> ulHarqIds;
            uint32_t ulRxPackets = 0;
            uint64_t ulRxBytes = 0;

            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);

                if (orbit == EmtcNtnOrbitType::GEO)
                {
                    EmtcNtnHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 0.0, 0.0, 35786.0);
                }
                else
                {
                    EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                               600.0,
                                                               53.0,
                                                               0.0,
                                                               0.0,
                                                               false);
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
                helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
                if (configureDisabledAtAttach)
                {
                    helper->SetHarqConfiguration((ceMode == EmtcCeMode::CE_MODE_B) ? 2 : 8,
                                                 3,
                                                 false);
                }

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 950);
                helper->AssignStreams(ueDevs, 960);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                EmtcCeLevel ceLevel = (ceMode == EmtcCeMode::CE_MODE_B) ? EmtcCeLevel::CE_LEVEL_2
                                                                        : EmtcCeLevel::CE_LEVEL_0;
                helper->Attach(ueDevs, satDev, ceMode, ceLevel);

                uint16_t rnti = ueDev->GetRrc()->GetRnti();
                satDev->GetMac()->SetUeLinkAdaptationOverride(rnti, 0, 4);
                if (!configureDisabledAtAttach)
                {
                    satDev->GetMac()->SetUeHarqFeedbackEnabled(rnti, false);
                }

                satDev->GetMac()->TraceConnectWithoutContext(
                    "Scheduling",
                    MakeBoundCallback(
                        +[](std::set<uint8_t>* outIds,
                            uint64_t /*absSf*/,
                            uint16_t /*rxRnti*/,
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
                        &ulHarqIds));

                satDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* rxPkts, uint64_t* rxBytes, Ptr<Packet> p, uint16_t /*rxRnti*/) {
                        if (p)
                        {
                            ++(*rxPkts);
                            *rxBytes += p->GetSize();
                        }
                    },
                    &ulRxPackets,
                    &ulRxBytes));

                // Enqueue numSdus x 9 B SDUs at t=30 ms (each SDU + 10 B RLC hdr = 19 B exact TBS)
                // and emit a single BSR so all numSdus UL grants pipeline in one RTT wave.
                Simulator::Schedule(MilliSeconds(30), [ueDev, numSdus]() {
                    for (uint32_t i = 0; i < numSdus; ++i)
                    {
                        ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(Create<Packet>(9));
                    }
                    ueDev->GetMac()->NotifyUlDataQueued();
                });

                if (snapshotMs > 0)
                {
                    Simulator::Schedule(MilliSeconds(snapshotMs), [&]() {
                        snapshotStats = satDev->GetMac()->GetUeUlHarqStats(rnti);
                    });
                }

                Simulator::Stop(MilliSeconds(stopMs));
                Simulator::Run();

                finalStats = satDev->GetMac()->GetUeUlHarqStats(rnti);
            }

            if (snapshotMs > 0)
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    snapshotStats.newTxCount,
                    numSdus,
                    label << ": all UL grants must pipeline before first RTT expires");
                NS_TEST_EXPECT_MSG_EQ(snapshotStats.stallSubframes,
                                      0u,
                                      label << ": zero UL HARQ stalls before first RTT");
                NS_TEST_EXPECT_MSG_EQ(
                    snapshotStats.feedbackDisabledTxCount,
                    snapshotStats.newTxCount,
                    label << ": every UL TB must be tracked as feedback-disabled");
            }
            NS_TEST_EXPECT_MSG_LT_OR_EQ(ulHarqIds.size(),
                                        maxHarqIds,
                                        label << ": UL HARQ process IDs must stay within CE cap");
            NS_TEST_EXPECT_MSG_EQ(ulRxPackets,
                                  numSdus,
                                  label << ": all UL SDUs must be delivered in one RTT wave");
            NS_TEST_EXPECT_MSG_EQ(ulRxBytes,
                                  static_cast<uint64_t>(numSdus) * 9u,
                                  label << ": total UL received bytes mismatch");
            NS_TEST_EXPECT_MSG_EQ(finalStats.stallSubframes,
                                  0u,
                                  label << ": zero UL HARQ stalls over entire transfer");
            NS_TEST_EXPECT_MSG_EQ(finalStats.nackCount, 0u, label << ": zero UL HARQ NACKs");
            NS_TEST_EXPECT_MSG_EQ(finalStats.retxCount, 0u, label << ": zero UL HARQ retxs");
        };

        // 4A. GEO Transparent, CE Mode B (2 UL HARQ), SetHarqConfiguration(..., false):
        //     Snapshot at t=600 ms (before earliest PUSCH arrival at ~780 ms) must already have
        //     all 20 UL grants pipelined with 0 stalls; all 20 SDUs delivered by t=1200 ms.
        runNtnUlBurstCase(EmtcNtnOrbitType::GEO,
                          EmtcCeMode::CE_MODE_B,
                          true,
                          20u,
                          600u,
                          1200u,
                          2u,
                          "GEO CE Mode B (2 HARQ) UL Mode B");

        // 4B. GEO Transparent, CE Mode A (8 UL HARQ), dynamic SetUeHarqFeedbackEnabled(rnti, false):
        //     Snapshot at t=600 ms must exceed 8-HARQ cap (all 20 grants pipelined, 0 stalls).
        runNtnUlBurstCase(EmtcNtnOrbitType::GEO,
                          EmtcCeMode::CE_MODE_A,
                          false,
                          20u,
                          600u,
                          1200u,
                          8u,
                          "GEO CE Mode A (8 HARQ) dynamic SetUeHarqFeedbackEnabled(false)");

        // 4C. LEO-600 Transparent, CE Mode B (2 UL HARQ), UL Mode B:
        //     All 15 SDUs delivered cleanly within 250 ms with zero HARQ stalls.
        runNtnUlBurstCase(EmtcNtnOrbitType::LEO_600,
                          EmtcCeMode::CE_MODE_B,
                          true,
                          15u,
                          0u,
                          250u,
                          2u,
                          "LEO-600 CE Mode B (2 HARQ) UL Mode B");

        // 4D. End-to-end IPv4 UDP UL delivery over GEO Transparent, CE Mode B (2 HARQ), HD-FDD,
        //     UL Mode B within 4.0 s (buggy K_offset stalling previously required > 10 s).
        {
            uint32_t ulUdpRx = 0;
            EmtcHarqStats ulStats;

            {
                EmtcNtnSimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);
                Ptr<Node> remoteHost = CreateObject<Node>();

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
                helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);
                helper->SetHarqConfiguration(2, 3, false);

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 970);
                helper->AssignStreams(ueDevs, 980);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_B, EmtcCeLevel::CE_LEVEL_2);

                uint16_t rnti = ueDev->GetRrc()->GetRnti();
                satDev->GetMac()->SetUeLinkAdaptationOverride(rnti, 0, 4);

                Ptr<EmtcCoreGateway> core = CreateObject<EmtcCoreGateway>();
                core->SetupIpConnectivity(satDev, ueDevs, remoteHost);

                UdpServerHelper ulSrvH(9400);
                ApplicationContainer ulSrv = ulSrvH.Install(remoteHost);
                ulSrv.Start(Seconds(0.0));
                ulSrv.Stop(Seconds(4.0));

                UdpClientHelper ulCliH(core->GetRemoteHostAddress(), 9400);
                ulCliH.SetAttribute("MaxPackets", UintegerValue(5));
                ulCliH.SetAttribute("Interval", TimeValue(MilliSeconds(150)));
                ulCliH.SetAttribute("PacketSize", UintegerValue(48));
                ApplicationContainer ulCli = ulCliH.Install(ueNodes.Get(0));
                ulCli.Start(MilliSeconds(200));
                ulCli.Stop(Seconds(3.0));

                Simulator::Stop(Seconds(4.0));
                Simulator::Run();

                ulUdpRx = DynamicCast<UdpServer>(ulSrv.Get(0))->GetReceived();
                ulStats = satDev->GetMac()->GetUeUlHarqStats(rnti);
            }

            NS_TEST_EXPECT_MSG_EQ(
                ulUdpRx,
                5u,
                "GEO CE Mode B HD-FDD UL Mode B must deliver all 5 multi-TB UDP packets within 4 s");
            NS_TEST_EXPECT_MSG_EQ(ulStats.stallSubframes,
                                  0u,
                                  "GEO CE Mode B HD-FDD UL Mode B UDP flow must have zero stalls");
            NS_TEST_EXPECT_MSG_EQ(
                ulStats.feedbackDisabledTxCount,
                ulStats.newTxCount,
                "All GEO CE Mode B HD-FDD UL TBs must be feedback-disabled");
        }
    }

    void DoRun() override
    {
        VerifyUlHarqEntityModeBVsModeA();
        VerifySchedulerGeoUlModeBPipelining();
        VerifyUeMacAndEnbRxModeBHygiene();
        VerifyGeoAndLeoFullStackUlModeBDelivery();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.321 Sec. 5.2 / Sec. 5.4.2.1 and TS 36.331 Sec. 5.2.2.25 UE MAC
 *        behavior when NTN T317 UL synchronization validity expires while T318 is running:
 *        EmtcUeMac must suspend UL-SCH grant processing without draining or destroying queued
 *        UL RLC SDUs (including multi-segment SDUs) in both UL HARQ Mode B and UL HARQ Mode A.
 */
class EmtcNtnT317UlRlcPreservationTestCase : public TestCase
{
  public:
    EmtcNtnT317UlRlcPreservationTestCase()
        : TestCase("eMTC NTN T317 expiry preserves UL RLC SDUs across Mode B and Mode A grants")
    {
    }

  private:
    /**
     * @brief Create a packet filled with a deterministic non-zero byte pattern keyed by tag.
     *
     * @param size Payload size in bytes.
     * @param tag Unique SDU tag seed.
     * @return Newly created packet with deterministic byte contents.
     */
    static Ptr<Packet> MakeTaggedSdu(uint32_t size, uint8_t tag)
    {
        std::vector<uint8_t> buf(size);
        for (uint32_t i = 0; i < size; ++i)
        {
            buf[i] = static_cast<uint8_t>((tag * 37u + i * 13u + 1u) & 0xFFu);
        }
        return Create<Packet>(buf.data(), size);
    }

    /**
     * @brief Copy a packet payload into a byte vector for exact byte-for-byte verification.
     *
     * @param pkt Packet to inspect.
     * @return Byte vector containing packet payload.
     */
    static std::vector<uint8_t> ExtractBytes(Ptr<const Packet> pkt)
    {
        std::vector<uint8_t> out(pkt ? pkt->GetSize() : 0u);
        if (pkt && !out.empty())
        {
            pkt->CopyData(out.data(), static_cast<uint32_t>(out.size()));
        }
        return out;
    }

    /**
     * @brief Count UL PUSCH transmission timestamps within the half-open window [start, end).
     *
     * @param times Recorded UL PUSCH transmission timestamps.
     * @param start Window start (inclusive).
     * @param end Window end (exclusive).
     * @return Number of UL PUSCH subframes transmitted in [start, end).
     */
    static uint32_t CountInWindow(const std::vector<Time>& times, Time start, Time end)
    {
        uint32_t count = 0;
        for (const Time& t : times)
        {
            if (t >= start && t < end)
            {
                ++count;
            }
        }
        return count;
    }

    /**
     * @brief Part 1: Controlled MPDCCH_UL_DCI tests verifying UE MAC does not consume UL RLC
     *        SDUs or break mid-SDU multi-segment reassembly during T317 expiry in Mode B and
     *        does not drain UL RLC into m_ulHarqBuffers during T317 expiry in Mode A.
     */
    void VerifyDirectUlGrantsDuringT317PreserveRlcAndReassembly()
    {
        // 1A. Mode B (!harqFeedbackEnabled): mid-SDU split across T317 expiry plus single-TB SDUs.
        {
            std::vector<std::vector<uint8_t>> expectedSdus;
            expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(45, 1)));
            expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(9, 2)));
            expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(8, 3)));

            std::vector<std::vector<uint8_t>> rxSdus;
            std::vector<Time> ulPuschTxTimes;
            uint32_t bufAfterPreT317Seg0 = 0;
            uint32_t rxCountBeforeOutage = 999;
            bool syncedDuringOutage = true;
            EmtcRrcState stateDuringOutage = EmtcRrcState::RRC_IDLE;
            uint64_t rlfDuringOutage = 999;
            uint32_t bufAfterOutageGrants = 0;
            bool syncedAtEnd = false;
            EmtcRrcState stateAtEnd = EmtcRrcState::RRC_IDLE;
            uint64_t rlfAtEnd = 999;
            uint32_t bufAtEnd = 999;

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
                ntn->SetUlSyncValidityDuration(MilliSeconds(200));
                helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
                helper->SetHarqConfiguration(8, 3, false);

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 1010);
                helper->AssignStreams(ueDevs, 1020);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                ConfigureUeT318(ueDev, MilliSeconds(500));
                ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));

                helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                satDev->GetPhy()->Stop();

                uint16_t rnti = ueDev->GetRrc()->GetRnti();

                satDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](std::vector<std::vector<uint8_t>>* out,
                        Ptr<Packet> p,
                        uint16_t /*rxRnti*/) { out->push_back(ExtractBytes(p)); },
                    &rxSdus));

                helper->GetUlChannel()->TraceConnectWithoutContext(
                    "TxSigParams",
                    MakeBoundCallback(
                        +[](std::vector<Time>* out, Ptr<SpectrumSignalParameters> p) {
                            auto emtcSig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                            if (emtcSig && emtcSig->signalType == EmtcSignalType::UL_PUSCH)
                            {
                                out->push_back(Simulator::Now());
                            }
                        },
                        &ulPuschTxTimes));

                auto scheduleModeBGrant =
                    [satDev, rnti](uint8_t harqId, bool ndi, uint64_t mpdcchSf) {
                        EmtcSchedulingGrant g;
                        g.rnti = rnti;
                        g.direction = EmtcDirection::UPLINK;
                        g.ceMode = EmtcCeMode::CE_MODE_A;
                        g.harqProcessId = harqId;
                        g.ndi = ndi;
                        g.mcs = 0;
                        g.tbsBytes = 19;
                        g.startNarrowband = 0;
                        g.mpdcchStartNarrowband = 0;
                        g.numNarrowbands = 1;
                        g.numPrbs = EMTC_PRBS_PER_NARROWBAND;
                        g.mpdcchRepetitions = 1;
                        g.dataRepetitions = 1;
                        g.mpdcchStartAbsSf = mpdcchSf;
                        g.mpdcchEndAbsSf = mpdcchSf;
                        g.dataStartAbsSf = mpdcchSf + 15;
                        g.dataEndAbsSf = mpdcchSf + 15;
                        g.harqFeedbackAbsSf = mpdcchSf + 17;
                        g.kOffsetMs = 11;
                        g.harqFeedbackEnabled = false;

                        auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::UPLINK);
                        dci->grant = g;
                        satDev->GetPhy()->SendMpdcchDci(dci);
                    };

                // Queue 45 B multi-segment SDU (5 x 9 B segments) + 9 B + 8 B SDUs at t=20 ms.
                Simulator::Schedule(MilliSeconds(20), [ueDev]() {
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(MakeTaggedSdu(45, 1));
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(MakeTaggedSdu(9, 2));
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(MakeTaggedSdu(8, 3));
                });

                // Grant #0 before T317 expiry: transmits segment 0 (9 B) of the 45 B SDU.
                scheduleModeBGrant(0, false, 50);

                Simulator::Schedule(MilliSeconds(100), [&]() {
                    bufAfterPreT317Seg0 = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                    rxCountBeforeOutage = static_cast<uint32_t>(rxSdus.size());
                });

                // T317 expires at t=200 ms; send 6 Mode B UL grants during T318 [220..270] ms.
                for (uint8_t i = 0; i < 6; ++i)
                {
                    scheduleModeBGrant(static_cast<uint8_t>(i % 8), (i % 2) == 0, 220 + i * 10);
                }

                Simulator::Schedule(MilliSeconds(290), [&]() {
                    syncedDuringOutage = ueDev->GetPhy()->IsUlSynchronized();
                    stateDuringOutage = ueDev->GetRrc()->GetState();
                    rlfDuringOutage = ueDev->GetRrc()->GetNtnRlfCount();
                    bufAfterOutageGrants = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });

                // Restore UL sync via real OTA SIB31 at t=300 ms (decoded ~303 ms, < T318=500 ms).
                Simulator::Schedule(MilliSeconds(300),
                                    &EmtcEnbPhy::BroadcastSystemInfo,
                                    satDev->GetPhy());

                // Send 6 causal Mode B UL grants after OTA SIB31 recovery to deliver remaining
                // 4 segments of the 45 B SDU + 9 B SDU + 8 B SDU.
                for (uint8_t i = 0; i < 6; ++i)
                {
                    scheduleModeBGrant(static_cast<uint8_t>(i % 8), (i % 2) == 1, 320 + i * 15);
                }

                Simulator::Schedule(MilliSeconds(440), [&]() {
                    syncedAtEnd = ueDev->GetPhy()->IsUlSynchronized();
                    stateAtEnd = ueDev->GetRrc()->GetState();
                    rlfAtEnd = ueDev->GetRrc()->GetNtnRlfCount();
                    bufAtEnd = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });

                Simulator::Stop(MilliSeconds(460));
                Simulator::Run();
            }

            // Remaining buffer after segment 0 (9 B) of 45 B SDU: (36+9+8) + 3*10 = 83 bytes.
            NS_TEST_EXPECT_MSG_EQ(bufAfterPreT317Seg0,
                                  83u,
                                  "Pre-T317 Grant #0 must transmit segment 0 leaving 83 bytes");
            NS_TEST_EXPECT_MSG_EQ(rxCountBeforeOutage,
                                  0u,
                                  "Multi-segment 45 B SDU must await remaining segments");
            NS_TEST_EXPECT_MSG_EQ(syncedDuringOutage,
                                  false,
                                  "T317 must be expired during T318 Mode B grant window");
            NS_TEST_EXPECT_MSG_EQ(stateDuringOutage,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "UE must stay RRC_CONNECTED while T318 runs");
            NS_TEST_EXPECT_MSG_EQ(rlfDuringOutage, 0u, "No RLF during T318 before expiry");
            NS_TEST_EXPECT_MSG_EQ(
                CountInWindow(ulPuschTxTimes, MilliSeconds(200), MilliSeconds(300)),
                0u,
                "Zero UL PUSCH transmissions permitted while T317 is expired");
            NS_TEST_EXPECT_MSG_EQ(
                bufAfterOutageGrants,
                bufAfterPreT317Seg0,
                "Mode B UL grants during T317 expiry must not consume queued UL RLC segments");
            NS_TEST_EXPECT_MSG_EQ(syncedAtEnd, true, "OTA SIB31 must restore UL sync");
            NS_TEST_EXPECT_MSG_EQ(stateAtEnd,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "UE must remain RRC_CONNECTED after OTA SIB31 recovery");
            NS_TEST_EXPECT_MSG_EQ(rlfAtEnd, 0u, "Zero RLF after timely OTA SIB31 recovery");
            NS_TEST_EXPECT_MSG_EQ(bufAtEnd,
                                  0u,
                                  "Post-SIB31 Mode B grants must drain all preserved RLC bytes");
            NS_TEST_EXPECT_MSG_EQ(
                rxSdus.size(),
                expectedSdus.size(),
                "All SDUs including split 45 B multi-segment SDU must reassemble after SIB31");
            if (rxSdus.size() == expectedSdus.size())
            {
                for (std::size_t i = 0; i < expectedSdus.size(); ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        rxSdus[i] == expectedSdus[i],
                        true,
                        "Mode B recovered SDU #" << i
                                                 << " must match original payload byte-for-byte");
                }
            }
        }

        // 1B. Mode A (harqFeedbackEnabled=true): incoming UL grants during T317 expiry must not
        //     drain m_ulRlc into m_ulHarqBuffers before eNB resets HARQ processes on maxRetxDrops.
        {
            std::vector<std::vector<uint8_t>> expectedSdus;
            expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(9, 11)));
            expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(8, 12)));
            expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(7, 13)));
            expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(27, 14)));

            std::vector<std::vector<uint8_t>> rxSdus;
            std::vector<Time> ulPuschTxTimes;
            uint32_t initialBufBytes = 0;
            bool syncedDuringOutage = true;
            EmtcRrcState stateDuringOutage = EmtcRrcState::RRC_IDLE;
            uint64_t rlfDuringOutage = 999;
            uint32_t bufAfterOutageGrants = 0;
            bool syncedAtEnd = false;
            EmtcRrcState stateAtEnd = EmtcRrcState::RRC_IDLE;
            uint64_t rlfAtEnd = 999;
            uint32_t bufAtEnd = 999;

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
                ntn->SetUlSyncValidityDuration(MilliSeconds(200));
                helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
                helper->SetHarqConfiguration(8, 3, true);

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 1030);
                helper->AssignStreams(ueDevs, 1040);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                ConfigureUeT318(ueDev, MilliSeconds(500));
                ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));

                helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                satDev->GetPhy()->Stop();

                uint16_t rnti = ueDev->GetRrc()->GetRnti();

                satDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](std::vector<std::vector<uint8_t>>* out,
                        Ptr<Packet> p,
                        uint16_t /*rxRnti*/) { out->push_back(ExtractBytes(p)); },
                    &rxSdus));

                helper->GetUlChannel()->TraceConnectWithoutContext(
                    "TxSigParams",
                    MakeBoundCallback(
                        +[](std::vector<Time>* out, Ptr<SpectrumSignalParameters> p) {
                            auto emtcSig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                            if (emtcSig && emtcSig->signalType == EmtcSignalType::UL_PUSCH)
                            {
                                out->push_back(Simulator::Now());
                            }
                        },
                        &ulPuschTxTimes));

                auto scheduleModeAGrant =
                    [satDev, rnti](uint8_t harqId, bool ndi, uint64_t mpdcchSf) {
                        EmtcSchedulingGrant g;
                        g.rnti = rnti;
                        g.direction = EmtcDirection::UPLINK;
                        g.ceMode = EmtcCeMode::CE_MODE_A;
                        g.harqProcessId = harqId;
                        g.ndi = ndi;
                        g.mcs = 0;
                        g.tbsBytes = 19;
                        g.startNarrowband = 0;
                        g.mpdcchStartNarrowband = 0;
                        g.numNarrowbands = 1;
                        g.numPrbs = EMTC_PRBS_PER_NARROWBAND;
                        g.mpdcchRepetitions = 1;
                        g.dataRepetitions = 1;
                        g.mpdcchStartAbsSf = mpdcchSf;
                        g.mpdcchEndAbsSf = mpdcchSf;
                        g.dataStartAbsSf = mpdcchSf + 15;
                        g.dataEndAbsSf = mpdcchSf + 15;
                        g.harqFeedbackAbsSf = mpdcchSf + 17;
                        g.kOffsetMs = 11;
                        g.harqFeedbackEnabled = true;

                        auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::UPLINK);
                        dci->grant = g;
                        satDev->GetPhy()->SendMpdcchDci(dci);
                    };

                // Queue 3 single-TB SDUs + 27 B (3-segment) SDU = 6 TBs at t=210 ms (T317 expired).
                Simulator::Schedule(MilliSeconds(210), [&]() {
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(MakeTaggedSdu(9, 11));
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(MakeTaggedSdu(8, 12));
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(MakeTaggedSdu(7, 13));
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(MakeTaggedSdu(27, 14));
                    initialBufBytes = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });

                // Deliver 6 Mode A UL grants (harq=0..5, ndi=false) while T317 is expired.
                for (uint8_t i = 0; i < 6; ++i)
                {
                    scheduleModeAGrant(i, false, 220 + i * 10);
                }

                Simulator::Schedule(MilliSeconds(290), [&]() {
                    syncedDuringOutage = ueDev->GetPhy()->IsUlSynchronized();
                    stateDuringOutage = ueDev->GetRrc()->GetState();
                    rlfDuringOutage = ueDev->GetRrc()->GetNtnRlfCount();
                    bufAfterOutageGrants = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });

                // Restore UL sync via real OTA SIB31 at t=300 ms.
                Simulator::Schedule(MilliSeconds(300),
                                    &EmtcEnbPhy::BroadcastSystemInfo,
                                    satDev->GetPhy());

                // Deliver 6 fresh Mode A UL grants (toggled ndi=true, as after eNB maxRetxDrops).
                for (uint8_t i = 0; i < 6; ++i)
                {
                    scheduleModeAGrant(i, true, 320 + i * 15);
                }

                Simulator::Schedule(MilliSeconds(440), [&]() {
                    syncedAtEnd = ueDev->GetPhy()->IsUlSynchronized();
                    stateAtEnd = ueDev->GetRrc()->GetState();
                    rlfAtEnd = ueDev->GetRrc()->GetNtnRlfCount();
                    bufAtEnd = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });

                Simulator::Stop(MilliSeconds(460));
                Simulator::Run();
            }

            // (9+8+7+27) + 4*10 = 91 bytes.
            NS_TEST_EXPECT_MSG_EQ(initialBufBytes, 91u, "Expected 91 queued UL RLC bytes");
            NS_TEST_EXPECT_MSG_EQ(syncedDuringOutage,
                                  false,
                                  "T317 must be expired during Mode A grant window");
            NS_TEST_EXPECT_MSG_EQ(stateDuringOutage,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "UE must remain RRC_CONNECTED while T318 runs");
            NS_TEST_EXPECT_MSG_EQ(rlfDuringOutage, 0u, "No RLF before T318 expiry");
            NS_TEST_EXPECT_MSG_EQ(
                CountInWindow(ulPuschTxTimes, MilliSeconds(200), MilliSeconds(300)),
                0u,
                "Zero UL PUSCH transmissions permitted while T317 is expired");
            NS_TEST_EXPECT_MSG_EQ(
                bufAfterOutageGrants,
                initialBufBytes,
                "Mode A UL grants during T317 expiry must not drain m_ulRlc into m_ulHarqBuffers");
            NS_TEST_EXPECT_MSG_EQ(syncedAtEnd, true, "OTA SIB31 must restore UL sync");
            NS_TEST_EXPECT_MSG_EQ(stateAtEnd,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "UE must remain RRC_CONNECTED after OTA SIB31 recovery");
            NS_TEST_EXPECT_MSG_EQ(rlfAtEnd, 0u, "Zero RLF after timely OTA SIB31 recovery");
            NS_TEST_EXPECT_MSG_EQ(bufAtEnd,
                                  0u,
                                  "Post-SIB31 Mode A grants must drain all preserved RLC bytes");
            NS_TEST_EXPECT_MSG_EQ(
                rxSdus.size(),
                expectedSdus.size(),
                "All Mode A SDUs must be delivered after OTA SIB31 and toggled-NDI grants");
            if (rxSdus.size() == expectedSdus.size())
            {
                for (std::size_t i = 0; i < expectedSdus.size(); ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        rxSdus[i] == expectedSdus[i],
                        true,
                        "Mode A recovered SDU #" << i
                                                 << " must match original payload byte-for-byte");
                }
            }
        }
    }

    /**
     * @brief Part 2: Full-stack live-scheduler GEO Transparent Rel-17 NTN UL HARQ Mode B test
     *        where in-flight Mode B UL grants arrive while T317 is expired during T318, then
     *        fresh OTA SIB31 restores UL sync and periodic BSR delivers 100% of queued single-TB
     *        and multi-segment SDUs.
     */
    void VerifyFullStackGeoModeBUlGrantsDuringT317AndSib31Recovery()
    {
        std::vector<std::vector<uint8_t>> expectedSdus;
        for (uint8_t i = 0; i < 4; ++i)
        {
            expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(9, static_cast<uint8_t>(21 + i))));
        }
        expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(36, 25)));

        std::vector<std::vector<uint8_t>> rxSdus;
        std::vector<Time> ulPuschTxTimes;
        uint32_t ulGrantsScheduledBeforeSib31 = 0;
        uint32_t initialBufBytes = 0;
        bool syncedAt720 = true;
        EmtcRrcState stateAt720 = EmtcRrcState::RRC_IDLE;
        uint64_t rlfAt720 = 999;
        uint32_t ulBufAt720 = 0;
        bool syncedAtEnd = false;
        EmtcRrcState stateAtEnd = EmtcRrcState::RRC_IDLE;
        uint64_t rlfAtEnd = 999;
        uint32_t ulBufAtEnd = 999;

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
            ntn->SetUlSyncValidityDuration(MilliSeconds(500));
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
            helper->SetHarqConfiguration(2, 3, false);

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 1050);
            helper->AssignStreams(ueDevs, 1060);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            ConfigureUeT318(ueDev, MilliSeconds(1500));
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));

            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_B, EmtcCeLevel::CE_LEVEL_2);
            uint16_t rnti = ueDev->GetRrc()->GetRnti();
            satDev->GetMac()->SetUeLinkAdaptationOverride(rnti, 0, 4);

            satDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                +[](std::vector<std::vector<uint8_t>>* out, Ptr<Packet> p, uint16_t /*rxRnti*/) {
                    out->push_back(ExtractBytes(p));
                },
                &rxSdus));

            uint32_t totalUlGrants = 0;
            satDev->GetMac()->TraceConnectWithoutContext(
                "Scheduling",
                MakeBoundCallback(
                    +[](uint32_t* count,
                        uint64_t /*absSf*/,
                        uint16_t /*rxRnti*/,
                        bool isUl,
                        uint8_t /*mcs*/,
                        uint16_t /*tbsBytes*/,
                        uint16_t /*reps*/,
                        uint8_t /*harqId*/) {
                        if (isUl)
                        {
                            ++(*count);
                        }
                    },
                    &totalUlGrants));

            helper->GetUlChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeBoundCallback(
                    +[](std::vector<Time>* out, Ptr<SpectrumSignalParameters> p) {
                        auto emtcSig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                        if (emtcSig && emtcSig->signalType == EmtcSignalType::UL_PUSCH)
                        {
                            out->push_back(Simulator::Now());
                        }
                    },
                    &ulPuschTxTimes));

            // Enqueue 4 x 9 B + 1 x 36 B (8 TBs total) at t=100 ms while T317 is valid.
            // BSR arrives at GEO eNB ~345 ms; eNB pipelines Mode B UL grants ~346..410 ms;
            // those grants arrive at UE ~590..660 ms while T317 is expired (expired at t=500 ms).
            Simulator::Schedule(MilliSeconds(100), [&]() {
                for (uint8_t i = 0; i < 4; ++i)
                {
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(
                        MakeTaggedSdu(9, static_cast<uint8_t>(21 + i)));
                }
                ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(MakeTaggedSdu(36, 25));
                initialBufBytes = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                ueDev->GetMac()->NotifyUlDataQueued();
            });

            Simulator::Schedule(MilliSeconds(720), [&]() {
                ulGrantsScheduledBeforeSib31 = totalUlGrants;
                syncedAt720 = ueDev->GetPhy()->IsUlSynchronized();
                stateAt720 = ueDev->GetRrc()->GetState();
                rlfAt720 = ueDev->GetRrc()->GetNtnRlfCount();
                ulBufAt720 = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
            });

            // Restore periodic OTA SIB31 starting at t=750 ms (first decode at UE ~995 ms,
            // well before T318=1500 ms expires at t=2000 ms; 200 ms interval keeps T317 valid).
            Simulator::Schedule(MilliSeconds(750), [satDev]() {
                satDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(200));
            });

            Simulator::Schedule(MilliSeconds(3150), [&]() {
                syncedAtEnd = ueDev->GetPhy()->IsUlSynchronized();
                stateAtEnd = ueDev->GetRrc()->GetState();
                rlfAtEnd = ueDev->GetRrc()->GetNtnRlfCount();
                ulBufAtEnd = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
            });

            Simulator::Stop(MilliSeconds(3200));
            Simulator::Run();
        }

        // (4*9 + 36) + 5*10 = 122 bytes.
        NS_TEST_EXPECT_MSG_EQ(initialBufBytes, 122u, "Expected 122 queued UL RLC bytes");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ulGrantsScheduledBeforeSib31,
            6u,
            "GEO eNB must have dispatched Mode B UL grants arriving during T317 expiry");
        NS_TEST_EXPECT_MSG_EQ(syncedAt720, false, "T317 must be expired at t=720 ms");
        NS_TEST_EXPECT_MSG_EQ(stateAt720,
                              EmtcRrcState::RRC_CONNECTED,
                              "UE must remain RRC_CONNECTED during T318 at t=720 ms");
        NS_TEST_EXPECT_MSG_EQ(rlfAt720, 0u, "Zero RLF while T318 is running");
        NS_TEST_EXPECT_MSG_EQ(
            CountInWindow(ulPuschTxTimes, MilliSeconds(500), MilliSeconds(950)),
            0u,
            "Zero UL PUSCH transmissions permitted while T317 is expired");
        NS_TEST_EXPECT_MSG_EQ(
            ulBufAt720,
            initialBufBytes,
            "In-flight GEO Mode B UL grants during T317 expiry must not drain UL RLC buffer");
        NS_TEST_EXPECT_MSG_EQ(syncedAtEnd, true, "Periodic OTA SIB31 must maintain UL sync");
        NS_TEST_EXPECT_MSG_EQ(stateAtEnd,
                              EmtcRrcState::RRC_CONNECTED,
                              "UE must stay RRC_CONNECTED after GEO OTA SIB31 recovery");
        NS_TEST_EXPECT_MSG_EQ(rlfAtEnd, 0u, "Zero RLF after GEO OTA SIB31 recovery");
        NS_TEST_EXPECT_MSG_EQ(ulBufAtEnd,
                              0u,
                              "All preserved GEO UL RLC bytes must drain after SIB31");
        NS_TEST_EXPECT_MSG_EQ(
            rxSdus.size(),
            expectedSdus.size(),
            "All GEO Mode B SDUs (including 36 B multi-segment SDU) must arrive after SIB31");
        if (rxSdus.size() == expectedSdus.size())
        {
            for (std::size_t i = 0; i < expectedSdus.size(); ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rxSdus[i] == expectedSdus[i],
                    true,
                    "GEO Mode B recovered SDU #" << i
                                                 << " must match original payload byte-for-byte");
            }
        }
    }

    /**
     * @brief Part 3: Full-stack live-scheduler LEO-600 UL HARQ Mode A test where eNB grants
     *        all 8 HARQ processes and exhausts maxRetxDrops within the 80 ms SIB31 interval
     *        while UE T317 is expired during T318; UE must preserve m_ulRlc intact and deliver
     *        100% of queued SDUs once OTA SIB31 restores UL sync.
     */
    void VerifyFullStackLeoModeAUlGrantsExhaustMaxRetxBeforeSib31()
    {
        std::vector<std::vector<uint8_t>> expectedSdus;
        for (uint8_t i = 0; i < 6; ++i)
        {
            expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(9, static_cast<uint8_t>(31 + i))));
        }
        expectedSdus.push_back(ExtractBytes(MakeTaggedSdu(18, 37)));

        std::vector<std::vector<uint8_t>> rxSdus;
        std::vector<Time> ulPuschTxTimes;
        uint32_t initialBufBytes = 0;
        bool syncedBeforeSib31 = true;
        EmtcRrcState stateBeforeSib31 = EmtcRrcState::RRC_IDLE;
        uint64_t rlfBeforeSib31 = 999;
        uint32_t ulBufBeforeSib31 = 0;
        EmtcHarqStats ulHarqBeforeSib31;
        bool syncedAtEnd = false;
        EmtcRrcState stateAtEnd = EmtcRrcState::RRC_IDLE;
        uint64_t rlfAtEnd = 999;
        uint32_t ulBufAtEnd = 999;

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
            ntn->SetUlSyncValidityDuration(MilliSeconds(150));
            ntn->SetKOffsetMarginMs(0);
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
            helper->SetHarqConfiguration(8, 3, true);

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 1070);
            helper->AssignStreams(ueDevs, 1080);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            ConfigureUeT318(ueDev, MilliSeconds(400));
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));

            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            uint16_t rnti = ueDev->GetRrc()->GetRnti();
            satDev->GetMac()->SetUeLinkAdaptationOverride(rnti, 0, 1);

            satDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                +[](std::vector<std::vector<uint8_t>>* out, Ptr<Packet> p, uint16_t /*rxRnti*/) {
                    out->push_back(ExtractBytes(p));
                },
                &rxSdus));

            helper->GetUlChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeBoundCallback(
                    +[](std::vector<Time>* out, Ptr<SpectrumSignalParameters> p) {
                        auto emtcSig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                        if (emtcSig && emtcSig->signalType == EmtcSignalType::UL_PUSCH)
                        {
                            out->push_back(Simulator::Now());
                        }
                    },
                    &ulPuschTxTimes));

            // Queue 6 x 9 B + 1 x 18 B (8 TBs total) at t=149 ms (1 ms before T317 expiry).
            // BSR arrives at LEO-600 eNB ~152 ms; eNB allocates all 8 UL HARQ processes at
            // sf=153..167 and exhausts all 4 attempts (1 + 3 retx = 64 ms < 80 ms) by sf=231.
            Simulator::Schedule(MilliSeconds(149), [&]() {
                for (uint8_t i = 0; i < 6; ++i)
                {
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(
                        MakeTaggedSdu(9, static_cast<uint8_t>(31 + i)));
                }
                ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(MakeTaggedSdu(18, 37));
                initialBufBytes = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                ueDev->GetMac()->NotifyUlDataQueued();
            });

            // Restore 80 ms OTA SIB31 broadcast periodicity at t=230 ms (80 ms after T317 expiry;
            // first OTA SIB31 finishes decoding at UE ~233 ms, well before T318=400 ms expires).
            Simulator::Schedule(MilliSeconds(230), [satDev]() {
                satDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(80));
            });

            // Snapshot at t=232.5 ms: after eNB exhausted maxRetxDrops on all 8 HARQ processes,
            // immediately before OTA SIB31 finishes decoding at UE (~233.0 ms).
            Simulator::Schedule(MilliSeconds(232) + MicroSeconds(500), [&]() {
                syncedBeforeSib31 = ueDev->GetPhy()->IsUlSynchronized();
                stateBeforeSib31 = ueDev->GetRrc()->GetState();
                rlfBeforeSib31 = ueDev->GetRrc()->GetNtnRlfCount();
                ulBufBeforeSib31 = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                ulHarqBeforeSib31 = satDev->GetMac()->GetUeUlHarqStats(rnti);
            });

            Simulator::Schedule(MilliSeconds(590), [&]() {
                syncedAtEnd = ueDev->GetPhy()->IsUlSynchronized();
                stateAtEnd = ueDev->GetRrc()->GetState();
                rlfAtEnd = ueDev->GetRrc()->GetNtnRlfCount();
                ulBufAtEnd = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
            });

            Simulator::Stop(MilliSeconds(600));
            Simulator::Run();
        }

        // (6*9 + 18) + 7*10 = 142 bytes.
        NS_TEST_EXPECT_MSG_EQ(initialBufBytes, 142u, "Expected 142 queued UL RLC bytes");
        NS_TEST_EXPECT_MSG_EQ(syncedBeforeSib31,
                              false,
                              "T317 must remain expired until OTA SIB31 decode completes");
        NS_TEST_EXPECT_MSG_EQ(stateBeforeSib31,
                              EmtcRrcState::RRC_CONNECTED,
                              "UE must remain RRC_CONNECTED while T318 runs");
        NS_TEST_EXPECT_MSG_EQ(rlfBeforeSib31, 0u, "Zero RLF before T318 expiry");
        NS_TEST_EXPECT_MSG_EQ(
            ulHarqBeforeSib31.maxRetxDrops,
            8u,
            "LEO-600 eNB must have exhausted maxRetxDrops on all 8 Mode A HARQ processes");
        NS_TEST_EXPECT_MSG_EQ(
            CountInWindow(ulPuschTxTimes, MilliSeconds(150), MilliSeconds(233)),
            0u,
            "Zero UL PUSCH transmissions permitted while T317 is expired");
        NS_TEST_EXPECT_MSG_EQ(
            ulBufBeforeSib31,
            initialBufBytes,
            "LEO-600 Mode A grants during T317 expiry must not drain UL RLC buffer");
        NS_TEST_EXPECT_MSG_EQ(syncedAtEnd, true, "Periodic 80 ms OTA SIB31 must sustain UL sync");
        NS_TEST_EXPECT_MSG_EQ(stateAtEnd,
                              EmtcRrcState::RRC_CONNECTED,
                              "UE must remain RRC_CONNECTED after LEO-600 OTA SIB31 recovery");
        NS_TEST_EXPECT_MSG_EQ(rlfAtEnd, 0u, "Zero RLF after LEO-600 OTA SIB31 recovery");
        NS_TEST_EXPECT_MSG_EQ(ulBufAtEnd,
                              0u,
                              "All preserved LEO-600 Mode A RLC bytes must drain after SIB31");
        NS_TEST_EXPECT_MSG_EQ(
            rxSdus.size(),
            expectedSdus.size(),
            "All 7 LEO-600 Mode A SDUs must be delivered after OTA SIB31 without packet loss");
        if (rxSdus.size() == expectedSdus.size())
        {
            for (std::size_t i = 0; i < expectedSdus.size(); ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rxSdus[i] == expectedSdus[i],
                    true,
                    "LEO-600 Mode A recovered SDU #" << i << " must match payload byte-for-byte");
            }
        }
    }

    /**
     * @brief Part 4: Verify that if OTA SIB31 never arrives and T318 expires into NTN RLF,
     *        UL grants received during T318 did not drain queued MO SDUs out of m_ulRlc.
     */
    void VerifyT318ExpiryAfterUnsyncedUlGrantsStillPreservesRlcQueue()
    {
        std::vector<Time> ulPuschTxTimes;
        uint32_t ulGrantsScheduled = 0;
        uint32_t initialBufBytes = 0;
        uint32_t ulBufAfterRlf = 0;
        uint64_t rlfCount = 0;
        EmtcRrcState stateAfterRlf = EmtcRrcState::RRC_CONNECTED;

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
            ntn->SetUlSyncValidityDuration(MilliSeconds(150));
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD);
            helper->SetHarqConfiguration(8, 3, false);

            NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(satDevs, 1090);
            helper->AssignStreams(ueDevs, 1100);

            Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
            Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            ConfigureUeT318(ueDev, MilliSeconds(200));
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
            satDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));

            helper->Attach(ueDevs, satDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            uint16_t rnti = ueDev->GetRrc()->GetRnti();
            satDev->GetMac()->SetUeLinkAdaptationOverride(rnti, 0, 1);

            satDev->GetMac()->TraceConnectWithoutContext(
                "Scheduling",
                MakeBoundCallback(
                    +[](uint32_t* count,
                        uint64_t /*absSf*/,
                        uint16_t /*rxRnti*/,
                        bool isUl,
                        uint8_t /*mcs*/,
                        uint16_t /*tbsBytes*/,
                        uint16_t /*reps*/,
                        uint8_t /*harqId*/) {
                        if (isUl)
                        {
                            ++(*count);
                        }
                    },
                    &ulGrantsScheduled));

            helper->GetUlChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeBoundCallback(
                    +[](std::vector<Time>* out, Ptr<SpectrumSignalParameters> p) {
                        auto emtcSig = DynamicCast<EmtcSpectrumSignalParameters>(p);
                        if (emtcSig && emtcSig->signalType == EmtcSignalType::UL_PUSCH)
                        {
                            out->push_back(Simulator::Now());
                        }
                    },
                    &ulPuschTxTimes));

            Simulator::Schedule(MilliSeconds(149), [&]() {
                for (uint8_t i = 0; i < 4; ++i)
                {
                    ueDev->GetRrc()->GetUlRlc()->EnqueueSdu(
                        MakeTaggedSdu(9, static_cast<uint8_t>(41 + i)));
                }
                initialBufBytes = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                ueDev->GetMac()->NotifyUlDataQueued();
            });

            Simulator::Schedule(MilliSeconds(400), [&]() {
                ulBufAfterRlf = ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                rlfCount = ueDev->GetRrc()->GetNtnRlfCount();
                stateAfterRlf = ueDev->GetRrc()->GetState();
            });

            Simulator::Stop(MilliSeconds(420));
            Simulator::Run();
        }

        // 4 * (9 + 10) = 76 bytes.
        NS_TEST_EXPECT_MSG_EQ(initialBufBytes, 76u, "Expected 76 queued UL RLC bytes");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(ulGrantsScheduled,
                                    4u,
                                    "eNB must have issued UL grants while T318 was running");
        NS_TEST_EXPECT_MSG_EQ(ulPuschTxTimes.size(),
                              0u,
                              "Zero UL PUSCH transmissions permitted after T317 expiry");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(rlfCount, 1u, "T318 expiry without OTA SIB31 must declare RLF");
        NS_TEST_EXPECT_MSG_EQ(stateAfterRlf,
                              EmtcRrcState::RRC_OUT_OF_COVERAGE,
                              "T318 RLF must transition UE to RRC_OUT_OF_COVERAGE");
        NS_TEST_EXPECT_MSG_EQ(
            ulBufAfterRlf,
            initialBufBytes,
            "Queued MO UL RLC SDUs must survive unsynced T318 UL grants and T318 RLF intact");
    }

    void DoRun() override
    {
        VerifyDirectUlGrantsDuringT317PreserveRlcAndReassembly();
        VerifyFullStackGeoModeBUlGrantsDuringT317AndSib31Recovery();
        VerifyFullStackLeoModeAUlGrantsExhaustMaxRetxBeforeSib31();
        VerifyT318ExpiryAfterUnsyncedUlGrantsStillPreservesRlcQueue();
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
        AddTestCase(new EmtcNtnKOffsetClosedLoopTaAndEphemerisTestCase(),
                    TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnUlHarqFeedbackDisablingTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNtnT317UlRlcPreservationTestCase(), TestCase::Duration::QUICK);
    }
};

static EmtcNtnTestSuite g_emtcNtnTestSuite; ///< Static registration
