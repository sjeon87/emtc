/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/emtc-module.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/mobility-module.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/test.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <vector>

using namespace ns3;

/**
 * @defgroup emtc-tests Tests for emtc
 * @ingroup emtc
 * @ingroup tests
 */

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.211 narrowband partitioning, frequency hopping, and TS 36.213 TBS tables.
 */
class EmtcNarrowbandAndTbsTestCase : public TestCase
{
  public:
    EmtcNarrowbandAndTbsTestCase()
        : TestCase("eMTC narrowband indexing, hopping, and Cat-M1 Cat-M2 CE-Mode-B TBS tables")
    {
    }

  private:
    void DoRun() override
    {
        // Narrowband counts per LTE bandwidth (TS 36.211 Sec. 6.2.7).
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNumNarrowbands(6), 1, "1.4 MHz has 1 NB");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNumNarrowbands(15), 2, "3 MHz has 2 NBs");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNumNarrowbands(25), 4, "5 MHz has 4 NBs");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNumNarrowbands(50), 8, "10 MHz has 8 NBs");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNumNarrowbands(75), 12, "15 MHz has 12 NBs");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNumNarrowbands(100), 16, "20 MHz has 16 NBs");

        // Odd PRB bandwidth (15 PRBs): center DC PRB #7 must be skipped between NB0 and NB1.
        // NB0: PRBs 1..6 (start=1), NB1: PRBs 8..13 (start=8).
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNarrowbandStartPrb(0, 15), 1, "15 PRB NB0 start");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNarrowbandStartPrb(1, 15), 8, "15 PRB NB1 skips DC");

        // Even PRB bandwidth (50 PRBs -> 8 NBs): i0 = 25 - 24 = 1 -> NB0 starts at PRB 1, NB7 at 43.
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNarrowbandStartPrb(0, 50), 1, "50 PRB NB0 start");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetNarrowbandStartPrb(7, 50), 43, "50 PRB NB7 start");

        // Frequency hopping alternates every N_ch subframes.
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::ComputeHoppedNarrowband(0, 0, 4, 2, 1, true), 0, "hop0");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::ComputeHoppedNarrowband(0, 1, 4, 2, 1, true), 0, "hop1");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::ComputeHoppedNarrowband(0, 2, 4, 2, 1, true), 1, "hop2");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::ComputeHoppedNarrowband(0, 4, 4, 2, 1, true), 0, "hop4");

        // Cat-M1 max TBS cap is 1000 bits (achieved at N_PRB=5, I_TBS=11 / MCS=12 per TS 36.213
        // Table 7.1.7.2.1-1); at N_PRB=6, excess I_TBS steps down to valid entry 936 bits (I_TBS=9).
        uint16_t m1Max = EmtcCommon::GetTbsBits(12,
                                                5,
                                                EmtcUeCategory::CAT_M1,
                                                EmtcCeMode::CE_MODE_A,
                                                EmtcDirection::DOWNLINK);
        uint16_t m1Prb6Capped = EmtcCommon::GetTbsBits(15,
                                                       6,
                                                       EmtcUeCategory::CAT_M1,
                                                       EmtcCeMode::CE_MODE_A,
                                                       EmtcDirection::DOWNLINK);
        NS_TEST_ASSERT_MSG_EQ(m1Max, 1000, "Cat-M1 max TBS is 1000 bits at N_PRB=5, MCS=12");
        NS_TEST_ASSERT_MSG_EQ(m1Prb6Capped,
                              936,
                              "Cat-M1 N_PRB=6 steps down to valid TS 36.213 entry 936 bits");

        // Cat-M2 max DL TBS is 4008 bits (e.g. N_PRB=23, I_TBS=10 / MCS=11; at N_PRB=24, valid
        // entry <= 4008 is 3752 bits at I_TBS=9), and max UL TBS is 6968 bits (N_PRB=24, I_TBS=14).
        uint16_t m2DlMax = EmtcCommon::GetTbsBits(11,
                                                  23,
                                                  EmtcUeCategory::CAT_M2,
                                                  EmtcCeMode::CE_MODE_A,
                                                  EmtcDirection::DOWNLINK);
        uint16_t m2DlPrb24Capped = EmtcCommon::GetTbsBits(24,
                                                          24,
                                                          EmtcUeCategory::CAT_M2,
                                                          EmtcCeMode::CE_MODE_A,
                                                          EmtcDirection::DOWNLINK);
        uint16_t m2UlMax = EmtcCommon::GetTbsBits(20,
                                                  24,
                                                  EmtcUeCategory::CAT_M2,
                                                  EmtcCeMode::CE_MODE_A,
                                                  EmtcDirection::UPLINK);
        NS_TEST_ASSERT_MSG_EQ(m2DlMax, 4008, "Cat-M2 DL max TBS is 4008 bits at N_PRB=23, MCS=11");
        NS_TEST_ASSERT_MSG_EQ(m2DlPrb24Capped,
                              3752,
                              "Cat-M2 DL N_PRB=24 steps down to valid TS 36.213 entry 3752 bits");
        NS_TEST_ASSERT_MSG_EQ(m2UlMax, 6968, "Cat-M2 UL max TBS is 6968 bits at N_PRB=24");

        // CE Mode B forces QPSK (Q_m=2) and caps TBS at 936 bits, max repetitions 2048.
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetModulationOrder(15, EmtcCeMode::CE_MODE_B, EmtcUeCategory::CAT_M1),
                              2,
                              "CE Mode B enforces QPSK");
        uint16_t modeBTbs = EmtcCommon::GetTbsBits(15, 6, EmtcUeCategory::CAT_M1, EmtcCeMode::CE_MODE_B, EmtcDirection::DOWNLINK);
        NS_TEST_ASSERT_MSG_LT_OR_EQ(modeBTbs, 936, "CE Mode B max TBS <= 936 bits");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetMaxRepetitions(EmtcCeMode::CE_MODE_A), 32, "Mode A max reps");
        NS_TEST_ASSERT_MSG_EQ(EmtcCommon::GetMaxRepetitions(EmtcCeMode::CE_MODE_B), 2048, "Mode B max reps");
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify repetition soft combining (Chase/IR), retuning loss, and CFO/TA degradation.
 */
class EmtcErrorModelRepetitionCombiningTestCase : public TestCase
{
  public:
    EmtcErrorModelRepetitionCombiningTestCase()
        : TestCase("eMTC link error model: repetition combining, retuning loss, and CFO TA ICI ISI")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<EmtcErrorModel> em = CreateObject<EmtcErrorModel>();

        // At -12 dB raw SINR, R=1 fails with very high BLER, while R=32 Chase combining succeeds.
        double rawLow = EmtcCommon::DbToLinear(-12.0);
        double effSingle = em->ComputeSubframeEffectiveSinr(rawLow, false, 0.0, 0.0);
        double blerR1 = em->ComputeDataBler(effSingle, 0, 19, EmtcCeMode::CE_MODE_B, EmtcUeCategory::CAT_M1);

        std::vector<double> reps32(32, effSingle);
        double comb32 = em->CombineRepetitionSinr(reps32);
        double blerR32 = em->ComputeDataBler(comb32, 0, 19, EmtcCeMode::CE_MODE_B, EmtcUeCategory::CAT_M1);

        NS_TEST_ASSERT_MSG_GT(blerR1, 0.9, "Single repetition at -12 dB should have BLER > 0.9");
        NS_TEST_ASSERT_MSG_LT(blerR32, 0.05, "32 repetitions at -12 dB should decode with BLER < 0.05");

        // Frequency hopping retuning subframe incurs retuning gap loss relative to non-hopped.
        double rawGood = EmtcCommon::DbToLinear(10.0);
        double sinrNoHop = em->ComputeSubframeEffectiveSinr(rawGood, false, 0.0, 0.0);
        double sinrHop = em->ComputeSubframeEffectiveSinr(rawGood, true, 0.0, 0.0);
        NS_TEST_ASSERT_MSG_LT(sinrHop, sinrNoHop, "Hopped retuning subframe must reduce effective SINR");

        // Severe uncompensated LEO Doppler (20 kHz > 7.5 kHz half subcarrier spacing) collapses SINR.
        double sinrCfo = em->ComputeSubframeEffectiveSinr(rawGood, false, 20000.0, 0.0);
        NS_TEST_ASSERT_MSG_LT(EmtcCommon::LinearToDb(sinrCfo),
                              -10.0,
                              "20 kHz uncompensated CFO must collapse OFDM SINR");

        // Residual TA error within CP (2 us < 4.69 us) causes zero penalty; 40 us collapses SINR.
        double sinrTaOk = em->ComputeSubframeEffectiveSinr(rawGood, false, 0.0, 2.0);
        double sinrTaBad = em->ComputeSubframeEffectiveSinr(rawGood, false, 0.0, 40.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(sinrTaOk, sinrNoHop, 1e-9, "TA error within CP has no ISI");
        NS_TEST_ASSERT_MSG_LT(EmtcCommon::LinearToDb(sinrTaBad),
                              -10.0,
                              "40 us TA error exceeding half symbol collapses SINR");
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify RLC segmentation into Cat-M1 transport blocks and out-of-order reassembly.
 */
class EmtcRlcSegmentationReassemblyTestCase : public TestCase
{
  public:
    EmtcRlcSegmentationReassemblyTestCase()
        : TestCase("eMTC RLC segmentation and out-of-order reassembly across small Cat-M1 TBs")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<EmtcRlc> txRlc = CreateObject<EmtcRlc>();
        Ptr<EmtcRlc> rxRlc = CreateObject<EmtcRlc>();

        std::vector<uint32_t> rxSizes;
        rxRlc->SetRxSduCallback(MakeBoundCallback(
            +[](std::vector<uint32_t>* out, Ptr<Packet> p) { out->push_back(p->GetSize()); },
            &rxSizes));

        // Enqueue a 500-byte IP packet that must span multiple 100-byte Cat-M1 TBs.
        Ptr<Packet> bigPkt = Create<Packet>(500);
        NS_TEST_ASSERT_MSG_EQ(txRlc->EnqueueSdu(bigPkt), true, "EnqueueSdu succeeded");

        std::vector<Ptr<PacketBurst>> tbs;
        while (txRlc->GetBufferBytes() > 0)
        {
            Ptr<PacketBurst> tb = txRlc->BuildTransportBlock(100);
            NS_TEST_ASSERT_MSG_NE(tb, nullptr, "Valid TB built");
            tbs.push_back(tb);
        }
        NS_TEST_ASSERT_MSG_GT(tbs.size(), 4u, "500-byte SDU requires multiple 100-byte TBs");

        // Deliver TBs in reverse order to verify out-of-order HARQ reassembly support.
        for (auto it = tbs.rbegin(); it != tbs.rend(); ++it)
        {
            rxRlc->ReceiveTransportBlock(*it);
        }

        NS_TEST_ASSERT_MSG_EQ(rxSizes.size(), 1u, "Exactly one SDU reassembled");
        NS_TEST_ASSERT_MSG_EQ(rxSizes[0], 500u, "Reassembled SDU size matches original 500 bytes");
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify PSM (T3324/T3412) and eDRX (PTW/cycle) state transitions and energy savings.
 */
class EmtcPowerSavingPsmEdrxTestCase : public TestCase
{
  public:
    EmtcPowerSavingPsmEdrxTestCase()
        : TestCase("eMTC Power Saving Mode (PSM) and eDRX transitions and energy savings")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<EmtcPowerSavingModel> activeModel = CreateObject<EmtcPowerSavingModel>();
        activeModel->SetPsmEnabled(false);
        activeModel->SetEdrxEnabled(false);
        activeModel->EnterConnected();

        Ptr<EmtcPowerSavingModel> psmModel = CreateObject<EmtcPowerSavingModel>();
        psmModel->SetPsmEnabled(true);
        psmModel->SetInactivityTimer(MilliSeconds(200));
        psmModel->SetT3324(MilliSeconds(300));
        psmModel->SetT3412(Seconds(4.0));
        psmModel->EnterConnected();

        Ptr<EmtcPowerSavingModel> edrxModel = CreateObject<EmtcPowerSavingModel>();
        edrxModel->SetEdrxEnabled(true);
        edrxModel->SetInactivityTimer(MilliSeconds(200));
        edrxModel->SetPagingTimeWindow(MilliSeconds(200));
        edrxModel->SetEdrxCycle(Seconds(2.0));
        edrxModel->EnterConnected();

        bool wasInPsmAt1s = false;
        bool wasInEdrxAt1s = false;
        bool wokeOnMoData = false;

        Simulator::Schedule(Seconds(1.0), [&]() {
            wasInPsmAt1s = psmModel->IsInPsm() && !psmModel->IsReachableForDl();
            wasInEdrxAt1s = edrxModel->IsInEdrxSleep() && !edrxModel->IsReachableForDl();
        });

        Simulator::Schedule(Seconds(3.5), [&]() {
            psmModel->WakeUpForMoData();
            wokeOnMoData = !psmModel->IsInPsm() && psmModel->IsReachableForDl();
        });

        Simulator::Stop(Seconds(4.5));
        Simulator::Run();

        EmtcEnergySummary activeE = activeModel->GetEnergySummary();
        EmtcEnergySummary psmE = psmModel->GetEnergySummary();
        EmtcEnergySummary edrxE = edrxModel->GetEnergySummary();

        Simulator::Destroy();

        NS_TEST_ASSERT_MSG_EQ(wasInPsmAt1s, true, "UE must enter PSM after inactivity + T3324");
        NS_TEST_ASSERT_MSG_EQ(wasInEdrxAt1s, true, "UE must enter eDRX sleep after PTW");
        NS_TEST_ASSERT_MSG_EQ(wokeOnMoData, true, "MO UL data must wake UE immediately from PSM");
        NS_TEST_ASSERT_MSG_LT(psmE.totalEnergyJoules,
                              activeE.totalEnergyJoules * 0.5,
                              "PSM must significantly reduce UE energy consumption");
        NS_TEST_ASSERT_MSG_LT(edrxE.totalEnergyJoules,
                              activeE.totalEnergyJoules * 0.6,
                              "eDRX must significantly reduce UE energy consumption");
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 4-step RACH procedure across CE levels and PRACH collision detection.
 */
class EmtcRachCeLevelsAndCollisionTestCase : public TestCase
{
  public:
    EmtcRachCeLevelsAndCollisionTestCase()
        : TestCase("eMTC 4-step RACH with CE levels and collision resolution")
    {
    }

  private:
    void DoRun() override
    {
        NodeContainer enbNodes;
        enbNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(2);

        MobilityHelper mob;
        Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
        pos->Add(Vector(0.0, 0.0, 25.0));
        pos->Add(Vector(300.0, 0.0, 1.5));
        pos->Add(Vector(600.0, 0.0, 1.5));
        mob.SetPositionAllocator(pos);
        mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        mob.Install(enbNodes);
        mob.Install(ueNodes);

        Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
        helper->SetCarrierConfiguration(1.8e9, 1.71e9, 25);
        NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->AssignStreams(enbDevs, 10);
        helper->AssignStreams(ueDevs, 20);

        Ptr<EmtcEnbNetDevice> enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevs.Get(0));
        helper->AttachViaRach(ueDevs, enbDev, MilliSeconds(100), MilliSeconds(15));

        Simulator::Stop(Seconds(2.0));
        Simulator::Run();

        Ptr<EmtcUeNetDevice> ue0 = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
        Ptr<EmtcUeNetDevice> ue1 = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(1));
        EmtcRrcState s0 = ue0->GetRrc()->GetState();
        EmtcRrcState s1 = ue1->GetRrc()->GetState();
        uint16_t rnti0 = ue0->GetRrc()->GetRnti();
        uint16_t rnti1 = ue1->GetRrc()->GetRnti();
        uint64_t rachSuccess = enbDev->GetMac()->GetRachSuccessCount();

        Simulator::Destroy();

        NS_TEST_ASSERT_MSG_EQ(s0, EmtcRrcState::RRC_CONNECTED, "UE 0 connected via RACH");
        NS_TEST_ASSERT_MSG_EQ(s1, EmtcRrcState::RRC_CONNECTED, "UE 1 connected via RACH");
        NS_TEST_ASSERT_MSG_NE(rnti0, 0, "UE 0 got valid RNTI");
        NS_TEST_ASSERT_MSG_NE(rnti1, 0, "UE 1 got valid RNTI");
        NS_TEST_ASSERT_MSG_NE(rnti0, rnti1, "Distinct RNTIs assigned");
        NS_TEST_ASSERT_MSG_EQ(rachSuccess, 2u, "eNB recorded 2 RACH completions");
    }
};

/**
 * @ingroup emtc-tests
 * @brief End-to-end IPv4 UDP delivery for Cat-M1 HD-FDD and Cat-M2 FD-FDD across RR/PF/CE-Aware schedulers.
 */
class EmtcTnEndToEndUdpAndSchedulerTestCase : public TestCase
{
  public:
    EmtcTnEndToEndUdpAndSchedulerTestCase()
        : TestCase("eMTC TN end-to-end IPv4 UDP with Cat-M1 HD-FDD, Cat-M2 FD-FDD, and schedulers")
    {
    }

  private:
    void RunSchedulerCase(const std::string& schedType, EmtcUeCategory cat, EmtcDuplexMode duplex)
    {
        NodeContainer enbNodes;
        enbNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(2);
        Ptr<Node> remoteHost = CreateObject<Node>();

        MobilityHelper mob;
        Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
        pos->Add(Vector(0.0, 0.0, 25.0));
        pos->Add(Vector(250.0, 0.0, 1.5));
        pos->Add(Vector(400.0, 100.0, 1.5));
        mob.SetPositionAllocator(pos);
        mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        mob.Install(enbNodes);
        mob.Install(ueNodes);

        Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
        helper->SetCarrierConfiguration(1.8e9, 1.71e9, 25);
        helper->SetSchedulerType(schedType);
        helper->SetUeCapabilities(cat, duplex);

        NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->AssignStreams(enbDevs, 70);
        helper->AssignStreams(ueDevs, 80);

        Ptr<EmtcEnbNetDevice> enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevs.Get(0));
        helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

        Ptr<EmtcCoreGateway> core = CreateObject<EmtcCoreGateway>();
        Ipv4InterfaceContainer ueIfs = core->SetupIpConnectivity(enbDev, ueDevs, remoteHost);

        UdpServerHelper ulSrv0H(5000);
        ApplicationContainer ulSrv0 = ulSrv0H.Install(remoteHost);
        ulSrv0.Start(Seconds(0.0));
        ulSrv0.Stop(Seconds(2.5));

        UdpClientHelper ulCli0H(core->GetRemoteHostAddress(), 5000);
        ulCli0H.SetAttribute("MaxPackets", UintegerValue(8));
        ulCli0H.SetAttribute("Interval", TimeValue(MilliSeconds(120)));
        ulCli0H.SetAttribute("PacketSize", UintegerValue(120));
        ApplicationContainer ulCli0 = ulCli0H.Install(ueNodes.Get(0));
        ulCli0.Start(MilliSeconds(100));
        ulCli0.Stop(Seconds(2.0));

        UdpServerHelper dlSrv1H(6001);
        ApplicationContainer dlSrv1 = dlSrv1H.Install(ueNodes.Get(1));
        dlSrv1.Start(Seconds(0.0));
        dlSrv1.Stop(Seconds(2.5));

        UdpClientHelper dlCli1H(ueIfs.GetAddress(1), 6001);
        dlCli1H.SetAttribute("MaxPackets", UintegerValue(8));
        dlCli1H.SetAttribute("Interval", TimeValue(MilliSeconds(120)));
        dlCli1H.SetAttribute("PacketSize", UintegerValue(120));
        ApplicationContainer dlCli1 = dlCli1H.Install(remoteHost);
        dlCli1.Start(MilliSeconds(150));
        dlCli1.Stop(Seconds(2.0));

        Simulator::Stop(Seconds(2.5));
        Simulator::Run();

        uint32_t ulRx = DynamicCast<UdpServer>(ulSrv0.Get(0))->GetReceived();
        uint32_t dlRx = DynamicCast<UdpServer>(dlSrv1.Get(0))->GetReceived();
        uint64_t hdDrops = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0))->GetPhy()->GetHdFddConflictDropCount();

        Simulator::Destroy();

        NS_TEST_ASSERT_MSG_GT(ulRx, 4u, "UL UDP packets delivered with " << schedType);
        NS_TEST_ASSERT_MSG_GT(dlRx, 4u, "DL UDP packets delivered with " << schedType);
        NS_TEST_ASSERT_MSG_EQ(hdDrops, 0u, "Scheduler avoids HD-FDD DL/UL conflicts");
    }

    void DoRun() override
    {
        RunSchedulerCase("ns3::EmtcRrScheduler", EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);
        RunSchedulerCase("ns3::EmtcPfScheduler", EmtcUeCategory::CAT_M2, EmtcDuplexMode::FD_FDD);
        RunSchedulerCase("ns3::EmtcCeAwareScheduler", EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.211 Sec. 6.2.7 narrowband PRB indexing for 1.4 MHz (6 PRB) and all
 *        standard LTE bandwidths, and full-power TX PSD generation without PRB truncation.
 */
class EmtcNarrowband1p4MhzTestCase : public TestCase
{
  public:
    EmtcNarrowband1p4MhzTestCase()
        : TestCase("eMTC 1.4 MHz (6 PRB) narrowband start PRB and TX PSD power conservation")
    {
    }

  private:
    void DoRun() override
    {
        // 3GPP TS 36.211 Sec. 6.2.7: i_0 = floor(N_RB / 2) - 3 * N_NB.
        // For N_RB = 6 (1.4 MHz), N_NB = 1 => i_0 = 3 - 3 = 0, NB 0 spans PRBs 0..5.
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetNumNarrowbands(6),
                              1,
                              "1.4 MHz (6 PRB) carrier must have 1 narrowband");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetNarrowbandStartPrb(0, 6),
                              0,
                              "1.4 MHz (6 PRB) NB 0 must start at PRB 0 (i_0 = 0)");

        // Allocated PRBs for 1.4 MHz must stay within [0, 5] without out-of-range indices.
        const std::vector<uint16_t> fullNbPrbs = EmtcCommon::GetAllocatedPrbs(0, 1, 6, 6);
        NS_TEST_ASSERT_MSG_EQ(fullNbPrbs.size(),
                              6u,
                              "1.4 MHz full narrowband allocation must contain 6 PRBs");
        for (uint16_t i = 0; i < 6; ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(fullNbPrbs[i],
                                  i,
                                  "1.4 MHz NB 0 PRB index mismatch at position " << i);
        }

        const std::vector<uint16_t> singlePrb = EmtcCommon::GetAllocatedPrbs(0, 1, 1, 6);
        NS_TEST_ASSERT_MSG_EQ(singlePrb.size(), 1u, "Single-PRB allocation size must be 1");
        NS_TEST_EXPECT_MSG_EQ(singlePrb[0], 0, "1.4 MHz 1-PRB allocation must start at PRB 0");

        // Verify TX PSD covers all 6 carrier PRBs with zero silent power drop.
        const double carrierFreqHz = 1.8e9;
        const double txPowerDbm = 23.0;
        const double noiseFigureDb = 7.0;
        Ptr<SpectrumValue> txPsd = EmtcSpectrumValueHelper::CreateTxPowerSpectralDensity(
            carrierFreqHz,
            6,
            txPowerDbm,
            fullNbPrbs);
        NS_TEST_ASSERT_MSG_EQ(txPsd->GetValuesN(),
                              6u,
                              "1.4 MHz SpectrumModel must have 6 PRB bands");

        const double expectedPsdWattsPerHz =
            EmtcCommon::DbmToWatts(txPowerDbm) / (6.0 * EMTC_PRB_BANDWIDTH_HZ);
        for (uint16_t prb = 0; prb < 6; ++prb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL((*txPsd)[prb],
                                      expectedPsdWattsPerHz,
                                      expectedPsdWattsPerHz * 1e-6,
                                      "1.4 MHz TX PSD must be uniform across PRB " << prb);
        }

        const std::vector<uint16_t> allCarrierPrbs = {0, 1, 2, 3, 4, 5};
        const double rxPowerFromAllocDbm =
            EmtcSpectrumValueHelper::ComputeRxPowerDbm(txPsd, fullNbPrbs);
        const double rxPowerAllPrbsDbm =
            EmtcSpectrumValueHelper::ComputeRxPowerDbm(txPsd, allCarrierPrbs);
        NS_TEST_EXPECT_MSG_EQ_TOL(rxPowerFromAllocDbm,
                                  txPowerDbm,
                                  1e-6,
                                  "1.4 MHz TX power across allocated PRBs must match txPowerDbm");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxPowerAllPrbsDbm,
                                  txPowerDbm,
                                  1e-6,
                                  "1.4 MHz TX power across PRBs 0..5 must match txPowerDbm");

        Ptr<SpectrumValue> noisePsd =
            EmtcSpectrumValueHelper::CreateNoisePowerSpectralDensity(carrierFreqHz,
                                                                     6,
                                                                     noiseFigureDb);
        const double expectedSnrLinear =
            expectedPsdWattsPerHz /
            EmtcCommon::DbmToWatts(EMTC_THERMAL_NOISE_DBM_PER_HZ + noiseFigureDb);
        const double avgSnrLinear = EmtcSpectrumValueHelper::ComputeAverageSinrLinear(
            txPsd,
            noisePsd,
            nullptr,
            allCarrierPrbs);
        NS_TEST_EXPECT_MSG_EQ_TOL(avgSnrLinear,
                                  expectedSnrLinear,
                                  expectedSnrLinear * 1e-6,
                                  "1.4 MHz average linear SNR across PRBs 0..5 must not drop");

        // Regression check for all standard LTE bandwidths per 3GPP TS 36.211 Sec. 6.2.7.
        struct BwExpectation
        {
            uint16_t systemPrbs;                  ///< LTE carrier bandwidth in PRBs
            std::vector<uint16_t> expectedStarts; ///< Expected start PRB per narrowband
        };

        const std::vector<BwExpectation> cases = {
            {6, {0}},
            {15, {1, 8}},
            {25, {0, 6, 13, 19}},
            {50, {1, 7, 13, 19, 25, 31, 37, 43}},
            {75, {1, 7, 13, 19, 25, 31, 38, 44, 50, 56, 62, 68}},
            {100, {2, 8, 14, 20, 26, 32, 38, 44, 50, 56, 62, 68, 74, 80, 86, 92}},
        };

        for (const auto& c : cases)
        {
            const uint8_t numNbs = EmtcCommon::GetNumNarrowbands(c.systemPrbs);
            NS_TEST_ASSERT_MSG_EQ(static_cast<std::size_t>(numNbs),
                                  c.expectedStarts.size(),
                                  "Unexpected narrowband count for systemPrbs=" << c.systemPrbs);
            for (uint8_t nb = 0; nb < numNbs; ++nb)
            {
                const uint16_t start = EmtcCommon::GetNarrowbandStartPrb(nb, c.systemPrbs);
                NS_TEST_EXPECT_MSG_EQ(start,
                                      c.expectedStarts[nb],
                                      "Start PRB mismatch for systemPrbs="
                                          << c.systemPrbs << " nb=" << static_cast<uint32_t>(nb));
                const uint16_t endPrbExclusive =
                    static_cast<uint16_t>(start + EMTC_PRBS_PER_NARROWBAND);
                NS_TEST_EXPECT_MSG_LT_OR_EQ(endPrbExclusive,
                                            c.systemPrbs,
                                            "Narrowband exceeds carrier bounds for systemPrbs="
                                                << c.systemPrbs);
            }
        }
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.213 Table 7.1.7.2.1-1 exact TBS entries, separate UL PUSCH MCS table
 *        (Table 8.6.1-1 vs DL Table 7.1.7.1-1), Cat-M2 UL 16QAM cap, and TBS-aligned BLER.
 */
class EmtcTbsUlMcsAndBlerAlignmentTestCase : public TestCase
{
  public:
    EmtcTbsUlMcsAndBlerAlignmentTestCase()
        : TestCase("eMTC TS 36.213 TBS table, UL MCS Table 8.6.1-1 16QAM cap, and TBS-BLER alignment")
    {
    }

  private:
    void DoRun() override
    {
        // 1. Verify exact 3GPP TS 36.213 Table 7.1.7.2.1-1 entries across all corrected rows.
        struct TbsExpectation
        {
            uint8_t mcs;            ///< MCS index
            uint8_t numPrbs;        ///< Allocated PRB count (1..24)
            EmtcUeCategory cat;     ///< UE category
            EmtcDirection dir;      ///< Link direction
            uint16_t expectedBits;  ///< Normative TS 36.213 Table 7.1.7.2.1-1 TBS in bits
            const char* desc;       ///< Failure message label
        };

        const std::vector<TbsExpectation> tbsCases = {
            // I_TBS = 0 (MCS 0, DL & UL)
            {0, 15, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 392, "I_TBS=0 N_PRB=15 DL"},
            {0, 19, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 504, "I_TBS=0 N_PRB=19 DL"},
            {0, 20, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 536, "I_TBS=0 N_PRB=20 DL"},
            {0, 23, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 616, "I_TBS=0 N_PRB=23 DL"},
            {0, 24, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 648, "I_TBS=0 N_PRB=24 DL"},
            {0, 24, EmtcUeCategory::CAT_M2, EmtcDirection::UPLINK, 648, "I_TBS=0 N_PRB=24 UL"},
            // I_TBS = 4 (MCS 4)
            {4, 24, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 1736, "I_TBS=4 N_PRB=24 DL"},
            // I_TBS = 5 (MCS 5)
            {5, 21, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 1864, "I_TBS=5 N_PRB=21 DL"},
            {5, 23, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 2024, "I_TBS=5 N_PRB=23 DL"},
            // I_TBS = 6 (MCS 6): normative TS 36.213 Table 7.1.7.2.1-1 value at N_PRB=1 is 328
            {6, 1, EmtcUeCategory::CAT_M1, EmtcDirection::DOWNLINK, 328, "I_TBS=6 N_PRB=1 DL"},
            {6, 1, EmtcUeCategory::CAT_M1, EmtcDirection::UPLINK, 328, "I_TBS=6 N_PRB=1 UL"},
            // I_TBS = 7 (MCS 7)
            {7, 14, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 1672, "I_TBS=7 N_PRB=14 DL"},
            {7, 15, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 1800, "I_TBS=7 N_PRB=15 DL"},
            {7, 16, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 1928, "I_TBS=7 N_PRB=16 DL"},
            {7, 21, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 2536, "I_TBS=7 N_PRB=21 DL"},
            {7, 22, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 2664, "I_TBS=7 N_PRB=22 DL"},
            {7, 23, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 2792, "I_TBS=7 N_PRB=23 DL"},
            // I_TBS = 12 (MCS 13 in both Table 7.1.7.1-1 and Table 8.6.1-1)
            {13, 15, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 3368, "I_TBS=12 N_PRB=15 DL"},
            {13, 22, EmtcUeCategory::CAT_M2, EmtcDirection::UPLINK, 4968, "I_TBS=12 N_PRB=22 UL"},
            // I_TBS = 13 (MCS 14 UL)
            {14, 21, EmtcUeCategory::CAT_M2, EmtcDirection::UPLINK, 5352, "I_TBS=13 N_PRB=21 UL"},
            // I_TBS = 14 (MCS 15 UL)
            {15, 22, EmtcUeCategory::CAT_M2, EmtcDirection::UPLINK, 6200, "I_TBS=14 N_PRB=22 UL"},
            {15, 23, EmtcUeCategory::CAT_M2, EmtcDirection::UPLINK, 6456, "I_TBS=14 N_PRB=23 UL"},
            // I_TBS = 16 (MCS 17 UL per Table 8.6.1-1)
            {17, 21, EmtcUeCategory::CAT_M2, EmtcDirection::UPLINK, 6712, "I_TBS=16 N_PRB=21 UL"},
            // I_TBS = 17 (MCS 18 UL per Table 8.6.1-1)
            {18, 15, EmtcUeCategory::CAT_M2, EmtcDirection::UPLINK, 5352, "I_TBS=17 N_PRB=15 UL"},
            {18, 19, EmtcUeCategory::CAT_M2, EmtcDirection::UPLINK, 6712, "I_TBS=17 N_PRB=19 UL"},
            // I_TBS = 18 (MCS 20 DL per Table 7.1.7.1-1; MCS 19 UL per Table 8.6.1-1)
            {20, 9, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 3624, "I_TBS=18 N_PRB=9 DL"},
            {19, 9, EmtcUeCategory::CAT_M2, EmtcDirection::UPLINK, 3624, "I_TBS=18 N_PRB=9 UL"},
            // I_TBS = 21 (MCS 23 DL per Table 7.1.7.1-1)
            {23, 2, EmtcUeCategory::CAT_M2, EmtcDirection::DOWNLINK, 1000, "I_TBS=21 N_PRB=2 DL"},
        };

        for (const auto& tc : tbsCases)
        {
            const uint16_t bits =
                EmtcCommon::GetTbsBits(tc.mcs, tc.numPrbs, tc.cat, EmtcCeMode::CE_MODE_A, tc.dir);
            const uint16_t bytes =
                EmtcCommon::GetTbsBytes(tc.mcs, tc.numPrbs, tc.cat, EmtcCeMode::CE_MODE_A, tc.dir);
            NS_TEST_EXPECT_MSG_EQ(bits,
                                  tc.expectedBits,
                                  "TS 36.213 Table 7.1.7.2.1-1 mismatch for " << tc.desc);
            NS_TEST_EXPECT_MSG_EQ(bytes,
                                  static_cast<uint16_t>(tc.expectedBits / 8),
                                  "GetTbsBytes mismatch for " << tc.desc);
        }

        // 2. Separate UL PUSCH MCS table (TS 36.213 Table 8.6.1-1) vs DL PDSCH (Table 7.1.7.1-1).
        // MCS 10: DL maps to I_TBS=9 (16QAM), UL maps to I_TBS=10 (QPSK).
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(9,
                                                     4,
                                                     EmtcUeCategory::CAT_M1,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::DOWNLINK),
                              616,
                              "DL MCS 9 N_PRB=4 uses I_TBS=9 (616 bits)");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(10,
                                                     4,
                                                     EmtcUeCategory::CAT_M1,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::DOWNLINK),
                              616,
                              "DL MCS 10 N_PRB=4 uses I_TBS=9 (616 bits)");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(10,
                                                     4,
                                                     EmtcUeCategory::CAT_M1,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::UPLINK),
                              680,
                              "UL MCS 10 N_PRB=4 uses Table 8.6.1-1 I_TBS=10 (680 bits)");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(11,
                                                     4,
                                                     EmtcUeCategory::CAT_M1,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::UPLINK),
                              680,
                              "UL MCS 11 N_PRB=4 shares Table 8.6.1-1 I_TBS=10 (680 bits)");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(10,
                                                     5,
                                                     EmtcUeCategory::CAT_M1,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::DOWNLINK),
                              776,
                              "DL MCS 10 N_PRB=5 uses I_TBS=9 (776 bits)");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(10,
                                                     5,
                                                     EmtcUeCategory::CAT_M1,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::UPLINK),
                              872,
                              "UL MCS 10 N_PRB=5 uses Table 8.6.1-1 I_TBS=10 (872 bits)");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(10,
                                                     24,
                                                     EmtcUeCategory::CAT_M2,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::DOWNLINK),
                              3752,
                              "Cat-M2 DL MCS 10 N_PRB=24 uses I_TBS=9 (3752 bits)");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(10,
                                                     24,
                                                     EmtcUeCategory::CAT_M2,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::UPLINK),
                              4264,
                              "Cat-M2 UL MCS 10 N_PRB=24 uses Table 8.6.1-1 I_TBS=10 (4264 bits)");

        // MCS 16..20: DL MCS 17..20 are 64QAM (I_TBS=15..18); UL MCS 17..20 are 16QAM (I_TBS=16..19).
        const std::array<uint16_t, 5> expectedDlPrb6 = {1800, 1800, 1928, 2152, 2344};
        const std::array<uint16_t, 5> expectedUlPrb6 = {1800, 1928, 2152, 2344, 2600};
        for (uint8_t idx = 0; idx < 5; ++idx)
        {
            const uint8_t mcs = static_cast<uint8_t>(16 + idx);
            NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(mcs,
                                                         6,
                                                         EmtcUeCategory::CAT_M2,
                                                         EmtcCeMode::CE_MODE_A,
                                                         EmtcDirection::DOWNLINK),
                                  expectedDlPrb6[idx],
                                  "Cat-M2 DL N_PRB=6 Table 7.1.7.1-1 mismatch at MCS="
                                      << static_cast<uint32_t>(mcs));
            NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(mcs,
                                                         6,
                                                         EmtcUeCategory::CAT_M2,
                                                         EmtcCeMode::CE_MODE_A,
                                                         EmtcDirection::UPLINK),
                                  expectedUlPrb6[idx],
                                  "Cat-M2 UL N_PRB=6 Table 8.6.1-1 mismatch at MCS="
                                      << static_cast<uint32_t>(mcs));
        }

        // 3. Cat-M2 UL 16QAM cap: eMTC UL forbids 64QAM (Table 8.6.1-1 MCS 21..24 clamp to MCS 20).
        for (uint8_t mcs = 20; mcs <= 24; ++mcs)
        {
            NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(mcs,
                                                         6,
                                                         EmtcUeCategory::CAT_M2,
                                                         EmtcCeMode::CE_MODE_A,
                                                         EmtcDirection::UPLINK),
                                  2600,
                                  "Cat-M2 UL N_PRB=6 must cap at 16QAM MCS 20 (I_TBS=19, 2600 bits) for MCS="
                                      << static_cast<uint32_t>(mcs));
            NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(mcs,
                                                         10,
                                                         EmtcUeCategory::CAT_M2,
                                                         EmtcCeMode::CE_MODE_A,
                                                         EmtcDirection::UPLINK),
                                  4264,
                                  "Cat-M2 UL N_PRB=10 must cap at 16QAM MCS 20 (I_TBS=19, 4264 bits) for MCS="
                                      << static_cast<uint32_t>(mcs));
            NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(mcs,
                                                         16,
                                                         EmtcUeCategory::CAT_M2,
                                                         EmtcCeMode::CE_MODE_A,
                                                         EmtcDirection::UPLINK),
                                  6968,
                                  "Cat-M2 UL N_PRB=16 reaches max 6968 bits with 16QAM for MCS="
                                      << static_cast<uint32_t>(mcs));
        }
        // Contrast: Cat-M2 DL permits 64QAM up to MCS 24 (I_TBS=22 -> 3240 bits at N_PRB=6).
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(24,
                                                     6,
                                                     EmtcUeCategory::CAT_M2,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::DOWNLINK),
                              3240,
                              "Cat-M2 DL N_PRB=6 permits 64QAM MCS 24 (I_TBS=22, 3240 bits)");

        // 4. Valid Table 7.1.7.2.1-1 capping (no non-table min(rawTbs, capBits) truncation)
        //    and TBS-aligned BLER evaluation in EmtcErrorModel::ComputeDataBler.
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(14,
                                                     4,
                                                     EmtcUeCategory::CAT_M1,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::DOWNLINK),
                              1000,
                              "Cat-M1 reaches 1000 bits at valid entry N_PRB=4, MCS=14 (I_TBS=13)");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(11,
                                                     6,
                                                     EmtcUeCategory::CAT_M1,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::DOWNLINK),
                              936,
                              "Cat-M1 N_PRB=6 MCS 11 steps down from 1032 to valid entry 936 bits");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(10,
                                                     6,
                                                     EmtcUeCategory::CAT_M1,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::UPLINK),
                              936,
                              "Cat-M1 UL N_PRB=6 MCS 10 (raw I_TBS=10 -> 1032) steps down to 936 bits");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(20,
                                                     10,
                                                     EmtcUeCategory::CAT_M2,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::DOWNLINK),
                              4008,
                              "Cat-M2 DL reaches 4008 bits at valid entry N_PRB=10, MCS=20 (I_TBS=18)");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(11,
                                                     24,
                                                     EmtcUeCategory::CAT_M2,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::DOWNLINK),
                              3752,
                              "Cat-M2 DL N_PRB=24 MCS 11 steps down from 4264 to valid entry 3752 bits");
        NS_TEST_EXPECT_MSG_EQ(EmtcCommon::GetTbsBits(24,
                                                     24,
                                                     EmtcUeCategory::CAT_M2,
                                                     EmtcCeMode::CE_MODE_A,
                                                     EmtcDirection::UPLINK),
                              6968,
                              "Cat-M2 UL N_PRB=24 caps at valid Table 7.1.7.2.1-1 entry 6968 bits");

        struct ErrorModelGuard
        {
            Ptr<EmtcErrorModel> model; ///< Managed EmtcErrorModel instance

            ~ErrorModelGuard()
            {
                if (model)
                {
                    model->Dispose();
                    model = nullptr;
                }
                Simulator::Destroy();
            }
        };

        ErrorModelGuard guard{CreateObject<EmtcErrorModel>()};
        Ptr<EmtcErrorModel> em = guard.model;

        // Cat-M1 (6 PRBs), CE Mode A: MCS 15 caps TBS to 936 bits (117 bytes, effective I_TBS=9).
        // At 8.0 dB SINR, BLER must reflect effective TBS (< 0.05), not raw MCS 15 threshold (11.2 dB -> ~0.999).
        const uint16_t m1CappedBytes = EmtcCommon::GetTbsBytes(15,
                                                               6,
                                                               EmtcUeCategory::CAT_M1,
                                                               EmtcCeMode::CE_MODE_A,
                                                               EmtcDirection::DOWNLINK);
        NS_TEST_EXPECT_MSG_EQ(m1CappedBytes, 117, "Cat-M1 N_PRB=6 capped TBS is 117 bytes");
        const double blerM1CappedAt8Db = em->ComputeDataBler(EmtcCommon::DbToLinear(8.0),
                                                             15,
                                                             m1CappedBytes,
                                                             EmtcCeMode::CE_MODE_A,
                                                             EmtcUeCategory::CAT_M1);
        const double blerM1CappedAt2Db = em->ComputeDataBler(EmtcCommon::DbToLinear(2.0),
                                                             15,
                                                             m1CappedBytes,
                                                             EmtcCeMode::CE_MODE_A,
                                                             EmtcUeCategory::CAT_M1);
        NS_TEST_EXPECT_MSG_LT(blerM1CappedAt8Db,
                              0.05,
                              "Cat-M1 MCS 15 with 936-bit capped TBS must decode reliably at 8.0 dB");
        NS_TEST_EXPECT_MSG_GT(blerM1CappedAt2Db,
                              0.90,
                              "Cat-M1 MCS 15 with 936-bit capped TBS must fail at 2.0 dB");

        // Cat-M2 DL (24 PRBs), CE Mode A: MCS 24 caps TBS to 3752 bits (469 bytes, effective I_TBS=9).
        // At 10.0 dB SINR, BLER must reflect effective TBS (< 0.01), not raw MCS 24 threshold (22.0 dB -> 1.0).
        const uint16_t m2DlCappedBytes = EmtcCommon::GetTbsBytes(24,
                                                                 24,
                                                                 EmtcUeCategory::CAT_M2,
                                                                 EmtcCeMode::CE_MODE_A,
                                                                 EmtcDirection::DOWNLINK);
        NS_TEST_EXPECT_MSG_EQ(m2DlCappedBytes, 469, "Cat-M2 DL N_PRB=24 capped TBS is 469 bytes");
        const double blerM2DlCappedAt10Db = em->ComputeDataBler(EmtcCommon::DbToLinear(10.0),
                                                                24,
                                                                m2DlCappedBytes,
                                                                EmtcCeMode::CE_MODE_A,
                                                                EmtcUeCategory::CAT_M2);
        const double blerM2DlCappedAt2Db = em->ComputeDataBler(EmtcCommon::DbToLinear(2.0),
                                                               24,
                                                               m2DlCappedBytes,
                                                               EmtcCeMode::CE_MODE_A,
                                                               EmtcUeCategory::CAT_M2);
        NS_TEST_EXPECT_MSG_LT(blerM2DlCappedAt10Db,
                              0.01,
                              "Cat-M2 DL MCS 24 with 3752-bit capped TBS must decode reliably at 10.0 dB");
        NS_TEST_EXPECT_MSG_GT(blerM2DlCappedAt2Db,
                              0.90,
                              "Cat-M2 DL MCS 24 with 3752-bit capped TBS must fail at 2.0 dB");

        // Cat-M2 UL (24 PRBs), CE Mode A: MCS 20/24 cap TBS to 6968 bits (871 bytes, effective I_TBS=14 / MCS 15).
        // At 14.0 dB SINR, BLER must reflect effective I_TBS=14 (< 0.05), not MCS 20 (17 dB) or MCS 24 (22 dB).
        const uint16_t m2UlCappedBytes = EmtcCommon::GetTbsBytes(20,
                                                                 24,
                                                                 EmtcUeCategory::CAT_M2,
                                                                 EmtcCeMode::CE_MODE_A,
                                                                 EmtcDirection::UPLINK);
        NS_TEST_EXPECT_MSG_EQ(m2UlCappedBytes, 871, "Cat-M2 UL N_PRB=24 capped TBS is 871 bytes");
        for (uint8_t reqMcs : {uint8_t{20}, uint8_t{24}})
        {
            const double blerAt14Db = em->ComputeDataBler(EmtcCommon::DbToLinear(14.0),
                                                          reqMcs,
                                                          m2UlCappedBytes,
                                                          EmtcCeMode::CE_MODE_A,
                                                          EmtcUeCategory::CAT_M2);
            const double blerAt8Db = em->ComputeDataBler(EmtcCommon::DbToLinear(8.0),
                                                         reqMcs,
                                                         m2UlCappedBytes,
                                                         EmtcCeMode::CE_MODE_A,
                                                         EmtcUeCategory::CAT_M2);
            NS_TEST_EXPECT_MSG_LT(blerAt14Db,
                                  0.05,
                                  "Cat-M2 UL 6968-bit capped TBS must decode reliably at 14.0 dB for MCS="
                                      << static_cast<uint32_t>(reqMcs));
            NS_TEST_EXPECT_MSG_GT(blerAt8Db,
                                  0.90,
                                  "Cat-M2 UL 6968-bit capped TBS must fail at 8.0 dB for MCS="
                                      << static_cast<uint32_t>(reqMcs));
        }

        // Unclamped MCS monotonicity sanity checks for Cat-M1 (6 PRBs) and Cat-M2 (24 PRBs).
        const double blerM1Mcs0 = em->ComputeDataBler(EmtcCommon::DbToLinear(1.0),
                                                      0,
                                                      19,
                                                      EmtcCeMode::CE_MODE_A,
                                                      EmtcUeCategory::CAT_M1);
        const double blerM1Mcs5 = em->ComputeDataBler(EmtcCommon::DbToLinear(1.0),
                                                      5,
                                                      63,
                                                      EmtcCeMode::CE_MODE_A,
                                                      EmtcUeCategory::CAT_M1);
        const double blerM1Mcs9 = em->ComputeDataBler(EmtcCommon::DbToLinear(1.0),
                                                      9,
                                                      117,
                                                      EmtcCeMode::CE_MODE_A,
                                                      EmtcUeCategory::CAT_M1);
        NS_TEST_EXPECT_MSG_LT(blerM1Mcs0, 0.01, "Unclamped Cat-M1 MCS 0 at 1.0 dB decodes cleanly");
        NS_TEST_EXPECT_MSG_LT(blerM1Mcs0, blerM1Mcs5, "Cat-M1 BLER increases from MCS 0 to MCS 5");
        NS_TEST_EXPECT_MSG_LT(blerM1Mcs5, blerM1Mcs9, "Cat-M1 BLER increases from MCS 5 to MCS 9");
        NS_TEST_EXPECT_MSG_GT(blerM1Mcs9, 0.95, "Unclamped Cat-M1 MCS 9 at 1.0 dB fails");

        const double blerM2Mcs0 = em->ComputeDataBler(EmtcCommon::DbToLinear(5.0),
                                                      0,
                                                      81,
                                                      EmtcCeMode::CE_MODE_A,
                                                      EmtcUeCategory::CAT_M2);
        const double blerM2Mcs7 = em->ComputeDataBler(EmtcCommon::DbToLinear(5.0),
                                                      7,
                                                      373,
                                                      EmtcCeMode::CE_MODE_A,
                                                      EmtcUeCategory::CAT_M2);
        const double blerM2Mcs14 = em->ComputeDataBler(EmtcCommon::DbToLinear(5.0),
                                                       14,
                                                       775,
                                                       EmtcCeMode::CE_MODE_A,
                                                       EmtcUeCategory::CAT_M2);
        NS_TEST_EXPECT_MSG_LT(blerM2Mcs0, 0.01, "Unclamped Cat-M2 MCS 0 at 5.0 dB decodes cleanly");
        NS_TEST_EXPECT_MSG_LT(blerM2Mcs0, blerM2Mcs7, "Cat-M2 BLER increases from MCS 0 to MCS 7");
        NS_TEST_EXPECT_MSG_LT(blerM2Mcs7, blerM2Mcs14, "Cat-M2 BLER increases from MCS 7 to MCS 14");
        NS_TEST_EXPECT_MSG_GT(blerM2Mcs14, 0.95, "Unclamped Cat-M2 MCS 14 at 5.0 dB fails");
    }
};

namespace
{

/**
 * @brief Lightweight deterministic PHY-level eNB-UE loopback harness with RAII cleanup.
 *
 * Uses zero propagation delay and deterministic fixed pathloss so TX/RX subframe timing
 * boundaries and residual timing ISI penalties can be verified without stochastic channel noise.
 */
struct EmtcPhyLoopbackRig
{
    static constexpr double kDlFreqHz = 1.8e9;   ///< Downlink carrier frequency (Hz)
    static constexpr double kUlFreqHz = 1.71e9;  ///< Uplink carrier frequency (Hz)
    static constexpr uint16_t kSystemPrbs = 25;  ///< 5 MHz carrier (4 narrowbands)
    static constexpr uint16_t kCellId = 1;       ///< Serving cell ID
    static constexpr uint16_t kRnti = 7;         ///< UE C-RNTI
    static constexpr double kPathlossDb = 110.0; ///< Deterministic channel pathloss (dB)

    Ptr<Node> enbNode;                   ///< eNB node
    Ptr<Node> ueNode;                    ///< UE node
    Ptr<MultiModelSpectrumChannel> dlCh; ///< Downlink spectrum channel
    Ptr<MultiModelSpectrumChannel> ulCh; ///< Uplink spectrum channel
    Ptr<EmtcSpectrumPhy> enbDlSpec;      ///< eNB DL SpectrumPhy
    Ptr<EmtcSpectrumPhy> enbUlSpec;      ///< eNB UL SpectrumPhy
    Ptr<EmtcSpectrumPhy> ulProbeSpec;    ///< Passive UL SpectrumPhy probe on ulCh
    Ptr<EmtcSpectrumPhy> ueDlSpec;       ///< UE DL SpectrumPhy
    Ptr<EmtcSpectrumPhy> ueUlSpec;       ///< UE UL SpectrumPhy
    Ptr<EmtcEnbPhy> enbPhy;              ///< eNB PHY under test
    Ptr<EmtcUePhy> uePhy;                ///< UE PHY under test
    Ptr<EmtcNtnModel> ntnModel;          ///< Optional NTN model

    /**
     * @brief Construct and wire a deterministic TN (or zenith GEO NTN) eNB-UE PHY pair.
     *
     * @param duplex UE duplex mode (HD_FDD or FD_FDD).
     * @param switchGuard HD-FDD switching guard duration.
     * @param enableGeoNtn If true, configure zenith GEO regenerative NTN with zero GNSS error.
     */
    EmtcPhyLoopbackRig(EmtcDuplexMode duplex,
                       Time switchGuard = MilliSeconds(1),
                       bool enableGeoNtn = false)
    {
        enbNode = CreateObject<Node>();
        ueNode = CreateObject<Node>();

        if (enableGeoNtn)
        {
            EmtcNtnHelper::InstallGeoSatelliteMobility(enbNode, 0.0, 0.0, 35786.0);
            NodeContainer ueC;
            ueC.Add(ueNode);
            EmtcNtnHelper::InstallGroundUeMobility(ueC, 0.0, 0.0, 0.0);
        }
        else
        {
            MobilityHelper mob;
            Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
            pos->Add(Vector(0.0, 0.0, 25.0));
            pos->Add(Vector(100.0, 0.0, 1.5));
            mob.SetPositionAllocator(pos);
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(enbNode);
            mob.Install(ueNode);
        }

        auto makeChannel = []() {
            auto ch = CreateObject<MultiModelSpectrumChannel>();
            auto loss = CreateObject<FixedRssLossModel>();
            loss->SetAttribute("Rss", DoubleValue(-kPathlossDb));
            ch->AddPropagationLossModel(loss);
            return ch;
        };

        dlCh = makeChannel();
        ulCh = makeChannel();

        auto makeAnt = []() {
            auto ant = CreateObject<IsotropicAntennaModel>();
            ant->SetAttribute("Gain", DoubleValue(0.0));
            return ant;
        };

        Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
        Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();

        enbDlSpec = CreateObject<EmtcSpectrumPhy>();
        enbDlSpec->SetMobility(enbMob);
        enbDlSpec->SetChannel(dlCh);
        enbDlSpec->SetAntenna(makeAnt());

        enbUlSpec = CreateObject<EmtcSpectrumPhy>();
        enbUlSpec->SetMobility(enbMob);
        enbUlSpec->SetChannel(ulCh);
        enbUlSpec->SetAntenna(makeAnt());

        ulProbeSpec = CreateObject<EmtcSpectrumPhy>();
        ulProbeSpec->SetMobility(enbMob);
        ulProbeSpec->SetChannel(ulCh);
        ulProbeSpec->SetAntenna(makeAnt());

        ueDlSpec = CreateObject<EmtcSpectrumPhy>();
        ueDlSpec->SetMobility(ueMob);
        ueDlSpec->SetChannel(dlCh);
        ueDlSpec->SetAntenna(makeAnt());

        ueUlSpec = CreateObject<EmtcSpectrumPhy>();
        ueUlSpec->SetMobility(ueMob);
        ueUlSpec->SetChannel(ulCh);
        ueUlSpec->SetAntenna(makeAnt());

        enbPhy = CreateObject<EmtcEnbPhy>();
        enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
        enbPhy->SetCellId(kCellId);
        enbPhy->SetTxPowerDbm(43.0);
        enbPhy->SetNoiseFigureDb(5.0);
        enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
        enbPhy->GetErrorModel()->AssignStreams(100);

        ulProbeSpec->ConfigureSpectrum(kUlFreqHz, kSystemPrbs, 5.0);

        uePhy = CreateObject<EmtcUePhy>();
        uePhy->SetSpectrumPhys(ueDlSpec, ueUlSpec);
        uePhy->SetCellId(kCellId);
        uePhy->SetImsi(1);
        uePhy->SetRnti(kRnti);
        uePhy->SetUeCategory(EmtcUeCategory::CAT_M1);
        uePhy->SetDuplexMode(duplex);
        uePhy->SetAttribute("HdFddSwitchGuard", TimeValue(switchGuard));
        uePhy->SetTxPowerDbm(23.0);
        uePhy->SetNoiseFigureDb(7.0);
        uePhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
        uePhy->SetServingEnbMobility(enbMob);
        uePhy->GetErrorModel()->AssignStreams(200);

        if (enableGeoNtn)
        {
            ntnModel = CreateObject<EmtcNtnModel>();
            ntnModel->SetOrbitType(EmtcNtnOrbitType::GEO);
            ntnModel->SetPayloadType(EmtcNtnPayloadType::REGENERATIVE);
            ntnModel->SetPreCompensationEnabled(true);
            ntnModel->SetAttribute("GnssPositionErrorStdMeters", DoubleValue(0.0));
            ntnModel->SetAttribute("GnssVelocityErrorStdMps", DoubleValue(0.0));
            ntnModel->SetAttribute("OscillatorAccuracyPpm", DoubleValue(0.0));
            ntnModel->AssignStreams(300);

            enbPhy->SetNtnModel(ntnModel);
            uePhy->SetNtnModel(ntnModel);

            EmtcNtnSib31Config sib31 =
                ntnModel->BuildSib31Config(enbMob,
                                           EmtcNtnModel::GetEcefPosition(ueMob),
                                           kDlFreqHz);
            enbPhy->SetSib31Config(sib31);
            uePhy->ApplySib31Config(sib31);
        }

        ulCh->AddRx(enbUlSpec);
        ulCh->AddRx(ulProbeSpec);
        dlCh->AddRx(ueDlSpec);

        enbPhy->Initialize();
        // Stop periodic SIB broadcasts so test timing is not perturbed by t=0/80ms broadcasts.
        enbPhy->Stop();
        uePhy->Initialize();
    }

    /**
     * @brief Dispose all ns-3 objects and destroy Simulator state before stack captures unwind.
     */
    ~EmtcPhyLoopbackRig()
    {
        if (ulProbeSpec)
        {
            ulProbeSpec->SetRxEndCallback(
                MakeNullCallback<void, Ptr<const EmtcSpectrumSignalParameters>, double, double>());
        }
        if (uePhy)
        {
            uePhy->Dispose();
            uePhy = nullptr;
        }
        if (enbPhy)
        {
            enbPhy->Dispose();
            enbPhy = nullptr;
        }
        if (ulProbeSpec)
        {
            ulProbeSpec->Dispose();
            ulProbeSpec = nullptr;
        }
        if (enbDlSpec)
        {
            enbDlSpec->Dispose();
            enbDlSpec = nullptr;
        }
        if (enbUlSpec)
        {
            enbUlSpec->Dispose();
            enbUlSpec = nullptr;
        }
        if (ueDlSpec)
        {
            ueDlSpec->Dispose();
            ueDlSpec = nullptr;
        }
        if (ueUlSpec)
        {
            ueUlSpec->Dispose();
            ueUlSpec = nullptr;
        }
        if (dlCh)
        {
            dlCh->Dispose();
            dlCh = nullptr;
        }
        if (ulCh)
        {
            ulCh->Dispose();
            ulCh = nullptr;
        }
        if (ntnModel)
        {
            ntnModel->Dispose();
            ntnModel = nullptr;
        }
        enbNode = nullptr;
        ueNode = nullptr;
        Simulator::Destroy();
    }

    EmtcPhyLoopbackRig(const EmtcPhyLoopbackRig&) = delete;
    EmtcPhyLoopbackRig& operator=(const EmtcPhyLoopbackRig&) = delete;

    /**
     * @brief Build a single-subframe unicast DL PDSCH or MPDCCH signal for the UE.
     *
     * @param signalType DL_PDSCH or DL_MPDCCH.
     * @param logicalSf Logical subframe identifier.
     * @param harqProcId HARQ process ID.
     * @param duration Signal duration (default 1 ms).
     * @return Configured EmtcSpectrumSignalParameters.
     */
    Ptr<EmtcSpectrumSignalParameters> MakeDlUnicastSignal(EmtcSignalType signalType,
                                                          uint64_t logicalSf,
                                                          uint8_t harqProcId = 0,
                                                          Time duration = MilliSeconds(1)) const
    {
        std::vector<uint16_t> prbs =
            EmtcCommon::GetAllocatedPrbs(0, 1, EMTC_PRBS_PER_NARROWBAND, kSystemPrbs);
        auto sig = Create<EmtcSpectrumSignalParameters>();
        sig->signalType = signalType;
        sig->cellId = kCellId;
        sig->rnti = kRnti;
        sig->narrowbandIndex = 0;
        sig->activePrbs = prbs;
        sig->harqProcessId = harqProcId;
        sig->ndi = true;
        sig->mcs = 0;
        sig->tbsBytes = 19;
        sig->repetitionIndex = 0;
        sig->totalRepetitions = 1;
        sig->ceMode = EmtcCeMode::CE_MODE_A;
        sig->ueCategory = EmtcUeCategory::CAT_M1;
        sig->logicalSubframe = logicalSf;
        sig->duration = duration;
        sig->psd = EmtcSpectrumValueHelper::CreateTxPowerSpectralDensity(kDlFreqHz,
                                                                         kSystemPrbs,
                                                                         43.0,
                                                                         prbs);
        if (signalType == EmtcSignalType::DL_PDSCH)
        {
            auto burst = CreateObject<PacketBurst>();
            burst->AddPacket(Create<Packet>(19));
            sig->packetBurst = burst;
        }
        else if (signalType == EmtcSignalType::DL_MPDCCH)
        {
            auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
            dci->grant.rnti = kRnti;
            dci->grant.direction = EmtcDirection::DOWNLINK;
            dci->grant.ceMode = EmtcCeMode::CE_MODE_A;
            dci->grant.harqProcessId = harqProcId;
            dci->grant.ndi = true;
            dci->grant.mcs = 0;
            dci->grant.tbsBytes = 19;
            dci->grant.startNarrowband = 0;
            dci->grant.mpdcchStartNarrowband = 0;
            dci->grant.numNarrowbands = 1;
            dci->grant.numPrbs = EMTC_PRBS_PER_NARROWBAND;
            dci->grant.mpdcchRepetitions = 1;
            dci->grant.dataRepetitions = 1;
            dci->grant.mpdcchStartAbsSf = logicalSf;
            dci->grant.mpdcchEndAbsSf = logicalSf;
            dci->grant.dataStartAbsSf = logicalSf + 2;
            dci->grant.dataEndAbsSf = logicalSf + 2;
            sig->ctrlMsgList.push_back(dci);
        }
        return sig;
    }

    /**
     * @brief Build a 1-subframe DL MPDCCH DCI scheduling a matching MakeDlUnicastSignal PDSCH.
     *
     * @param mpdcchSf Logical subframe of the MPDCCH transmission.
     * @param pdschSf Scheduled logical subframe of the corresponding DL PDSCH.
     * @param harqProcId HARQ process ID matching the DL PDSCH.
     * @return Configured EmtcSpectrumSignalParameters carrying MPDCCH_DL_DCI.
     */
    Ptr<EmtcSpectrumSignalParameters> MakeDlMpdcchForPdsch(uint64_t mpdcchSf,
                                                           uint64_t pdschSf,
                                                           uint8_t harqProcId = 0) const
    {
        Ptr<EmtcSpectrumSignalParameters> sig =
            MakeDlUnicastSignal(EmtcSignalType::DL_MPDCCH, mpdcchSf, harqProcId);
        auto dci = DynamicCast<EmtcMpdcchDciMessage>(sig->ctrlMsgList.front());
        dci->grant.dataStartAbsSf = pdschSf;
        dci->grant.dataEndAbsSf = pdschSf;
        return sig;
    }

    /**
     * @brief Build a Cat-M1 CE Mode A UL PUSCH grant using MCS 9 (117 bytes).
     *
     * @param dataStartAbsSf Target eNB arrival subframe index.
     * @param repetitions Number of PUSCH repetitions.
     * @param harqProcId HARQ process ID.
     * @return Configured EmtcSchedulingGrant.
     */
    EmtcSchedulingGrant MakeUlGrant(uint64_t dataStartAbsSf,
                                    uint16_t repetitions = 1,
                                    uint8_t harqProcId = 0) const
    {
        EmtcSchedulingGrant grant;
        grant.rnti = kRnti;
        grant.direction = EmtcDirection::UPLINK;
        grant.ceMode = EmtcCeMode::CE_MODE_A;
        grant.harqProcessId = harqProcId;
        grant.ndi = true;
        grant.mcs = 9;
        grant.tbsBytes = EmtcCommon::GetTbsBytes(9,
                                                 EMTC_PRBS_PER_NARROWBAND,
                                                 EmtcUeCategory::CAT_M1,
                                                 EmtcCeMode::CE_MODE_A,
                                                 EmtcDirection::UPLINK);
        grant.startNarrowband = 0;
        grant.numNarrowbands = 1;
        grant.numPrbs = EMTC_PRBS_PER_NARROWBAND;
        grant.dataRepetitions = repetitions;
        grant.dataStartAbsSf = dataStartAbsSf;
        grant.dataEndAbsSf = dataStartAbsSf + repetitions - 1;
        return grant;
    }
};

} // namespace

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.211 / TS 36.213 Sec. 4.3 HD-FDD Type B UL-to-DL 1 ms switching guard
 *        algebra in EmtcUePhy::HandleDlSpectrumRxEnd() and UL delay slip reflection in
 *        EmtcSpectrumSignalParameters::residualTimingOffsetUs with eNB UL ISI degradation.
 */
class EmtcHdFddGuardAndUlDelaySlipTestCase : public TestCase
{
  public:
    EmtcHdFddGuardAndUlDelaySlipTestCase()
        : TestCase("eMTC HD-FDD Type B UL-to-DL 1 ms guard and UL delay slip residual timing ISI")
    {
    }

  private:
    /**
     * @brief Captured UL signal parameters observed at the passive UL spectrum probe.
     */
    struct CapturedUlTx
    {
        Time rxEndTime;                     ///< Probe EndRx timestamp (with 0 delay: txStart + 1 ms)
        uint64_t logicalSubframe{0};        ///< Scheduled logical subframe
        uint16_t repetitionIndex{0};        ///< Repetition index within bundle
        double residualTimingOffsetUs{0.0}; ///< Emitted residual timing offset (us)
        double rawSinrLinear{0.0};          ///< Raw linear SINR before timing ISI penalty
    };

    /**
     * @brief Captured UL PUSCH decoding metrics reported by EmtcEnbPhy.
     */
    struct CapturedUlDecode
    {
        uint8_t harqProcId{0}; ///< HARQ process ID
        bool decodedOk{false}; ///< Whether eNB decoded UL PUSCH
        double sinrDb{0.0};    ///< Effective SINR reported by eNB PHY (dB)
        double bler{0.0};      ///< Computed BLER at eNB PHY
        uint16_t reps{0};      ///< Repetition count
    };

    /**
     * @brief Verify HD-FDD Type B UL->DL 1 ms switching guard enforcement in HandleDlSpectrumRxEnd.
     */
    void VerifyHdFddUlToDlGuard()
    {
        // 1. Default 1 ms HD-FDD Type B switching guard across all boundary cases.
        {
            std::vector<uint8_t> decodedHarqProcs;
            std::set<uint8_t> decodedMpdcchHarqProcs;
            std::array<uint64_t, 8> dropsAtCheckpoint{};

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));

            rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                +[](std::vector<uint8_t>* out,
                    uint8_t harqProcId,
                    bool decodedOk,
                    Ptr<PacketBurst> /*burst*/,
                    double /*sinrDb*/,
                    double /*bler*/,
                    uint16_t /*reps*/) {
                    if (decodedOk)
                    {
                        out->push_back(harqProcId);
                    }
                },
                &decodedHarqProcs));

            rig.uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                +[](std::set<uint8_t>* out,
                    Ptr<EmtcControlMessage> msg,
                    double /*rsrp*/,
                    double /*sinr*/) {
                    auto dci = DynamicCast<EmtcMpdcchDciMessage>(msg);
                    if (dci)
                    {
                        out->insert(dci->grant.harqProcessId);
                    }
                },
                &decodedMpdcchHarqProcs));

            auto scheduleUl = [&](Time at, uint64_t startSf, uint16_t reps = 1) {
                EmtcSchedulingGrant g = rig.MakeUlGrant(startSf, reps, 0);
                Simulator::Schedule(at, [phy = rig.uePhy, g]() {
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(g.tbsBytes));
                    phy->SendUlData(g, burst);
                });
            };

            auto scheduleDl = [&](Time at, EmtcSignalType type, uint64_t sf, uint8_t harqId) {
                Ptr<EmtcSpectrumSignalParameters> sig = rig.MakeDlUnicastSignal(type, sf, harqId);
                Simulator::Schedule(at, &EmtcSpectrumPhy::StartTx, rig.enbDlSpec, sig);
            };

            auto scheduleMpdcch = [&](Time at, uint64_t mpdcchSf, uint64_t pdschSf, uint8_t harqId) {
                Ptr<EmtcSpectrumSignalParameters> sig =
                    rig.MakeDlMpdcchForPdsch(mpdcchSf, pdschSf, harqId);
                Simulator::Schedule(at, &EmtcSpectrumPhy::StartTx, rig.enbDlSpec, sig);
            };

            auto recordDrops = [&](Time at, std::size_t idx) {
                Simulator::Schedule(at, [phy = rig.uePhy, &dropsAtCheckpoint, idx]() {
                    dropsAtCheckpoint[idx] = phy->GetHdFddConflictDropCount();
                });
            };

            // Probe 0: DL unicast (MPDCCH + PDSCH) before any UL TX must NOT be falsely dropped.
            scheduleMpdcch(MilliSeconds(0), 0, 2, 0);
            scheduleDl(MilliSeconds(2), EmtcSignalType::DL_PDSCH, 2, 0);
            recordDrops(MilliSeconds(4), 0);

            // Probe 1: Simultaneous UL [10, 11) and DL PDSCH [10, 11) -> conflict drop #1.
            scheduleMpdcch(MilliSeconds(7), 7, 10, 1);
            scheduleUl(MilliSeconds(10), 10);
            scheduleDl(MilliSeconds(10), EmtcSignalType::DL_PDSCH, 10, 1);
            recordDrops(MilliSeconds(15), 1);

            // Probe 2: 0 ms UL->DL guard: UL [20, 21), DL PDSCH [21, 22) -> conflict drop #2.
            scheduleMpdcch(MilliSeconds(17), 17, 21, 2);
            scheduleUl(MilliSeconds(20), 20);
            scheduleDl(MilliSeconds(21), EmtcSignalType::DL_PDSCH, 21, 2);
            recordDrops(MilliSeconds(25), 2);

            // Probe 3: 0 ms UL->DL guard on DL MPDCCH: UL [30, 31), DL MPDCCH [31, 32) -> drop #3.
            scheduleUl(MilliSeconds(30), 30);
            scheduleDl(MilliSeconds(31), EmtcSignalType::DL_MPDCCH, 31, 3);
            recordDrops(MilliSeconds(35), 3);

            // Probe 4: Partial 0.5 ms UL->DL guard: UL [40, 41), DL PDSCH [41.5, 42.5) -> drop #4.
            scheduleMpdcch(MilliSeconds(37), 37, 41, 4);
            scheduleUl(MilliSeconds(40), 40);
            scheduleDl(MilliSeconds(41) + MicroSeconds(500), EmtcSignalType::DL_PDSCH, 41, 4);
            recordDrops(MilliSeconds(45), 4);

            // Probe 5: Exact 1.0 ms UL->DL guard: UL [50, 51), DL PDSCH [52, 53) -> accepted.
            scheduleMpdcch(MilliSeconds(47), 47, 52, 5);
            scheduleUl(MilliSeconds(50), 50);
            scheduleDl(MilliSeconds(52), EmtcSignalType::DL_PDSCH, 52, 5);
            recordDrops(MilliSeconds(55), 5);

            // Probe 6: Multi-rep UL [60, 62), DL PDSCH [62, 63) (0 ms guard) -> conflict drop #5.
            scheduleMpdcch(MilliSeconds(57), 57, 62, 6);
            scheduleUl(MilliSeconds(60), 60, 2);
            scheduleDl(MilliSeconds(62), EmtcSignalType::DL_PDSCH, 62, 6);
            recordDrops(MilliSeconds(65), 6);

            // Probe 7: Multi-rep UL [70, 72), DL PDSCH [73, 74) (1 ms guard) -> accepted.
            scheduleMpdcch(MilliSeconds(67), 67, 73, 7);
            scheduleUl(MilliSeconds(70), 70, 2);
            scheduleDl(MilliSeconds(73), EmtcSignalType::DL_PDSCH, 73, 7);
            recordDrops(MilliSeconds(78), 7);

            Simulator::Stop(MilliSeconds(80));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(dropsAtCheckpoint[0],
                                  0u,
                                  "DL unicast at t=0 before any UL TX must not trigger HD-FDD drop");
            NS_TEST_EXPECT_MSG_EQ(dropsAtCheckpoint[1],
                                  1u,
                                  "Simultaneous UL/DL subframe must trigger HD-FDD conflict drop");
            NS_TEST_EXPECT_MSG_EQ(dropsAtCheckpoint[2],
                                  2u,
                                  "0 ms UL->DL guard DL PDSCH [t+1, t+2) must be dropped");
            NS_TEST_EXPECT_MSG_EQ(dropsAtCheckpoint[3],
                                  3u,
                                  "0 ms UL->DL guard DL MPDCCH [t+1, t+2) must be dropped");
            NS_TEST_EXPECT_MSG_EQ(dropsAtCheckpoint[4],
                                  4u,
                                  "0.5 ms partial UL->DL guard DL PDSCH must be dropped");
            NS_TEST_EXPECT_MSG_EQ(dropsAtCheckpoint[5],
                                  4u,
                                  "Exact 1 ms UL->DL guard DL PDSCH [t+2, t+3) must pass");
            NS_TEST_EXPECT_MSG_EQ(dropsAtCheckpoint[6],
                                  5u,
                                  "0 ms guard after 2-rep UL bundle must be dropped");
            NS_TEST_EXPECT_MSG_EQ(dropsAtCheckpoint[7],
                                  5u,
                                  "1 ms guard after 2-rep UL bundle must pass");
            NS_TEST_EXPECT_MSG_EQ(decodedMpdcchHarqProcs.count(3),
                                  0u,
                                  "Unicast DL MPDCCH during 1 ms UL->DL guard must not decode");

            const std::vector<uint8_t> expectedDecoded = {0, 5, 7};
            NS_TEST_EXPECT_MSG_EQ(decodedHarqProcs.size(),
                                  expectedDecoded.size(),
                                  "Only non-conflicting DL PDSCH probes (0, 5, 7) must decode");
            if (decodedHarqProcs.size() == expectedDecoded.size())
            {
                for (std::size_t i = 0; i < expectedDecoded.size(); ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(decodedHarqProcs[i]),
                                          static_cast<uint32_t>(expectedDecoded[i]),
                                          "Unexpected decoded DL HARQ process at index " << i);
                }
            }
        }

        // 2. Configurable HdFddSwitchGuard (2 ms): 1 ms gap drops, 2 ms gap passes.
        {
            std::vector<uint8_t> decodedHarqProcs;
            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(2));

            rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                +[](std::vector<uint8_t>* out,
                    uint8_t harqProcId,
                    bool decodedOk,
                    Ptr<PacketBurst> /*burst*/,
                    double /*sinrDb*/,
                    double /*bler*/,
                    uint16_t /*reps*/) {
                    if (decodedOk)
                    {
                        out->push_back(harqProcId);
                    }
                },
                &decodedHarqProcs));

            auto ul10 = rig.MakeUlGrant(10);
            auto ul20 = rig.MakeUlGrant(20);
            Simulator::Schedule(MilliSeconds(6),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(6, 12, 1));
            Simulator::Schedule(MilliSeconds(10), [phy = rig.uePhy, ul10]() {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(ul10.tbsBytes));
                phy->SendUlData(ul10, burst);
            });
            Simulator::Schedule(MilliSeconds(12),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 12, 1));

            Simulator::Schedule(MilliSeconds(16),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(16, 23, 2));
            Simulator::Schedule(MilliSeconds(20), [phy = rig.uePhy, ul20]() {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(ul20.tbsBytes));
                phy->SendUlData(ul20, burst);
            });
            Simulator::Schedule(MilliSeconds(23),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 23, 2));

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetHdFddConflictDropCount(),
                                  1u,
                                  "With 2 ms guard, 1 ms UL->DL gap must be dropped");
            NS_TEST_EXPECT_MSG_EQ(decodedHarqProcs.size(),
                                  1u,
                                  "With 2 ms guard, only the 2 ms gap DL PDSCH must decode");
            if (decodedHarqProcs.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(decodedHarqProcs[0]),
                                      2u,
                                      "2 ms gap DL PDSCH decoded");
            }
        }

        // 3. FD-FDD control case: simultaneous and 0 ms gap DL RX succeed with zero drops.
        {
            std::vector<uint8_t> decodedHarqProcs;
            EmtcPhyLoopbackRig rig(EmtcDuplexMode::FD_FDD, MilliSeconds(1));

            rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                +[](std::vector<uint8_t>* out,
                    uint8_t harqProcId,
                    bool decodedOk,
                    Ptr<PacketBurst> /*burst*/,
                    double /*sinrDb*/,
                    double /*bler*/,
                    uint16_t /*reps*/) {
                    if (decodedOk)
                    {
                        out->push_back(harqProcId);
                    }
                },
                &decodedHarqProcs));

            auto ul10 = rig.MakeUlGrant(10);
            auto ul20 = rig.MakeUlGrant(20);
            Simulator::Schedule(MilliSeconds(7),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(7, 10, 1));
            Simulator::Schedule(MilliSeconds(10), [phy = rig.uePhy, ul10]() {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(ul10.tbsBytes));
                phy->SendUlData(ul10, burst);
            });
            Simulator::Schedule(MilliSeconds(10),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 10, 1));

            Simulator::Schedule(MilliSeconds(17),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(17, 21, 2));
            Simulator::Schedule(MilliSeconds(20), [phy = rig.uePhy, ul20]() {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(ul20.tbsBytes));
                phy->SendUlData(ul20, burst);
            });
            Simulator::Schedule(MilliSeconds(21),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 21, 2));

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetHdFddConflictDropCount(),
                                  0u,
                                  "FD-FDD must not incur HD-FDD UL->DL conflict drops");
            NS_TEST_EXPECT_MSG_EQ(decodedHarqProcs.size(),
                                  2u,
                                  "FD-FDD must decode both simultaneous and 0 ms gap DL PDSCH");
        }
    }

    /**
     * @brief Verify UL delay slip reflection in residualTimingOffsetUs and eNB ISI degradation.
     */
    void VerifyUlDelaySlipResidualTiming()
    {
        // 1. HD-FDD TN: clean reference, 1 ms HD-FDD slip, 20 us partial slip,
        //    multi-rep 1 ms slip, and causal-clamp late UL grant slip.
        {
            std::vector<CapturedUlTx> ulTxs;
            std::vector<CapturedUlDecode> ulDecodes;
            std::array<bool, 5> sendResults{};

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));

            rig.ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
                +[](std::vector<CapturedUlTx>* out,
                    Ptr<const EmtcSpectrumSignalParameters> params,
                    double rawSinrLinear,
                    double /*rxPowerDbm*/) {
                    out->push_back(CapturedUlTx{Simulator::Now(),
                                                params->logicalSubframe,
                                                params->repetitionIndex,
                                                params->residualTimingOffsetUs,
                                                rawSinrLinear});
                },
                &ulTxs));

            rig.enbPhy->SetUlDataRxCallback(MakeBoundCallback(
                +[](std::vector<CapturedUlDecode>* out,
                    uint16_t /*rnti*/,
                    uint8_t harqProcId,
                    bool decodedOk,
                    Ptr<PacketBurst> /*burst*/,
                    double sinrDb,
                    double bler,
                    uint16_t reps) {
                    out->push_back(CapturedUlDecode{harqProcId, decodedOk, sinrDb, bler, reps});
                },
                &ulDecodes));

            // Trigger UL grants directly inside DlDataRxCallback right after m_rxBusyUntil = now.
            rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                +[](EmtcPhyLoopbackRig* r,
                    std::array<bool, 5>* results,
                    uint8_t harqProcId,
                    bool decodedOk,
                    Ptr<PacketBurst> /*burst*/,
                    double /*sinrDb*/,
                    double /*bler*/,
                    uint16_t /*reps*/) {
                    if (!decodedOk)
                    {
                        return;
                    }
                    EmtcSchedulingGrant g;
                    if (harqProcId == 0)
                    {
                        // A0: DL ends at 11 ms, UL targets 12 ms (full 1 ms guard -> 0 us slip).
                        g = r->MakeUlGrant(12, 1, 0);
                    }
                    else if (harqProcId == 1)
                    {
                        // A1: DL ends at 21 ms, UL targets 21 ms (HD-FDD delays to 22 ms -> 1000 us).
                        g = r->MakeUlGrant(21, 1, 1);
                    }
                    else if (harqProcId == 2)
                    {
                        // A2: DL ends at 31.02 ms, UL targets 32 ms (HD-FDD delays to 32.02 ms -> 20 us).
                        g = r->MakeUlGrant(32, 1, 2);
                    }
                    else if (harqProcId == 3)
                    {
                        // A3: DL ends at 41 ms, 2-rep UL targets 41 ms (both reps delayed 1000 us).
                        g = r->MakeUlGrant(41, 2, 3);
                    }
                    else
                    {
                        return;
                    }
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(g.tbsBytes));
                    (*results)[harqProcId] = r->uePhy->SendUlData(g, burst);
                },
                &rig,
                &sendResults));

            Simulator::Schedule(MilliSeconds(7),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(7, 10, 0));
            Simulator::Schedule(MilliSeconds(10),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 10, 0));
            Simulator::Schedule(MilliSeconds(17),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(17, 20, 1));
            Simulator::Schedule(MilliSeconds(20),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 20, 1));
            Simulator::Schedule(MilliSeconds(27),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(27, 30, 2));
            Simulator::Schedule(MilliSeconds(30) + MicroSeconds(20),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 30, 2));
            Simulator::Schedule(MilliSeconds(37),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(37, 40, 3));
            Simulator::Schedule(MilliSeconds(40),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 40, 3));

            // A4: Late causal-clamp UL grant at t=50.5 ms targeting sf 50 (500 us slip).
            EmtcSchedulingGrant lateGrant = rig.MakeUlGrant(50, 1, 4);
            Simulator::Schedule(MilliSeconds(50) + MicroSeconds(500),
                                [phy = rig.uePhy, lateGrant, &sendResults]() {
                                    auto burst = CreateObject<PacketBurst>();
                                    burst->AddPacket(Create<Packet>(lateGrant.tbsBytes));
                                    sendResults[4] = phy->SendUlData(lateGrant, burst);
                                });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            for (std::size_t i = 0; i < sendResults.size(); ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(sendResults[i],
                                      true,
                                      "SendUlData must schedule UL grant for case " << i);
            }

            // 1 + 1 + 1 + 2 + 1 = 6 UL subframes, 5 decoded bundles.
            NS_TEST_EXPECT_MSG_EQ(ulTxs.size(), 6u, "Expected 6 transmitted UL subframes");
            NS_TEST_EXPECT_MSG_EQ(ulDecodes.size(), 5u, "Expected 5 eNB UL decode evaluations");
            if (ulTxs.size() == 6u && ulDecodes.size() == 5u)
            {
                // A0: Clean reference (0 us slip, TX at 12 ms -> EndRx at 13 ms).
                NS_TEST_EXPECT_MSG_EQ(ulTxs[0].rxEndTime,
                                      MilliSeconds(13),
                                      "A0 TX starts at 12 ms");
                NS_TEST_EXPECT_MSG_EQ_TOL(ulTxs[0].residualTimingOffsetUs,
                                          0.0,
                                          1e-9,
                                          "A0 clean UL must have zero residual timing offset");
                NS_TEST_EXPECT_MSG_EQ(ulDecodes[0].decodedOk, true, "A0 clean UL must decode");
                NS_TEST_EXPECT_MSG_LT(ulDecodes[0].bler,
                                      0.01,
                                      "A0 clean UL BLER must be negligible");
                const double cleanSinrDb = ulDecodes[0].sinrDb;
                NS_TEST_EXPECT_MSG_GT(cleanSinrDb, 15.0, "A0 clean UL SINR sanity check");

                // A1: 1 ms HD-FDD UL delay slip (TX delayed 21 -> 22 ms -> EndRx at 23 ms).
                NS_TEST_EXPECT_MSG_EQ(ulTxs[1].rxEndTime,
                                      MilliSeconds(23),
                                      "A1 HD-FDD guard must delay UL TX to 22 ms");
                NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(ulTxs[1].residualTimingOffsetUs),
                                          1000.0,
                                          1e-3,
                                          "A1 1 ms HD-FDD UL slip must be reflected as 1000 us");
                NS_TEST_EXPECT_MSG_LT(ulDecodes[1].sinrDb,
                                      cleanSinrDb - 35.0,
                                      "A1 1 ms UL slip must cause ~40 dB ISI SINR collapse at eNB");
                NS_TEST_EXPECT_MSG_GT(ulDecodes[1].bler,
                                      0.99,
                                      "A1 1 ms UL slip BLER must exceed 0.99");
                NS_TEST_EXPECT_MSG_EQ(ulDecodes[1].decodedOk,
                                      false,
                                      "A1 1 ms UL slip must fail decode");

                // A2: 20 us partial sub-symbol HD-FDD UL slip (TX delayed 32.00 -> 32.02 ms).
                NS_TEST_EXPECT_MSG_EQ(ulTxs[2].rxEndTime,
                                      MilliSeconds(33) + MicroSeconds(20),
                                      "A2 HD-FDD guard must delay UL TX to 32.02 ms");
                NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(ulTxs[2].residualTimingOffsetUs),
                                          20.0,
                                          1e-3,
                                          "A2 20 us HD-FDD UL slip must be reflected as 20 us");
                const double expected20UsSinrDb = EmtcCommon::LinearToDb(
                    rig.enbPhy->GetErrorModel()->ComputeSubframeEffectiveSinr(ulTxs[2].rawSinrLinear,
                                                                              false,
                                                                              0.0,
                                                                              20.0));
                NS_TEST_EXPECT_MSG_EQ_TOL(ulDecodes[2].sinrDb,
                                          expected20UsSinrDb,
                                          0.1,
                                          "A2 eNB UL SINR must match error-model 20 us partial ISI");
                NS_TEST_EXPECT_MSG_LT(
                    ulDecodes[2].sinrDb,
                    cleanSinrDb - 15.0,
                    "A2 20 us UL slip (> 4.69 us CP) must significantly degrade SINR");
                NS_TEST_EXPECT_MSG_GT(
                    ulDecodes[2].sinrDb,
                    ulDecodes[1].sinrDb + 10.0,
                    "A2 20 us partial slip must stay above complete 1 ms ISI collapse");

                // A3: Multi-repetition 2-rep HD-FDD 1 ms slip (both reps carry 1000 us slip).
                NS_TEST_EXPECT_MSG_EQ(ulTxs[3].rxEndTime,
                                      MilliSeconds(43),
                                      "A3 rep 0 delayed to 42 ms");
                NS_TEST_EXPECT_MSG_EQ(ulTxs[4].rxEndTime,
                                      MilliSeconds(44),
                                      "A3 rep 1 delayed to 43 ms");
                NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(ulTxs[3].residualTimingOffsetUs),
                                          1000.0,
                                          1e-3,
                                          "A3 rep 0 must reflect 1000 us UL delay slip");
                NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(ulTxs[4].residualTimingOffsetUs),
                                          1000.0,
                                          1e-3,
                                          "A3 rep 1 must reflect 1000 us UL delay slip");
                NS_TEST_EXPECT_MSG_LT(ulDecodes[3].sinrDb,
                                      cleanSinrDb - 30.0,
                                      "A3 2-rep 1 ms UL slip must still collapse combined SINR");
                NS_TEST_EXPECT_MSG_GT(ulDecodes[3].bler,
                                      0.99,
                                      "A3 2-rep 1 ms UL slip BLER > 0.99");
                NS_TEST_EXPECT_MSG_EQ(ulDecodes[3].decodedOk,
                                      false,
                                      "A3 2-rep 1 ms UL slip fails");

                // A4: Causal-clamp late UL grant slip (500 us slip without HD-FDD conflict).
                NS_TEST_EXPECT_MSG_EQ(ulTxs[5].rxEndTime,
                                      MilliSeconds(51) + MicroSeconds(500),
                                      "A4 causal-clamped UL TX starts at 50.5 ms");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    std::abs(ulTxs[5].residualTimingOffsetUs),
                    500.0,
                    1e-3,
                    "A4 500 us causal-clamp slip must be reflected in residualTimingOffsetUs");
                NS_TEST_EXPECT_MSG_LT(ulDecodes[4].sinrDb,
                                      cleanSinrDb - 35.0,
                                      "A4 500 us causal-clamp UL slip must collapse eNB UL SINR");
                NS_TEST_EXPECT_MSG_EQ(ulDecodes[4].decodedOk,
                                      false,
                                      "A4 500 us UL slip must fail decode");
            }
        }

        // 2. FD-FDD control case: DL ends at 11 ms, UL targets 11 ms -> no delay, 0 us slip.
        {
            std::vector<CapturedUlTx> ulTxs;
            std::vector<CapturedUlDecode> ulDecodes;
            bool sendOk = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::FD_FDD, MilliSeconds(1));

            rig.ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
                +[](std::vector<CapturedUlTx>* out,
                    Ptr<const EmtcSpectrumSignalParameters> params,
                    double rawSinrLinear,
                    double /*rxPowerDbm*/) {
                    out->push_back(CapturedUlTx{Simulator::Now(),
                                                params->logicalSubframe,
                                                params->repetitionIndex,
                                                params->residualTimingOffsetUs,
                                                rawSinrLinear});
                },
                &ulTxs));

            rig.enbPhy->SetUlDataRxCallback(MakeBoundCallback(
                +[](std::vector<CapturedUlDecode>* out,
                    uint16_t /*rnti*/,
                    uint8_t harqProcId,
                    bool decodedOk,
                    Ptr<PacketBurst> /*burst*/,
                    double sinrDb,
                    double bler,
                    uint16_t reps) {
                    out->push_back(CapturedUlDecode{harqProcId, decodedOk, sinrDb, bler, reps});
                },
                &ulDecodes));

            rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                +[](EmtcPhyLoopbackRig* r,
                    bool* okOut,
                    uint8_t /*harqProcId*/,
                    bool decodedOk,
                    Ptr<PacketBurst> /*burst*/,
                    double /*sinrDb*/,
                    double /*bler*/,
                    uint16_t /*reps*/) {
                    if (!decodedOk)
                    {
                        return;
                    }
                    EmtcSchedulingGrant g = r->MakeUlGrant(11, 1, 0);
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(g.tbsBytes));
                    *okOut = r->uePhy->SendUlData(g, burst);
                },
                &rig,
                &sendOk));

            Simulator::Schedule(MilliSeconds(7),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(7, 10, 0));
            Simulator::Schedule(MilliSeconds(10),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 10, 0));

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(sendOk, true, "FD-FDD UL grant scheduled");
            NS_TEST_EXPECT_MSG_EQ(ulTxs.size(), 1u, "FD-FDD transmitted 1 UL subframe");
            NS_TEST_EXPECT_MSG_EQ(ulDecodes.size(), 1u, "FD-FDD decoded 1 UL bundle");
            if (ulTxs.size() == 1u && ulDecodes.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    ulTxs[0].rxEndTime,
                    MilliSeconds(12),
                    "FD-FDD must transmit immediately at 11 ms without switching delay");
                NS_TEST_EXPECT_MSG_EQ_TOL(ulTxs[0].residualTimingOffsetUs,
                                          0.0,
                                          1e-9,
                                          "FD-FDD unslipped UL must have zero residual timing");
                NS_TEST_EXPECT_MSG_EQ(ulDecodes[0].decodedOk,
                                      true,
                                      "FD-FDD unslipped UL must decode");
                NS_TEST_EXPECT_MSG_LT(ulDecodes[0].bler, 0.01, "FD-FDD unslipped UL BLER < 0.01");
            }
        }

        // 3. NTN GEO HD-FDD 1 ms UL delay slip: slip must still be reflected when ntnEnabled is true.
        {
            std::vector<CapturedUlTx> ulTxs;
            std::vector<CapturedUlDecode> ulDecodes;
            bool sendOk = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1), true);
            const Time oneWayDelay = rig.uePhy->GetCurrentNtnLinkState().totalOneWayDelay;
            const uint64_t targetSf = 300;
            const Time nominalTxStart = MilliSeconds(targetSf) - oneWayDelay;

            rig.ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
                +[](std::vector<CapturedUlTx>* out,
                    Ptr<const EmtcSpectrumSignalParameters> params,
                    double rawSinrLinear,
                    double /*rxPowerDbm*/) {
                    out->push_back(CapturedUlTx{Simulator::Now(),
                                                params->logicalSubframe,
                                                params->repetitionIndex,
                                                params->residualTimingOffsetUs,
                                                rawSinrLinear});
                },
                &ulTxs));

            rig.enbPhy->SetUlDataRxCallback(MakeBoundCallback(
                +[](std::vector<CapturedUlDecode>* out,
                    uint16_t /*rnti*/,
                    uint8_t harqProcId,
                    bool decodedOk,
                    Ptr<PacketBurst> /*burst*/,
                    double sinrDb,
                    double bler,
                    uint16_t reps) {
                    out->push_back(CapturedUlDecode{harqProcId, decodedOk, sinrDb, bler, reps});
                },
                &ulDecodes));

            rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                +[](EmtcPhyLoopbackRig* r,
                    uint64_t sf,
                    bool* okOut,
                    uint8_t /*harqProcId*/,
                    bool decodedOk,
                    Ptr<PacketBurst> /*burst*/,
                    double /*sinrDb*/,
                    double /*bler*/,
                    uint16_t /*reps*/) {
                    if (!decodedOk)
                    {
                        return;
                    }
                    EmtcSchedulingGrant g = r->MakeUlGrant(sf, 1, 0);
                    g.kOffsetMs = r->uePhy->GetSib31Config().kCellOffsetMs;
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(g.tbsBytes));
                    *okOut = r->uePhy->SendUlData(g, burst);
                },
                &rig,
                targetSf,
                &sendOk));

            Simulator::Schedule(nominalTxStart - MilliSeconds(4),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlMpdcchForPdsch(97, 100, 0));
            Simulator::Schedule(nominalTxStart - MilliSeconds(1),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 100, 0));

            Simulator::Stop(MilliSeconds(250));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(sendOk, true, "NTN HD-FDD UL grant scheduled");
            NS_TEST_EXPECT_MSG_EQ(ulTxs.size(), 1u, "NTN HD-FDD transmitted 1 UL subframe");
            NS_TEST_EXPECT_MSG_EQ(ulDecodes.size(), 1u, "NTN HD-FDD evaluated 1 UL bundle");
            if (ulTxs.size() == 1u && ulDecodes.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    ulTxs[0].rxEndTime,
                    nominalTxStart + MilliSeconds(2),
                    "NTN HD-FDD guard must delay UL TX by 1 ms past nominalTxStart");
                NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(ulTxs[0].residualTimingOffsetUs),
                                          1000.0,
                                          1e-3,
                                          "NTN HD-FDD 1 ms UL slip must be reflected as 1000 us");
                NS_TEST_EXPECT_MSG_LT(ulDecodes[0].sinrDb,
                                      -10.0,
                                      "NTN HD-FDD 1 ms UL slip must collapse eNB UL SINR via ISI");
                NS_TEST_EXPECT_MSG_GT(ulDecodes[0].bler,
                                      0.99,
                                      "NTN HD-FDD 1 ms UL slip BLER > 0.99");
                NS_TEST_EXPECT_MSG_EQ(ulDecodes[0].decodedOk,
                                      false,
                                      "NTN HD-FDD 1 ms UL slip must fail UL decoding");
            }
        }
    }

    void DoRun() override
    {
        VerifyHdFddUlToDlGuard();
        VerifyUlDelaySlipResidualTiming();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.211 / TS 36.213 decoupled DL and UL UE local busy tracking in
 *        EmtcScheduler so FD-FDD supports simultaneous DL+UL while preserving same-direction
 *        exclusion and HD-FDD Type B 1-subframe TX/RX switching guards.
 */
class EmtcFdFddSimultaneousDlUlSchedulerTestCase : public TestCase
{
  public:
    EmtcFdFddSimultaneousDlUlSchedulerTestCase()
        : TestCase("eMTC FD-FDD simultaneous DL+UL scheduling, same-dir exclusion, HD-FDD guard")
    {
    }

  private:
    /**
     * @brief RAII scheduler test harness ensuring deterministic HARQ state updates and clean
     *        disposal even on early assertion failure.
     */
    struct SchedulerHarness
    {
        Ptr<EmtcScheduler> scheduler;                ///< Scheduler instance under test
        std::map<uint16_t, EmtcSchedulerUeInfo> ues; ///< Connected UE scheduling contexts

        /**
         * @brief Construct a harness with the given scheduler and cell bandwidth.
         *
         * @param sched Scheduler object to test.
         * @param systemPrbs System bandwidth in PRBs.
         * @param maxUlContTxMs Rel-17 max continuous UL TX duration (ms).
         * @param ulResyncGapMs Rel-17 UL re-sync gap duration (ms).
         */
        explicit SchedulerHarness(Ptr<EmtcScheduler> sched,
                                  uint16_t systemPrbs = 25,
                                  uint16_t maxUlContTxMs = 256,
                                  uint16_t ulResyncGapMs = 8)
            : scheduler(sched)
        {
            scheduler->ConfigureCell(systemPrbs, maxUlContTxMs, ulResyncGapMs);
        }

        /**
         * @brief Dispose all ns-3 objects and destroy Simulator state.
         */
        ~SchedulerHarness()
        {
            for (auto& kv : ues)
            {
                if (kv.second.dlHarq)
                {
                    kv.second.dlHarq->Dispose();
                    kv.second.dlHarq = nullptr;
                }
                if (kv.second.ulHarq)
                {
                    kv.second.ulHarq->Dispose();
                    kv.second.ulHarq = nullptr;
                }
            }
            ues.clear();
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        }

        SchedulerHarness(const SchedulerHarness&) = delete;
        SchedulerHarness& operator=(const SchedulerHarness&) = delete;

        /**
         * @brief Register a UE scheduling entry with deterministic link overrides.
         *
         * @param rnti UE C-RNTI.
         * @param cat UE category (CAT_M1 or CAT_M2).
         * @param duplex UE duplex mode (FD_FDD or HD_FDD).
         * @param ceMode Coverage enhancement mode.
         * @param fixedReps Fixed repetition count override.
         * @param kOffsetMs NTN K_offset in ms (0 for TN).
         * @param numHarq Number of HARQ processes per direction.
         * @param fbEnabled Whether HARQ feedback is enabled.
         */
        void AddUe(uint16_t rnti,
                   EmtcUeCategory cat,
                   EmtcDuplexMode duplex,
                   EmtcCeMode ceMode,
                   uint16_t fixedReps,
                   uint16_t kOffsetMs = 0,
                   uint8_t numHarq = 8,
                   bool fbEnabled = true)
        {
            EmtcSchedulerUeInfo info;
            info.rnti = rnti;
            info.ueCategory = cat;
            info.duplexMode = duplex;
            info.ceMode = ceMode;
            info.ceLevel = (ceMode == EmtcCeMode::CE_MODE_B) ? EmtcCeLevel::CE_LEVEL_2
                                                             : EmtcCeLevel::CE_LEVEL_0;
            info.dlSinrDb = 12.0;
            info.ulSinrDb = 12.0;
            info.kOffsetMs = kOffsetMs;
            info.isReachableForDl = true;
            info.isUlSynced = true;
            info.freqHoppingEnabled = false;
            info.fixedMcs = 5;
            info.fixedReps = fixedReps;

            info.dlHarq = CreateObject<EmtcHarqEntity>();
            info.dlHarq->Configure(numHarq, 3, fbEnabled);
            info.ulHarq = CreateObject<EmtcHarqEntity>();
            info.ulHarq->Configure(numHarq, 3, fbEnabled);

            ues[rnti] = std::move(info);
        }

        /**
         * @brief Advance HARQ state and deliver clean ACKs for completed transmissions.
         *
         * @param harq HARQ entity to update.
         * @param absSf Current absolute subframe.
         */
        static void AdvanceAndAckHarq(Ptr<EmtcHarqEntity> harq, uint64_t absSf)
        {
            if (!harq)
            {
                return;
            }
            harq->UpdateSubframe(absSf);
            for (uint8_t pid = 0; pid < harq->GetNumProcesses(); ++pid)
            {
                const auto& proc = harq->GetTxProcess(pid);
                if (proc.state == EmtcHarqTxState::AWAITING_FEEDBACK &&
                    absSf >= proc.feedbackDueAbsSf)
                {
                    harq->ReceiveFeedback(pid, true);
                }
            }
        }

        /**
         * @brief Execute one scheduling subframe and commit emitted grants to HARQ trackers.
         *
         * @param absSf Current absolute subframe.
         * @param outDlGrants Output DL assignments.
         * @param outUlGrants Output UL grants.
         */
        void Step(uint64_t absSf,
                  std::vector<EmtcSchedulingGrant>& outDlGrants,
                  std::vector<EmtcSchedulingGrant>& outUlGrants)
        {
            outDlGrants.clear();
            outUlGrants.clear();

            for (auto& kv : ues)
            {
                AdvanceAndAckHarq(kv.second.dlHarq, absSf);
                AdvanceAndAckHarq(kv.second.ulHarq, absSf);
            }

            scheduler->ScheduleSubframe(absSf, ues, outDlGrants, outUlGrants);

            for (const auto& g : outDlGrants)
            {
                auto it = ues.find(g.rnti);
                if (it != ues.end() && it->second.dlHarq)
                {
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(1));
                    it->second.dlHarq->StartNewTransmission(g.harqProcessId, g, burst);
                }
            }
            for (const auto& g : outUlGrants)
            {
                auto it = ues.find(g.rnti);
                if (it != ues.end() && it->second.ulHarq)
                {
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(1));
                    it->second.ulHarq->StartNewTransmission(g.harqProcessId, g, burst);
                }
            }
        }
    };

    /**
     * @brief Verify FD-FDD simultaneous DL RX (MPDCCH/PDSCH) and UL TX (PUSCH) in TN.
     */
    void VerifyFdFddSimultaneousDlAndUl()
    {
        // 1a. Multi-rep UL PUSCH [7, 14] with overlapping DL MPDCCH [4, 7] and PDSCH [9, 16].
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD, EmtcCeMode::CE_MODE_A, 8);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(), 0u, "No DL data queued at sf=0");
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "FD-FDD UL grant scheduled at sf=0");
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].mpdcchStartAbsSf, 0u, "UL MPDCCH starts at sf=0");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].mpdcchEndAbsSf, 3u, "UL MPDCCH ends at sf=3");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataStartAbsSf, 7u, "UL PUSCH starts at sf=7");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataEndAbsSf, 14u, "UL PUSCH ends at sf=14");
            }

            // During UL MPDCCH [0, 3], DL RX is busy on DL -> DL scheduling must stay blocked.
            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            for (uint64_t sf = 1; sf <= 3; ++sf)
            {
                h.Step(sf, dlGrants, ulGrants);
                NS_TEST_EXPECT_MSG_EQ(
                    dlGrants.size(),
                    0u,
                    "FD-FDD must still block DL RX overlapping UL grant DL MPDCCH at sf=" << sf);
            }

            // At sf=4, UL MPDCCH is complete; UL PUSCH [7, 14] is UL TX only.
            // DL [4, 16] (MPDCCH [4, 7] + PDSCH [9, 16]) + PUCCH [20, 20] must succeed in FD-FDD.
            h.Step(4, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "FD-FDD must allow DL MPDCCH/PDSCH simultaneous with active UL PUSCH [7, 14]");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].mpdcchStartAbsSf, 4u, "DL MPDCCH starts at sf=4");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].mpdcchEndAbsSf, 7u, "DL MPDCCH ends at sf=7");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf, 9u, "DL PDSCH starts at sf=9");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataEndAbsSf, 16u, "DL PDSCH ends at sf=16");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].harqFeedbackAbsSf, 20u, "DL PUCCH at sf=20");
            }
        }

        // 1b. Single-subframe exact DL PDSCH [4, 4] simultaneous with UL PUSCH [4, 4].
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD, EmtcCeMode::CE_MODE_A, 1);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "1-rep UL grant scheduled at sf=0");
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataStartAbsSf, 4u, "1-rep UL PUSCH at sf=4");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataEndAbsSf, 4u, "1-rep UL PUSCH ends at sf=4");
            }

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(2, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "FD-FDD must allow 1-rep DL PDSCH at sf=4 simultaneous with UL PUSCH at sf=4");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].mpdcchStartAbsSf, 2u, "DL MPDCCH at sf=2");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf, 4u, "DL PDSCH at sf=4");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].harqFeedbackAbsSf, 8u, "DL PUCCH at sf=8");
            }
        }

        // 1c. Single-subframe exact DL MPDCCH [4, 4] simultaneous with UL PUSCH [4, 4].
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD, EmtcCeMode::CE_MODE_A, 1);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "1-rep UL grant scheduled at sf=0");

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(4, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "FD-FDD must allow DL MPDCCH at sf=4 simultaneous with UL PUSCH at sf=4");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].mpdcchStartAbsSf, 4u, "DL MPDCCH at sf=4");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf, 6u, "DL PDSCH at sf=6");
            }
        }

        // 1d. 0 ms DL-to-UL adjacency (DL PDSCH ends at sf=4, UL PUSCH starts at sf=5) in FD-FDD.
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1,
                    EmtcUeCategory::CAT_M1,
                    EmtcDuplexMode::FD_FDD,
                    EmtcCeMode::CE_MODE_A,
                    4,
                    0,
                    8,
                    false);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "4-rep UL scheduled (PUSCH [5, 8])");

            h.ues[1].fixedReps = 1;
            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(2, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "FD-FDD needs no switching guard for 0 ms DL-to-UL gap (sf=4 -> sf=5)");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataEndAbsSf, 4u, "DL PDSCH ends at sf=4");
            }
        }
    }

    /**
     * @brief Verify FD-FDD DL RX overlapping UL PUCCH HARQ-ACK and UL MPDCCH pipelining during
     *        active UL PUSCH / UL PUCCH windows.
     */
    void VerifyFdFddPucchAndUlPipelining()
    {
        // 2a. FD-FDD DL PDSCH [6, 6] simultaneous with earlier DL's UL PUCCH HARQ-ACK [6, 6].
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD, EmtcCeMode::CE_MODE_A, 1);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(), 1u, "DL #1 scheduled at sf=0 (PUCCH at sf=6)");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].harqFeedbackAbsSf, 6u, "DL #1 PUCCH at sf=6");
            }

            h.Step(4, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "FD-FDD must allow DL #2 PDSCH [6, 6] simultaneous with DL #1 UL PUCCH [6, 6]");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf, 6u, "DL #2 PDSCH at sf=6");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].harqFeedbackAbsSf, 10u, "DL #2 PUCCH at sf=10");
            }
        }

        // 2b. FD-FDD DL MPDCCH [6, 6] simultaneous with earlier DL's UL PUCCH HARQ-ACK [6, 6].
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD, EmtcCeMode::CE_MODE_A, 1);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(), 1u, "DL #1 scheduled at sf=0");

            h.Step(6, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "FD-FDD must allow DL #2 MPDCCH [6, 6] simultaneous with DL #1 UL PUCCH [6, 6]");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].mpdcchStartAbsSf, 6u, "DL #2 MPDCCH at sf=6");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf, 8u, "DL #2 PDSCH at sf=8");
            }
        }

        // 2c. FD-FDD pipelined UL: UL #2 DL MPDCCH [16, 23] during active UL #1 PUSCH [11, 26],
        //     with same-direction UL-vs-UL PUSCH overlap blocked at sf=8 and boundary sf=15.
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD, EmtcCeMode::CE_MODE_A, 16);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "16-rep UL #1 scheduled at sf=0");
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].mpdcchStartAbsSf, 0u, "UL #1 MPDCCH starts sf=0");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].mpdcchEndAbsSf, 7u, "UL #1 MPDCCH ends sf=7");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataStartAbsSf, 11u, "UL #1 PUSCH starts sf=11");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataEndAbsSf, 26u, "UL #1 PUSCH ends sf=26");
            }

            // sf=8: UL #2 PUSCH [19, 34] overlaps UL #1 PUSCH [11, 26] -> blocked on UL.
            h.Step(8, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                ulGrants.size(),
                0u,
                "FD-FDD must block overlapping UL PUSCH [19, 34] vs active PUSCH [11, 26]");

            // sf=15: UL #2 PUSCH [26, 41] overlaps UL #1 PUSCH [11, 26] at sf=26 -> blocked.
            h.Step(15, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                ulGrants.size(),
                0u,
                "FD-FDD must block boundary-overlapping UL PUSCH [26, 41] vs [11, 26]");

            // sf=16: UL #2 MPDCCH [16, 23] overlaps UL #1 PUSCH [11, 26] (DL+UL OK in FD-FDD!),
            //        and UL #2 PUSCH [27, 42] starts back-to-back after sf=26 (0 ms UL gap OK).
            h.Step(16, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                ulGrants.size(),
                1u,
                "FD-FDD must allow UL #2 DL MPDCCH [16, 23] during UL #1 PUSCH [11, 26]");
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].mpdcchStartAbsSf,
                                      16u,
                                      "UL #2 MPDCCH starts sf=16");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].mpdcchEndAbsSf, 23u, "UL #2 MPDCCH ends sf=23");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataStartAbsSf, 27u, "UL #2 PUSCH starts sf=27");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataEndAbsSf, 42u, "UL #2 PUSCH ends sf=42");
            }
        }

        // 2d. FD-FDD CE Mode B (4-rep UL PUCCH [10, 13]): UL PUSCH overlapping PUCCH is blocked
        //     (TS 36.213 single-carrier UL), while UL MPDCCH (DL) overlapping PUCCH succeeds.
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD, EmtcCeMode::CE_MODE_B, 4);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(), 1u, "CE Mode B DL #1 scheduled at sf=0");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataEndAbsSf, 6u, "DL #1 PDSCH ends sf=6");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].harqFeedbackAbsSf,
                                      10u,
                                      "DL #1 PUCCH starts sf=10");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].pucchRepetitions,
                                      4u,
                                      "CE Mode B uses 4 PUCCH reps");
            }

            // sf=7: UL MPDCCH [7, 8] (DL free), UL PUSCH [12, 15] collides with UL PUCCH [10, 13].
            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(7, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                ulGrants.size(),
                0u,
                "FD-FDD single-carrier UL must block PUSCH [12, 15] overlapping PUCCH [10, 13]");

            // sf=9: UL MPDCCH [9, 10] (DL) overlaps UL PUCCH [10, 13] at sf=10 (allowed in FD-FDD),
            //       and UL PUSCH [14, 17] starts right after UL PUCCH [10, 13].
            h.Step(9, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                ulGrants.size(),
                1u,
                "FD-FDD allows UL MPDCCH [9, 10] overlapping PUCCH [10, 13] when PUSCH is free");
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].mpdcchStartAbsSf, 9u, "UL MPDCCH starts sf=9");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].mpdcchEndAbsSf, 10u, "UL MPDCCH ends sf=10");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataStartAbsSf, 14u, "UL PUSCH starts sf=14");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataEndAbsSf, 17u, "UL PUSCH ends sf=17");
            }
        }
    }

    /**
     * @brief Verify FD-FDD same-direction exclusion (DL-vs-DL and UL-then-DL PUCCH-vs-PUSCH
     *        symmetry for HARQ feedback enabled vs disabled).
     */
    void VerifyFdFddSameDirectionExclusion()
    {
        // 3a. DL-vs-DL exclusion: UL MPDCCH is DL RX and cannot overlap active DL MPDCCH/PDSCH.
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1,
                    EmtcUeCategory::CAT_M1,
                    EmtcDuplexMode::FD_FDD,
                    EmtcCeMode::CE_MODE_A,
                    8,
                    0,
                    8,
                    false);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            // sf=0 with DL+UL queued: DL gets [0, 12]; UL MPDCCH [0, 3] must be blocked on DL.
            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(), 1u, "DL scheduled at sf=0 ([0, 12])");
            NS_TEST_EXPECT_MSG_EQ(
                ulGrants.size(),
                0u,
                "FD-FDD must not schedule UL DL-MPDCCH [0, 3] overlapping DL MPDCCH [0, 3]");

            // sf=5 and sf=12 (inside/boundary of DL PDSCH [5, 12]): both DL and UL MPDCCH blocked.
            for (uint64_t sf : {uint64_t{5}, uint64_t{12}})
            {
                h.Step(sf, dlGrants, ulGrants);
                NS_TEST_EXPECT_MSG_EQ(dlGrants.size(),
                                      0u,
                                      "FD-FDD must block overlapping DL RX at sf=" << sf);
                NS_TEST_EXPECT_MSG_EQ(
                    ulGrants.size(),
                    0u,
                    "FD-FDD must block UL DL-MPDCCH overlapping active DL PDSCH at sf=" << sf);
            }

            // sf=13 (after DL PDSCH [5, 12] ends): UL MPDCCH [13, 16] succeeds with 0 ms DL gap.
            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(13, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(),
                                  1u,
                                  "FD-FDD allows UL DL-MPDCCH at sf=13 right after DL PDSCH ends");
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].mpdcchStartAbsSf, 13u, "UL MPDCCH starts sf=13");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataStartAbsSf, 20u, "UL PUSCH starts sf=20");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataEndAbsSf, 27u, "UL PUSCH ends sf=27");
            }
        }

        // 3b. UL-then-DL PUCCH-vs-PUSCH symmetry in FD-FDD:
        //     UL PUSCH [11, 26]; DL at sf=8 has PUCCH [24, 24] (collides with PUSCH on UL).
        //     With feedback enabled -> blocked; with feedback disabled -> succeeds.
        //     DL at sf=11 has PDSCH [16, 23] inside PUSCH [11, 26] and PUCCH [27, 27] -> succeeds.
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1,
                    EmtcUeCategory::CAT_M1,
                    EmtcDuplexMode::FD_FDD,
                    EmtcCeMode::CE_MODE_A,
                    16,
                    0,
                    8,
                    true);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "UL #1 PUSCH [11, 26] scheduled at sf=0");

            h.ues[1].fixedReps = 8;
            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(8, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                0u,
                "FD-FDD UL must block DL with PUCCH [24, 24] colliding with PUSCH [11, 26]");

            h.Step(11, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "FD-FDD allows DL [11, 23] inside PUSCH [11, 26] when PUCCH [27, 27] is free");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].mpdcchStartAbsSf, 11u, "DL MPDCCH starts sf=11");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf, 16u, "DL PDSCH starts sf=16");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataEndAbsSf, 23u, "DL PDSCH ends sf=23");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].harqFeedbackAbsSf, 27u, "DL PUCCH at sf=27");
            }
        }

        // Same UL [11, 26] with HARQ feedback disabled (Rel-17): DL at sf=8 has no PUCCH.
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1,
                    EmtcUeCategory::CAT_M1,
                    EmtcDuplexMode::FD_FDD,
                    EmtcCeMode::CE_MODE_A,
                    16,
                    0,
                    8,
                    false);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "UL #1 PUSCH [11, 26] scheduled at sf=0");

            h.ues[1].fixedReps = 8;
            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(8, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "FD-FDD with HARQ feedback disabled allows DL [8, 20] inside PUSCH [11, 26]");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].mpdcchStartAbsSf, 8u, "DL MPDCCH starts sf=8");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf, 13u, "DL PDSCH starts sf=13");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataEndAbsSf, 20u, "DL PDSCH ends sf=20");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].harqFeedbackEnabled,
                                      false,
                                      "HARQ feedback disabled on DL grant");
            }
        }
    }

    /**
     * @brief Verify HD-FDD Type B still blocks simultaneous DL+UL and preserves 1-subframe
     *        TX/RX switching guards in both DL->UL and UL->DL directions.
     */
    void VerifyHdFddGuardPreserved()
    {
        // 4a. HD-FDD UL PUSCH [7, 14]: blocks sf=4, sf=14 (overlap) and sf=15 (0 ms UL->DL gap);
        //     allows sf=16 (1 ms UL->DL switching guard at sf=15).
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD, EmtcCeMode::CE_MODE_A, 8);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "HD-FDD UL PUSCH [7, 14] scheduled");

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            for (uint64_t sf : {uint64_t{4}, uint64_t{14}, uint64_t{15}})
            {
                h.Step(sf, dlGrants, ulGrants);
                NS_TEST_EXPECT_MSG_EQ(
                    dlGrants.size(),
                    0u,
                    "HD-FDD must block DL overlapping or violating 1 ms UL->DL guard at sf=" << sf);
            }

            h.Step(16, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(),
                                  1u,
                                  "HD-FDD allows DL at sf=16 with 1 ms guard after UL PUSCH sf=14");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].mpdcchStartAbsSf, 16u, "HD-FDD DL starts sf=16");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf, 21u, "HD-FDD PDSCH starts sf=21");
            }
        }

        // 4b. HD-FDD UL PUCCH [6, 6]: blocks sf=3 (0 ms DL->UL gap), sf=4/6 (overlap),
        //     sf=7 (0 ms UL->DL gap); allows sf=8 (1 ms guard at sf=7).
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD, EmtcCeMode::CE_MODE_A, 1);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(), 1u, "HD-FDD DL #1 scheduled (PUCCH [6, 6])");

            for (uint64_t sf : {uint64_t{3}, uint64_t{4}, uint64_t{6}, uint64_t{7}})
            {
                h.Step(sf, dlGrants, ulGrants);
                NS_TEST_EXPECT_MSG_EQ(
                    dlGrants.size(),
                    0u,
                    "HD-FDD must block DL colliding with UL PUCCH [6, 6] or its 1 ms guard at sf="
                        << sf);
            }

            h.Step(8, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(),
                                  1u,
                                  "HD-FDD allows DL #2 at sf=8 with 1 ms guard after PUCCH sf=6");
        }

        // 4c. HD-FDD UL PUSCH [5, 8]: blocks sf=2 (0 ms DL->UL gap), sf=3 (overlap),
        //     sf=9 (0 ms UL->DL gap); allows sf=10 (1 ms guard at sf=9).
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1,
                    EmtcUeCategory::CAT_M1,
                    EmtcDuplexMode::HD_FDD,
                    EmtcCeMode::CE_MODE_A,
                    4,
                    0,
                    8,
                    false);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "HD-FDD UL PUSCH [5, 8] scheduled");

            h.ues[1].fixedReps = 1;
            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            for (uint64_t sf : {uint64_t{2}, uint64_t{3}, uint64_t{9}})
            {
                h.Step(sf, dlGrants, ulGrants);
                NS_TEST_EXPECT_MSG_EQ(
                    dlGrants.size(),
                    0u,
                    "HD-FDD must block DL violating PUSCH [5, 8] or 1 ms guard at sf=" << sf);
            }

            h.Step(10, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(),
                                  1u,
                                  "HD-FDD allows DL at sf=10 with 1 ms guard after PUSCH sf=8");
        }
    }

    /**
     * @brief Verify NTN (K_offset = 40 ms, halfRtt = 20 ms) UE-local timeline decoupling for
     *        FD-FDD vs HD-FDD.
     */
    void VerifyNtnLocalTimelineDecoupling()
    {
        // FD-FDD NTN: UL at sf=0 -> UE DL [20, 23], UE UL [27, 34];
        //             DL at sf=4 -> UE DL [24, 36] overlaps UE UL [27, 34], UE PUCCH [40, 40].
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1,
                    EmtcUeCategory::CAT_M1,
                    EmtcDuplexMode::FD_FDD,
                    EmtcCeMode::CE_MODE_A,
                    8,
                    40,
                    16,
                    true);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "NTN FD-FDD UL scheduled at sf=0");
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataStartAbsSf, 47u, "NTN UL PUSCH starts sf=47");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].dataEndAbsSf, 54u, "NTN UL PUSCH ends sf=54");
            }

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(4, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "NTN FD-FDD allows UE-local DL [24, 36] simultaneous with UE-local UL [27, 34]");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].mpdcchStartAbsSf,
                                      4u,
                                      "NTN DL MPDCCH starts sf=4");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf, 9u, "NTN DL PDSCH starts sf=9");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataEndAbsSf, 16u, "NTN DL PDSCH ends sf=16");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].harqFeedbackAbsSf, 60u, "NTN DL PUCCH at sf=60");
            }
        }

        // HD-FDD NTN: same UE-local overlap at sf=4 and 0 ms gap at sf=15 blocked; sf=16 allowed.
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1,
                    EmtcUeCategory::CAT_M1,
                    EmtcDuplexMode::HD_FDD,
                    EmtcCeMode::CE_MODE_A,
                    8,
                    40,
                    16,
                    true);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "NTN HD-FDD UL scheduled at sf=0");

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(4, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(),
                                  0u,
                                  "NTN HD-FDD must block UE-local DL/UL overlap at sf=4");

            h.Step(15, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(),
                                  0u,
                                  "NTN HD-FDD must block 0 ms UE-local UL->DL gap at sf=15");

            h.Step(16, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(),
                                  1u,
                                  "NTN HD-FDD allows DL at sf=16 with 1 ms UE-local guard");
        }
    }

    /**
     * @brief Verify Cat-M2 4-NB FD-FDD across RR/PF/CE-Aware subclasses, mixed FD-FDD + HD-FDD
     *        per-RNTI isolation, and reservation pruning past sf=1000.
     */
    void VerifyCatM2SubclassesMultiUeAndPruning()
    {
        // 6a. Cat-M2 FD-FDD (all 4 narrowbands on 5 MHz carrier) across all scheduler subclasses.
        const std::array<const char*, 3> typeIds = {"ns3::EmtcRrScheduler",
                                                    "ns3::EmtcPfScheduler",
                                                    "ns3::EmtcCeAwareScheduler"};

        for (const char* schedType : typeIds)
        {
            ObjectFactory factory;
            factory.SetTypeId(schedType);
            SchedulerHarness h(factory.Create<EmtcScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M2, EmtcDuplexMode::FD_FDD, EmtcCeMode::CE_MODE_A, 8);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(),
                                  1u,
                                  "Cat-M2 FD-FDD UL scheduled with " << schedType);
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].numNarrowbands,
                                      4u,
                                      "Cat-M2 UL uses 4 narrowbands with " << schedType);
            }

            h.ues[1].dlBufferBytes = 5000;
            h.ues[1].ulBufferBytes = 0;
            h.Step(4, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "Cat-M2 FD-FDD simultaneous 4-NB DL+UL must succeed with " << schedType);
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].numNarrowbands,
                                      4u,
                                      "Cat-M2 DL uses 4 narrowbands with " << schedType);
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].dataStartAbsSf,
                                      9u,
                                      "Cat-M2 DL PDSCH starts at sf=9 with " << schedType);
            }
        }

        // 6b & 6c. Mixed FD-FDD (RNTI 1) + HD-FDD (RNTI 2) in one 50-PRB cell + pruning at sf=1200.
        {
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 50);
            h.AddUe(1, EmtcUeCategory::CAT_M1, EmtcDuplexMode::FD_FDD, EmtcCeMode::CE_MODE_A, 8);
            h.AddUe(2, EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD, EmtcCeMode::CE_MODE_A, 8);

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            h.ues[1].ulBufferBytes = 5000;
            h.ues[2].ulBufferBytes = 5000;
            h.Step(0, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 2u, "Both FD-FDD and HD-FDD UEs get UL at sf=0");
            std::set<uint16_t> ulRntis;
            for (const auto& g : ulGrants)
            {
                ulRntis.insert(g.rnti);
            }
            NS_TEST_EXPECT_MSG_EQ(ulRntis.count(1), 1u, "RNTI 1 (FD-FDD) got UL grant");
            NS_TEST_EXPECT_MSG_EQ(ulRntis.count(2), 1u, "RNTI 2 (HD-FDD) got UL grant");

            // At sf=4, only RNTI 1 (FD-FDD) can receive DL while both have UL PUSCH [7, 14].
            h.ues[1].ulBufferBytes = 0;
            h.ues[2].ulBufferBytes = 0;
            h.ues[1].dlBufferBytes = 5000;
            h.ues[2].dlBufferBytes = 5000;
            h.Step(4, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(),
                                  1u,
                                  "Only FD-FDD UE gets simultaneous DL at sf=4 in mixed cell");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].rnti, 1u, "DL grant belongs to FD-FDD RNTI 1");
            }

            // At sf=16, HD-FDD RNTI 2 has 1 ms guard after UL PUSCH [7, 14] and gets DL.
            h.ues[1].dlBufferBytes = 0;
            h.ues[2].dlBufferBytes = 5000;
            h.Step(16, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(), 1u, "HD-FDD RNTI 2 gets DL at sf=16");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].rnti, 2u, "DL grant belongs to HD-FDD RNTI 2");
            }

            // Jump past pruning cutoff (> 1000 subframes) and verify both DL and UL tracking remain
            // accurate after PruneOldReservations(1200).
            h.ues[1].fixedReps = 16;
            h.ues[1].dlBufferBytes = 0;
            h.ues[1].ulBufferBytes = 5000;
            h.ues[2].dlBufferBytes = 0;
            h.ues[2].ulBufferBytes = 0;
            h.Step(1200, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "Post-prune FD-FDD UL scheduled at sf=1200");

            // sf=1208: UL PUSCH [1219, 1234] overlaps active UL [1211, 1226] -> still blocked.
            h.Step(1208, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                ulGrants.size(),
                0u,
                "Post-prune active UL reservation [1211, 1226] still blocks UL at sf=1208");

            // sf=1211: DL [1211, 1223] + PUCCH [1227, 1227] overlaps UL [1211, 1226] -> succeeds.
            h.ues[1].fixedReps = 8;
            h.ues[1].ulBufferBytes = 0;
            h.ues[1].dlBufferBytes = 5000;
            h.Step(1211, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                1u,
                "Post-prune FD-FDD DL [1211, 1223] succeeds during UL [1211, 1226]");

            h.Step(1212, dlGrants, ulGrants);
            NS_TEST_EXPECT_MSG_EQ(
                dlGrants.size(),
                0u,
                "Post-prune active DL reservation [1211, 1223] still blocks DL at sf=1212");
        }
    }

    /**
     * @brief Verify end-to-end schedule invariants over an 80 ms deterministic bidirectional loop
     *        comparing FD-FDD vs HD-FDD.
     */
    void VerifyBidirectionalLoopInvariants()
    {
        struct LoopResult
        {
            uint32_t dlCount{0};                 ///< Total DL grants scheduled
            uint32_t ulCount{0};                 ///< Total UL grants scheduled
            uint32_t dlSameDirCollisions{0};     ///< Overlapping DL RX subframes
            uint32_t ulSameDirCollisions{0};     ///< Overlapping UL TX subframes
            uint32_t simultaneousDlUlSfs{0};     ///< Subframes with both DL RX and UL TX
            uint32_t simultaneousPdschPuschSfs{0}; ///< Subframes with both PDSCH and PUSCH
            uint32_t guardViolations{0};         ///< Pairs with |dlSf - ulSf| < 2
        };

        auto runLoop = [](EmtcDuplexMode duplex) {
            LoopResult res;
            SchedulerHarness h(CreateObject<EmtcRrScheduler>(), 25);
            h.AddUe(1, EmtcUeCategory::CAT_M1, duplex, EmtcCeMode::CE_MODE_A, 8, 0, 16, true);

            std::set<uint64_t> dlRxSfs;
            std::set<uint64_t> ulTxSfs;
            std::set<uint64_t> pdschSfs;
            std::set<uint64_t> puschSfs;

            h.ues[1].ulBufferBytes = 5000;
            h.ues[1].dlBufferBytes = 0;

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            for (uint64_t sf = 0; sf < 80; ++sf)
            {
                h.Step(sf, dlGrants, ulGrants);

                for (const auto& g : dlGrants)
                {
                    ++res.dlCount;
                    for (uint64_t s = g.mpdcchStartAbsSf; s <= g.dataEndAbsSf; ++s)
                    {
                        if (!dlRxSfs.insert(s).second)
                        {
                            ++res.dlSameDirCollisions;
                        }
                    }
                    for (uint64_t s = g.dataStartAbsSf; s <= g.dataEndAbsSf; ++s)
                    {
                        pdschSfs.insert(s);
                    }
                    if (g.harqFeedbackEnabled)
                    {
                        for (uint64_t s = g.harqFeedbackAbsSf;
                             s < g.harqFeedbackAbsSf + g.pucchRepetitions;
                             ++s)
                        {
                            if (!ulTxSfs.insert(s).second)
                            {
                                ++res.ulSameDirCollisions;
                            }
                        }
                    }
                    h.ues[1].dlBufferBytes = 0;
                    h.ues[1].ulBufferBytes = 5000;
                }

                for (const auto& g : ulGrants)
                {
                    ++res.ulCount;
                    for (uint64_t s = g.mpdcchStartAbsSf; s <= g.mpdcchEndAbsSf; ++s)
                    {
                        if (!dlRxSfs.insert(s).second)
                        {
                            ++res.dlSameDirCollisions;
                        }
                    }
                    for (uint64_t s = g.dataStartAbsSf; s <= g.dataEndAbsSf; ++s)
                    {
                        if (!ulTxSfs.insert(s).second)
                        {
                            ++res.ulSameDirCollisions;
                        }
                        puschSfs.insert(s);
                    }
                    h.ues[1].ulBufferBytes = 0;
                    h.ues[1].dlBufferBytes = 5000;
                }
            }

            for (uint64_t d : dlRxSfs)
            {
                if (ulTxSfs.count(d) > 0)
                {
                    ++res.simultaneousDlUlSfs;
                }
                for (uint64_t u : ulTxSfs)
                {
                    uint64_t diff = (d > u) ? (d - u) : (u - d);
                    if (diff < 2)
                    {
                        ++res.guardViolations;
                    }
                }
            }
            for (uint64_t d : pdschSfs)
            {
                if (puschSfs.count(d) > 0)
                {
                    ++res.simultaneousPdschPuschSfs;
                }
            }
            return res;
        };

        LoopResult fd = runLoop(EmtcDuplexMode::FD_FDD);
        LoopResult hd = runLoop(EmtcDuplexMode::HD_FDD);

        // FD-FDD invariants: zero same-direction collisions, 2x cadence, genuine DL+UL overlap.
        NS_TEST_EXPECT_MSG_EQ(fd.dlSameDirCollisions, 0u, "FD-FDD has zero DL-vs-DL collisions");
        NS_TEST_EXPECT_MSG_EQ(fd.ulSameDirCollisions, 0u, "FD-FDD has zero UL-vs-UL collisions");
        NS_TEST_EXPECT_MSG_EQ(fd.dlCount, 5u, "FD-FDD schedules 5 DL grants over 80 ms");
        NS_TEST_EXPECT_MSG_EQ(fd.ulCount, 5u, "FD-FDD schedules 5 UL grants over 80 ms");
        NS_TEST_EXPECT_MSG_EQ(fd.simultaneousPdschPuschSfs,
                              30u,
                              "FD-FDD achieves 30 simultaneous PDSCH+PUSCH subframes over 80 ms");
        NS_TEST_EXPECT_MSG_GT(fd.simultaneousDlUlSfs,
                              fd.simultaneousPdschPuschSfs,
                              "FD-FDD also overlaps MPDCCH with UL PUSCH/PUCCH");

        // HD-FDD invariants: zero collisions, zero simultaneous DL+UL, strict 1-sf switching guard.
        NS_TEST_EXPECT_MSG_EQ(hd.dlSameDirCollisions, 0u, "HD-FDD has zero DL-vs-DL collisions");
        NS_TEST_EXPECT_MSG_EQ(hd.ulSameDirCollisions, 0u, "HD-FDD has zero UL-vs-UL collisions");
        NS_TEST_EXPECT_MSG_EQ(hd.dlCount, 2u, "HD-FDD schedules 2 DL grants over 80 ms");
        NS_TEST_EXPECT_MSG_EQ(hd.ulCount, 3u, "HD-FDD schedules 3 UL grants over 80 ms");
        NS_TEST_EXPECT_MSG_EQ(hd.simultaneousDlUlSfs, 0u, "HD-FDD has zero simultaneous DL+UL");
        NS_TEST_EXPECT_MSG_EQ(hd.simultaneousPdschPuschSfs,
                              0u,
                              "HD-FDD has zero simultaneous PDSCH+PUSCH");
        NS_TEST_EXPECT_MSG_EQ(hd.guardViolations,
                              0u,
                              "HD-FDD enforces >= 1 sf TX/RX switching guard on all transitions");
        NS_TEST_EXPECT_MSG_GT(fd.dlCount + fd.ulCount,
                              hd.dlCount + hd.ulCount,
                              "FD-FDD schedules strictly more bidirectional grants than HD-FDD");
    }

    void DoRun() override
    {
        VerifyFdFddSimultaneousDlAndUl();
        VerifyFdFddPucchAndUlPipelining();
        VerifyFdFddSameDirectionExclusion();
        VerifyHdFddGuardPreserved();
        VerifyNtnLocalTimelineDecoupling();
        VerifyCatM2SubclassesMultiUeAndPruning();
        VerifyBidirectionalLoopInvariants();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.213 Sec. 9.1.5 UL-grant MPDCCH narrowband separation from UL PUSCH
 *        narrowband in EmtcScheduler::TryScheduleUlUe() and EmtcEnbPhy::SendMpdcchDci().
 *
 * Ensures that when the scheduler reserves a DL narrowband (chosenDlNb) for a UL-grant MPDCCH
 * that differs from the allocated UL PUSCH narrowband (chosenUlNb):
 * - DL MPDCCH is transmitted on chosenDlNb (including frequency hopping and wrap-around) with
 *   active PRBs and PSD confined to chosenDlNb and zero DL self-collision.
 * - UL PUSCH continues to transmit on chosenUlNb (including Cat-M2 4-NB allocations and hopping).
 * - DL-assignment MPDCCH continues to transmit on its reserved DL narrowband when chosenNb > 0.
 */
class EmtcUlGrantMpdcchNarrowbandTestCase : public TestCase
{
  public:
    EmtcUlGrantMpdcchNarrowbandTestCase()
        : TestCase("eMTC UL-grant MPDCCH transmits on reserved DL narrowband without collision")
    {
    }

  private:
    /**
     * @brief Plain POD snapshot of a single subframe transmission observed on a SpectrumChannel.
     */
    struct CapturedSpectrumTx
    {
        uint64_t txStartSf{0};                               ///< TX start subframe (EndRx - 1 ms)
        EmtcSignalType signalType{EmtcSignalType::DL_PDSCH}; ///< Physical channel type
        uint16_t rnti{0};                                    ///< Target or source UE RNTI
        uint8_t narrowbandIndex{0};                          ///< Transmitted narrowband index
        std::vector<uint16_t> activePrbs;                    ///< Occupied PRB indices
        std::vector<double> psdValues;                       ///< Per-PRB RX PSD samples (W/Hz)
        uint16_t repetitionIndex{0};                         ///< Repetition index (0..R-1)
        uint16_t totalRepetitions{1};                        ///< Total repetition count R
        bool isHopSubframe{false};                           ///< True if NB hopped on this rep
        uint64_t logicalSubframe{0};                         ///< Scheduled bundle start subframe
        bool hasUlDci{false};                                ///< True if MPDCCH_UL_DCI attached
        bool hasDlDci{false};                                ///< True if MPDCCH_DL_DCI attached
        uint8_t dciGrantStartNb{0};                          ///< Attached DCI startNarrowband
    };

    /**
     * @brief Extract a POD snapshot from an EmtcSpectrumSignalParameters delivery.
     *
     * @param params Received spectrum signal parameters.
     * @return CapturedSpectrumTx snapshot holding no ns-3 Ptr references.
     */
    static CapturedSpectrumTx CaptureSignal(Ptr<const EmtcSpectrumSignalParameters> params)
    {
        CapturedSpectrumTx rec;
        Time now = Simulator::Now();
        Time txStart = (now >= params->duration) ? (now - params->duration) : Seconds(0.0);
        rec.txStartSf = static_cast<uint64_t>(txStart.GetMilliSeconds());
        rec.signalType = params->signalType;
        rec.rnti = params->rnti;
        rec.narrowbandIndex = params->narrowbandIndex;
        rec.activePrbs = params->activePrbs;
        if (params->psd)
        {
            rec.psdValues.resize(params->psd->GetValuesN());
            for (std::size_t i = 0; i < rec.psdValues.size(); ++i)
            {
                rec.psdValues[i] = (*params->psd)[i];
            }
        }
        rec.repetitionIndex = params->repetitionIndex;
        rec.totalRepetitions = params->totalRepetitions;
        rec.isHopSubframe = params->isHopSubframe;
        rec.logicalSubframe = params->logicalSubframe;
        for (const auto& m : params->ctrlMsgList)
        {
            if (!m)
            {
                continue;
            }
            if (m->GetMessageType() == EmtcControlMessage::MessageType::MPDCCH_UL_DCI)
            {
                auto dci = DynamicCast<EmtcMpdcchDciMessage>(m);
                rec.hasUlDci = true;
                if (dci)
                {
                    rec.dciGrantStartNb = dci->grant.startNarrowband;
                }
            }
            else if (m->GetMessageType() == EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
            {
                auto dci = DynamicCast<EmtcMpdcchDciMessage>(m);
                rec.hasDlDci = true;
                if (dci)
                {
                    rec.dciGrantStartNb = dci->grant.startNarrowband;
                }
            }
        }
        return rec;
    }

    /**
     * @brief Count overlapping (subframe, PRB) pairs across captured signals.
     *
     * @param signals Captured spectrum transmissions on one link direction.
     * @param ignoreBroadcast Skip DL_BROADCAST signals when checking collisions.
     * @return Number of (subframe, PRB) slots occupied by more than one signal.
     */
    static uint32_t CountPrbCollisions(const std::vector<CapturedSpectrumTx>& signals,
                                       bool ignoreBroadcast = true)
    {
        std::map<std::pair<uint64_t, uint16_t>, uint32_t> occupancy;
        for (const auto& s : signals)
        {
            if (ignoreBroadcast && s.signalType == EmtcSignalType::DL_BROADCAST)
            {
                continue;
            }
            for (uint16_t prb : s.activePrbs)
            {
                ++occupancy[{s.txStartSf, prb}];
            }
        }
        uint32_t collisions = 0;
        for (const auto& kv : occupancy)
        {
            if (kv.second > 1u)
            {
                ++collisions;
            }
        }
        return collisions;
    }

    /**
     * @brief Filter captured signals by signal type, RNTI, and optional start subframe range.
     *
     * @param signals Source signal list.
     * @param type Required EmtcSignalType.
     * @param rnti Required RNTI.
     * @param minSf Minimum txStartSf (inclusive).
     * @param maxSf Maximum txStartSf (inclusive).
     * @return Matching captured signals sorted by txStartSf then repetitionIndex.
     */
    static std::vector<CapturedSpectrumTx> FilterSignals(
        const std::vector<CapturedSpectrumTx>& signals,
        EmtcSignalType type,
        uint16_t rnti,
        uint64_t minSf = 0,
        uint64_t maxSf = std::numeric_limits<uint64_t>::max())
    {
        std::vector<CapturedSpectrumTx> out;
        for (const auto& s : signals)
        {
            if (s.signalType == type && s.rnti == rnti && s.txStartSf >= minSf &&
                s.txStartSf <= maxSf)
            {
                out.push_back(s);
            }
        }
        std::sort(out.begin(), out.end(), [](const CapturedSpectrumTx& a, const CapturedSpectrumTx& b) {
            if (a.txStartSf != b.txStartSf)
            {
                return a.txStartSf < b.txStartSf;
            }
            return a.repetitionIndex < b.repetitionIndex;
        });
        return out;
    }

    /**
     * @brief Assert narrowband index, exact active PRBs, and PRB-confined PSD energy.
     *
     * @param rec Captured signal to verify.
     * @param expectedNb Expected starting narrowband index.
     * @param expectedNumNbs Expected narrowband count (1 for MPDCCH/Cat-M1, 4 for Cat-M2).
     * @param expectedNumPrbs Expected PRB count.
     * @param systemPrbs System bandwidth in PRBs.
     * @param label Human-readable failure context.
     */
    void AssertSignalOnNarrowband(const CapturedSpectrumTx& rec,
                                  uint8_t expectedNb,
                                  uint8_t expectedNumNbs,
                                  uint8_t expectedNumPrbs,
                                  uint16_t systemPrbs,
                                  const std::string& label)
    {
        const std::vector<uint16_t> expectedPrbs = EmtcCommon::GetAllocatedPrbs(expectedNb,
                                                                                expectedNumNbs,
                                                                                expectedNumPrbs,
                                                                                systemPrbs);
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rec.narrowbandIndex),
                              static_cast<uint32_t>(expectedNb),
                              label << ": narrowbandIndex mismatch");
        NS_TEST_EXPECT_MSG_EQ(rec.activePrbs.size(),
                              expectedPrbs.size(),
                              label << ": activePrbs size mismatch");
        if (rec.activePrbs.size() == expectedPrbs.size())
        {
            for (std::size_t i = 0; i < expectedPrbs.size(); ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(rec.activePrbs[i],
                                      expectedPrbs[i],
                                      label << ": activePrbs[" << i << "] mismatch");
            }
        }
        NS_TEST_EXPECT_MSG_EQ(rec.psdValues.size(),
                              static_cast<std::size_t>(systemPrbs),
                              label << ": PSD vector length must match systemPrbs");
        if (rec.psdValues.size() == static_cast<std::size_t>(systemPrbs))
        {
            std::set<uint16_t> expectedSet(expectedPrbs.begin(), expectedPrbs.end());
            for (uint16_t prb = 0; prb < systemPrbs; ++prb)
            {
                if (expectedSet.count(prb) > 0)
                {
                    NS_TEST_EXPECT_MSG_GT(rec.psdValues[prb],
                                          0.0,
                                          label << ": expected non-zero PSD on PRB " << prb);
                }
                else
                {
                    NS_TEST_EXPECT_MSG_EQ(rec.psdValues[prb],
                                          0.0,
                                          label << ": unexpected PSD leakage on PRB " << prb);
                }
            }
        }
    }

    /**
     * @brief Deterministic Scheduler + eNB PHY + UE PHY harness with passive DL/UL spectrum probes
     *        and RAII cleanup.
     */
    struct SchedPhyRig
    {
        static constexpr double kDlFreqHz = 1.8e9;   ///< Downlink carrier frequency (Hz)
        static constexpr double kUlFreqHz = 1.71e9;  ///< Uplink carrier frequency (Hz)
        static constexpr uint16_t kCellId = 1;       ///< Serving cell ID
        static constexpr double kPathlossDb = 110.0; ///< Deterministic channel pathloss (dB)

        uint16_t systemPrbs{25};                         ///< System bandwidth in PRBs
        Ptr<Node> enbNode;                               ///< eNB node
        Ptr<Node> ueNode;                                ///< UE node
        Ptr<MultiModelSpectrumChannel> dlCh;             ///< Downlink spectrum channel
        Ptr<MultiModelSpectrumChannel> ulCh;             ///< Uplink spectrum channel
        Ptr<EmtcSpectrumPhy> enbDlSpec;                  ///< eNB DL SpectrumPhy
        Ptr<EmtcSpectrumPhy> enbUlSpec;                  ///< eNB UL SpectrumPhy
        Ptr<EmtcSpectrumPhy> dlProbeSpec;                ///< Passive DL spectrum probe
        Ptr<EmtcSpectrumPhy> ulProbeSpec;                ///< Passive UL spectrum probe
        Ptr<EmtcSpectrumPhy> ueDlSpec;                   ///< UE DL SpectrumPhy
        Ptr<EmtcSpectrumPhy> ueUlSpec;                   ///< UE UL SpectrumPhy
        Ptr<EmtcEnbPhy> enbPhy;                          ///< eNB PHY under test
        Ptr<EmtcUePhy> uePhy;                            ///< UE PHY emitting UL PUSCH grants
        Ptr<EmtcScheduler> scheduler;                    ///< Scheduler under test
        std::map<uint16_t, EmtcSchedulerUeInfo> ues;     ///< Connected UE scheduling entries
        std::function<void(uint64_t)> onSubframeHook;    ///< Per-subframe test hook

        /**
         * @brief Construct and wire a deterministic Scheduler + PHY test rig.
         *
         * @param sched Scheduler instance to test.
         * @param prbs LTE carrier bandwidth in PRBs (25 for 5 MHz, 50 for 10 MHz).
         * @param dlOut Destination vector for captured DL spectrum transmissions.
         * @param ulOut Destination vector for captured UL spectrum transmissions.
         */
        SchedPhyRig(Ptr<EmtcScheduler> sched,
                    uint16_t prbs,
                    std::vector<CapturedSpectrumTx>* dlOut,
                    std::vector<CapturedSpectrumTx>* ulOut)
            : systemPrbs(prbs),
              scheduler(sched)
        {
            enbNode = CreateObject<Node>();
            ueNode = CreateObject<Node>();

            MobilityHelper mob;
            Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
            pos->Add(Vector(0.0, 0.0, 25.0));
            pos->Add(Vector(100.0, 0.0, 1.5));
            mob.SetPositionAllocator(pos);
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(enbNode);
            mob.Install(ueNode);

            auto makeChannel = []() {
                auto ch = CreateObject<MultiModelSpectrumChannel>();
                auto loss = CreateObject<FixedRssLossModel>();
                loss->SetAttribute("Rss", DoubleValue(-kPathlossDb));
                ch->AddPropagationLossModel(loss);
                return ch;
            };
            dlCh = makeChannel();
            ulCh = makeChannel();

            auto makeAnt = []() {
                auto ant = CreateObject<IsotropicAntennaModel>();
                ant->SetAttribute("Gain", DoubleValue(0.0));
                return ant;
            };

            Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
            Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();

            enbDlSpec = CreateObject<EmtcSpectrumPhy>();
            enbDlSpec->SetMobility(enbMob);
            enbDlSpec->SetChannel(dlCh);
            enbDlSpec->SetAntenna(makeAnt());

            enbUlSpec = CreateObject<EmtcSpectrumPhy>();
            enbUlSpec->SetMobility(enbMob);
            enbUlSpec->SetChannel(ulCh);
            enbUlSpec->SetAntenna(makeAnt());

            dlProbeSpec = CreateObject<EmtcSpectrumPhy>();
            dlProbeSpec->SetMobility(ueMob);
            dlProbeSpec->SetChannel(dlCh);
            dlProbeSpec->SetAntenna(makeAnt());
            dlProbeSpec->ConfigureSpectrum(kDlFreqHz, systemPrbs, 7.0);

            ulProbeSpec = CreateObject<EmtcSpectrumPhy>();
            ulProbeSpec->SetMobility(enbMob);
            ulProbeSpec->SetChannel(ulCh);
            ulProbeSpec->SetAntenna(makeAnt());
            ulProbeSpec->ConfigureSpectrum(kUlFreqHz, systemPrbs, 5.0);

            ueDlSpec = CreateObject<EmtcSpectrumPhy>();
            ueDlSpec->SetMobility(ueMob);
            ueDlSpec->SetChannel(dlCh);
            ueDlSpec->SetAntenna(makeAnt());

            ueUlSpec = CreateObject<EmtcSpectrumPhy>();
            ueUlSpec->SetMobility(ueMob);
            ueUlSpec->SetChannel(ulCh);
            ueUlSpec->SetAntenna(makeAnt());

            enbPhy = CreateObject<EmtcEnbPhy>();
            enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
            enbPhy->SetCellId(kCellId);
            enbPhy->SetTxPowerDbm(43.0);
            enbPhy->SetNoiseFigureDb(5.0);
            enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, systemPrbs);
            enbPhy->SetSibBroadcastInterval(Seconds(10.0));
            enbPhy->GetErrorModel()->AssignStreams(400);

            uePhy = CreateObject<EmtcUePhy>();
            uePhy->SetSpectrumPhys(ueDlSpec, ueUlSpec);
            uePhy->SetCellId(kCellId);
            uePhy->SetImsi(1);
            uePhy->SetRnti(1);
            uePhy->SetUeCategory(EmtcUeCategory::CAT_M1);
            uePhy->SetDuplexMode(EmtcDuplexMode::FD_FDD);
            uePhy->SetTxPowerDbm(23.0);
            uePhy->SetNoiseFigureDb(7.0);
            uePhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, systemPrbs);
            uePhy->SetServingEnbMobility(enbMob);
            uePhy->GetErrorModel()->AssignStreams(500);

            scheduler->ConfigureCell(systemPrbs);

            dlProbeSpec->SetRxEndCallback(MakeBoundCallback(
                +[](std::vector<CapturedSpectrumTx>* out,
                    Ptr<const EmtcSpectrumSignalParameters> params,
                    double /*rawSinr*/,
                    double /*rxPowerDbm*/) {
                    if (out && params)
                    {
                        out->push_back(CaptureSignal(params));
                    }
                },
                dlOut));

            ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
                +[](std::vector<CapturedSpectrumTx>* out,
                    Ptr<const EmtcSpectrumSignalParameters> params,
                    double /*rawSinr*/,
                    double /*rxPowerDbm*/) {
                    if (out && params)
                    {
                        out->push_back(CaptureSignal(params));
                    }
                },
                ulOut));

            dlCh->AddRx(dlProbeSpec);
            ulCh->AddRx(ulProbeSpec);

            enbPhy->SetSubframeIndicationCallback(MakeBoundCallback(
                +[](SchedPhyRig* self, uint64_t absSf) {
                    if (self && self->onSubframeHook)
                    {
                        self->onSubframeHook(absSf);
                    }
                },
                this));

            enbPhy->Initialize();
            uePhy->Initialize();
        }

        /**
         * @brief Dispose all ns-3 objects and destroy Simulator before stack captures unwind.
         */
        ~SchedPhyRig()
        {
            onSubframeHook = nullptr;
            if (enbPhy)
            {
                enbPhy->SetSubframeIndicationCallback(MakeNullCallback<void, uint64_t>());
            }
            if (dlProbeSpec)
            {
                dlProbeSpec->SetRxEndCallback(
                    MakeNullCallback<void, Ptr<const EmtcSpectrumSignalParameters>, double, double>());
            }
            if (ulProbeSpec)
            {
                ulProbeSpec->SetRxEndCallback(
                    MakeNullCallback<void, Ptr<const EmtcSpectrumSignalParameters>, double, double>());
            }
            for (auto& kv : ues)
            {
                if (kv.second.dlHarq)
                {
                    kv.second.dlHarq->Dispose();
                    kv.second.dlHarq = nullptr;
                }
                if (kv.second.ulHarq)
                {
                    kv.second.ulHarq->Dispose();
                    kv.second.ulHarq = nullptr;
                }
            }
            ues.clear();
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            if (uePhy)
            {
                uePhy->Dispose();
                uePhy = nullptr;
            }
            if (enbPhy)
            {
                enbPhy->Dispose();
                enbPhy = nullptr;
            }
            if (dlProbeSpec)
            {
                dlProbeSpec->Dispose();
                dlProbeSpec = nullptr;
            }
            if (ulProbeSpec)
            {
                ulProbeSpec->Dispose();
                ulProbeSpec = nullptr;
            }
            if (enbDlSpec)
            {
                enbDlSpec->Dispose();
                enbDlSpec = nullptr;
            }
            if (enbUlSpec)
            {
                enbUlSpec->Dispose();
                enbUlSpec = nullptr;
            }
            if (ueDlSpec)
            {
                ueDlSpec->Dispose();
                ueDlSpec = nullptr;
            }
            if (ueUlSpec)
            {
                ueUlSpec->Dispose();
                ueUlSpec = nullptr;
            }
            if (dlCh)
            {
                dlCh->Dispose();
                dlCh = nullptr;
            }
            if (ulCh)
            {
                ulCh->Dispose();
                ulCh = nullptr;
            }
            enbNode = nullptr;
            ueNode = nullptr;
            Simulator::Destroy();
        }

        SchedPhyRig(const SchedPhyRig&) = delete;
        SchedPhyRig& operator=(const SchedPhyRig&) = delete;

        /**
         * @brief Register a UE scheduling entry with deterministic link overrides.
         *
         * @param rnti UE C-RNTI.
         * @param cat UE category (CAT_M1 or CAT_M2).
         * @param fixedReps Fixed data repetition count.
         * @param hoppingEnabled Whether narrowband frequency hopping is enabled.
         * @param hopIntervalSubframes Hopping interval N_ch in subframes.
         * @param hopOffsetNbs Frequency hopping offset f_NB_hop in narrowbands.
         * @param kOffsetMs NTN K_offset in ms (0 for TN).
         */
        void AddUe(uint16_t rnti,
                   EmtcUeCategory cat,
                   uint16_t fixedReps,
                   bool hoppingEnabled = false,
                   uint16_t hopIntervalSubframes = 2,
                   uint8_t hopOffsetNbs = 1,
                   uint16_t kOffsetMs = 0)
        {
            EmtcSchedulerUeInfo info;
            info.rnti = rnti;
            info.ueCategory = cat;
            info.duplexMode = EmtcDuplexMode::FD_FDD;
            info.ceMode = EmtcCeMode::CE_MODE_A;
            info.ceLevel = EmtcCeLevel::CE_LEVEL_0;
            info.dlSinrDb = 12.0;
            info.ulSinrDb = 12.0;
            info.kOffsetMs = kOffsetMs;
            info.isReachableForDl = true;
            info.isUlSynced = true;
            info.freqHoppingEnabled = hoppingEnabled;
            info.hopIntervalSubframes = hopIntervalSubframes;
            info.hopOffsetNbs = hopOffsetNbs;
            info.fixedMcs = 5;
            info.fixedReps = fixedReps;

            info.dlHarq = CreateObject<EmtcHarqEntity>();
            info.dlHarq->Configure(8, 3, true);
            info.ulHarq = CreateObject<EmtcHarqEntity>();
            info.ulHarq->Configure(8, 3, true);
            ues[rnti] = std::move(info);
        }

        /**
         * @brief Schedule a subframe and transmit emitted DL/UL MPDCCH, DL PDSCH, and UL PUSCH.
         *
         * @param absSf Current eNB subframe index.
         * @param outDlGrants Output DL assignments.
         * @param outUlGrants Output UL grants.
         * @param transmitUlPusch If true, emit UL_PUSCH via uePhy->SendUlData().
         */
        void DispatchSubframe(uint64_t absSf,
                              std::vector<EmtcSchedulingGrant>& outDlGrants,
                              std::vector<EmtcSchedulingGrant>& outUlGrants,
                              bool transmitUlPusch = true)
        {
            outDlGrants.clear();
            outUlGrants.clear();
            scheduler->ScheduleSubframe(absSf, ues, outDlGrants, outUlGrants);

            for (const auto& grant : outDlGrants)
            {
                auto& ue = ues[grant.rnti];
                bool isRetx = (ue.dlHarq->GetTxProcess(grant.harqProcessId).state ==
                               EmtcHarqTxState::RETX_REQUIRED);
                Ptr<PacketBurst> burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(std::max<uint16_t>(1, grant.tbsBytes)));
                if (isRetx)
                {
                    ue.dlHarq->StartRetransmission(grant.harqProcessId, grant);
                }
                else
                {
                    ue.dlHarq->StartNewTransmission(grant.harqProcessId, grant, burst);
                }

                EmtcSchedulingGrant finalGrant = grant;
                finalGrant.ndi = ue.dlHarq->GetTxProcess(grant.harqProcessId).ndi;
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = finalGrant;
                enbPhy->SendMpdcchDci(dci);
                enbPhy->SendDlData(finalGrant, burst);
            }

            for (const auto& grant : outUlGrants)
            {
                auto& ue = ues[grant.rnti];
                bool isRetx = (ue.ulHarq->GetTxProcess(grant.harqProcessId).state ==
                               EmtcHarqTxState::RETX_REQUIRED);
                Ptr<PacketBurst> burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(std::max<uint16_t>(1, grant.tbsBytes)));
                if (isRetx)
                {
                    ue.ulHarq->StartRetransmission(grant.harqProcessId, grant);
                }
                else
                {
                    ue.ulHarq->StartNewTransmission(grant.harqProcessId, grant, burst);
                }

                EmtcSchedulingGrant finalGrant = grant;
                finalGrant.ndi = ue.ulHarq->GetTxProcess(grant.harqProcessId).ndi;
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::UPLINK);
                dci->grant = finalGrant;
                enbPhy->SendMpdcchDci(dci);

                if (transmitUlPusch)
                {
                    uePhy->SetRnti(finalGrant.rnti);
                    uePhy->SetUeCategory(ue.ueCategory);
                    uePhy->SendUlData(finalGrant, burst);
                }
            }
        }
    };

    /**
     * @brief Verify same-subframe DL + UL scheduling transmits UL-grant MPDCCH on its reserved DL
     *        narrowband without self-collision, while keeping UL PUSCH on the UL narrowband.
     */
    void VerifySameSubframeDlAndUlNoCollision()
    {
        // 1a. 2-UE 5 MHz (25 PRB, 4 NBs): UE 1 DL (NB 0) + UE 2 UL (chosenDlNb=1, chosenUlNb=0).
        {
            std::vector<CapturedSpectrumTx> dlTxs;
            std::vector<CapturedSpectrumTx> ulTxs;
            std::vector<EmtcSchedulingGrant> dlGrants10;
            std::vector<EmtcSchedulingGrant> ulGrants10;

            SchedPhyRig rig(CreateObject<EmtcRrScheduler>(), 25, &dlTxs, &ulTxs);
            rig.AddUe(1, EmtcUeCategory::CAT_M1, 1, false);
            rig.AddUe(2, EmtcUeCategory::CAT_M1, 1, false);

            rig.onSubframeHook = [&](uint64_t sf) {
                if (sf == 10)
                {
                    rig.ues[1].dlBufferBytes = 500;
                    rig.ues[2].ulBufferBytes = 500;
                    rig.DispatchSubframe(sf, dlGrants10, ulGrants10, true);
                }
            };

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(dlGrants10.size(), 1u, "1a: UE 1 DL scheduled at sf=10");
            NS_TEST_EXPECT_MSG_EQ(ulGrants10.size(), 1u, "1a: UE 2 UL scheduled at sf=10");
            if (dlGrants10.size() == 1u && ulGrants10.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dlGrants10[0].startNarrowband),
                                      0u,
                                      "1a: UE 1 DL grant uses DL NB 0");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants10[0].startNarrowband),
                                      0u,
                                      "1a: UE 2 UL grant keeps UL PUSCH on UL NB 0");
            }

            NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(dlTxs, true),
                                  0u,
                                  "1a: Zero DL PRB self-collisions between DL and UL-grant MPDCCH");
            NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(ulTxs, true),
                                  0u,
                                  "1a: Zero UL PRB collisions");

            auto ue1Mpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 1, 10, 10);
            auto ue2Mpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 2, 10, 10);
            auto ue1Pdsch = FilterSignals(dlTxs, EmtcSignalType::DL_PDSCH, 1, 12, 12);
            auto ue2Pusch = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 2, 14, 14);

            NS_TEST_EXPECT_MSG_EQ(ue1Mpdcch.size(), 1u, "1a: UE 1 DL MPDCCH observed at sf=10");
            NS_TEST_EXPECT_MSG_EQ(ue2Mpdcch.size(), 1u, "1a: UE 2 UL-grant MPDCCH observed sf=10");
            NS_TEST_EXPECT_MSG_EQ(ue1Pdsch.size(), 1u, "1a: UE 1 DL PDSCH observed at sf=12");
            NS_TEST_EXPECT_MSG_EQ(ue2Pusch.size(), 1u, "1a: UE 2 UL PUSCH observed at sf=14");

            if (ue1Mpdcch.size() == 1u)
            {
                AssertSignalOnNarrowband(ue1Mpdcch[0], 0, 1, 6, 25, "1a UE1 DL MPDCCH");
                NS_TEST_EXPECT_MSG_EQ(ue1Mpdcch[0].hasDlDci, true, "1a: UE 1 carries DL DCI");
            }
            if (ue2Mpdcch.size() == 1u)
            {
                AssertSignalOnNarrowband(ue2Mpdcch[0], 1, 1, 6, 25, "1a UE2 UL-grant MPDCCH");
                NS_TEST_EXPECT_MSG_EQ(ue2Mpdcch[0].hasUlDci, true, "1a: UE 2 carries UL DCI");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ue2Mpdcch[0].dciGrantStartNb),
                                      0u,
                                      "1a: Attached UL DCI preserves PUSCH UL NB 0");
            }
            if (ue1Pdsch.size() == 1u)
            {
                AssertSignalOnNarrowband(ue1Pdsch[0], 0, 1, 6, 25, "1a UE1 DL PDSCH");
            }
            if (ue2Pusch.size() == 1u)
            {
                AssertSignalOnNarrowband(ue2Pusch[0], 0, 1, 6, 25, "1a UE2 UL PUSCH");
            }
        }

        // 1b. 4-UE stacking in 5 MHz (4 NBs): RNTI 1,2 DL (DL NB 0,1) + RNTI 3,4 UL
        //     (chosenDlNb=2,3 and chosenUlNb=0,1). Also verifies DL MPDCCH on chosenNb=1 != 0.
        {
            std::vector<CapturedSpectrumTx> dlTxs;
            std::vector<CapturedSpectrumTx> ulTxs;
            std::vector<EmtcSchedulingGrant> dlGrants20;
            std::vector<EmtcSchedulingGrant> ulGrants20;

            SchedPhyRig rig(CreateObject<EmtcRrScheduler>(), 25, &dlTxs, &ulTxs);
            for (uint16_t rnti = 1; rnti <= 4; ++rnti)
            {
                rig.AddUe(rnti, EmtcUeCategory::CAT_M1, 1, false);
            }

            rig.onSubframeHook = [&](uint64_t sf) {
                if (sf == 20)
                {
                    rig.ues[1].dlBufferBytes = 500;
                    rig.ues[2].dlBufferBytes = 500;
                    rig.ues[3].ulBufferBytes = 500;
                    rig.ues[4].ulBufferBytes = 500;
                    rig.DispatchSubframe(sf, dlGrants20, ulGrants20, true);
                }
            };

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(dlGrants20.size(), 2u, "1b: 2 DL grants scheduled at sf=20");
            NS_TEST_EXPECT_MSG_EQ(ulGrants20.size(), 2u, "1b: 2 UL grants scheduled at sf=20");
            NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(dlTxs, true),
                                  0u,
                                  "1b: All 4 MPDCCHs at sf=20 must occupy distinct DL NBs 0..3");
            NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(ulTxs, true),
                                  0u,
                                  "1b: Both UL PUSCHs at sf=24 must occupy distinct UL NBs 0..1");

            const std::array<uint8_t, 4> expectedDlNb = {0, 1, 2, 3};
            for (uint16_t rnti = 1; rnti <= 4; ++rnti)
            {
                auto mpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, rnti, 20, 20);
                NS_TEST_EXPECT_MSG_EQ(mpdcch.size(),
                                      1u,
                                      "1b: RNTI " << rnti << " MPDCCH observed at sf=20");
                if (mpdcch.size() == 1u)
                {
                    AssertSignalOnNarrowband(mpdcch[0],
                                             expectedDlNb[rnti - 1],
                                             1,
                                             6,
                                             25,
                                             "1b RNTI " + std::to_string(rnti) + " MPDCCH");
                }
            }

            // DL PDSCH for RNTI 2 must also stay on DL NB 1.
            auto ue2Pdsch = FilterSignals(dlTxs, EmtcSignalType::DL_PDSCH, 2, 22, 22);
            NS_TEST_EXPECT_MSG_EQ(ue2Pdsch.size(), 1u, "1b: RNTI 2 PDSCH observed at sf=22");
            if (ue2Pdsch.size() == 1u)
            {
                AssertSignalOnNarrowband(ue2Pdsch[0], 1, 1, 6, 25, "1b RNTI 2 DL PDSCH");
            }

            // UL PUSCH for RNTI 3 and RNTI 4 must stay on UL NBs 0 and 1.
            auto ue3Pusch = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 3, 24, 24);
            auto ue4Pusch = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 4, 24, 24);
            NS_TEST_EXPECT_MSG_EQ(ue3Pusch.size(), 1u, "1b: RNTI 3 PUSCH observed at sf=24");
            NS_TEST_EXPECT_MSG_EQ(ue4Pusch.size(), 1u, "1b: RNTI 4 PUSCH observed at sf=24");
            if (ue3Pusch.size() == 1u)
            {
                AssertSignalOnNarrowband(ue3Pusch[0], 0, 1, 6, 25, "1b RNTI 3 UL PUSCH");
            }
            if (ue4Pusch.size() == 1u)
            {
                AssertSignalOnNarrowband(ue4Pusch[0], 1, 1, 6, 25, "1b RNTI 4 UL PUSCH");
            }
        }
    }

    /**
     * @brief Verify both directions of chosenDlNb != chosenUlNb via external narrowband
     *        reservations (chosenDlNb > chosenUlNb and chosenDlNb < chosenUlNb) and UL HARQ
     *        retransmission scheduling.
     */
    void VerifyAsymmetricDlUlReservationsAndRetx()
    {
        std::vector<CapturedSpectrumTx> dlTxs;
        std::vector<CapturedSpectrumTx> ulTxs;
        std::vector<EmtcSchedulingGrant> dlGrants;
        std::vector<EmtcSchedulingGrant> ulGrants10;
        std::vector<EmtcSchedulingGrant> ulGrants20;
        std::vector<EmtcSchedulingGrant> ulGrants30;
        uint8_t retxPid = 255;

        SchedPhyRig rig(CreateObject<EmtcRrScheduler>(), 25, &dlTxs, &ulTxs);
        rig.AddUe(1, EmtcUeCategory::CAT_M1, 1, false);

        rig.onSubframeHook = [&](uint64_t sf) {
            if (sf == 10)
            {
                // 2a. chosenDlNb (2) > chosenUlNb (0): DL NBs 0..1 reserved at sf=10; UL free.
                rig.scheduler->ReserveNarrowbands(EmtcDirection::DOWNLINK, 0, 2, 10, 10);
                rig.ues[1].ulBufferBytes = 500;
                rig.DispatchSubframe(sf, dlGrants, ulGrants10, true);
            }
            else if (sf == 20)
            {
                // 2b. chosenDlNb (0) < chosenUlNb (1): DL NB 1 reserved at sf=20, UL NB 0 at sf=24.
                //     Buggy code overwrote startNarrowband=1 and collided with reserved DL NB 1.
                rig.scheduler->ReserveNarrowbands(EmtcDirection::DOWNLINK, 1, 1, 20, 20);
                rig.scheduler->ReserveNarrowbands(EmtcDirection::UPLINK, 0, 1, 24, 24);
                rig.ues[1].ulBufferBytes = 500;
                rig.DispatchSubframe(sf, dlGrants, ulGrants20, true);
                if (ulGrants20.size() == 1u)
                {
                    retxPid = ulGrants20[0].harqProcessId;
                }
            }
            else if (sf == 26 && retxPid < 8)
            {
                // Mark process retxPid as NACKed so it enters RETX_REQUIRED for sf=30.
                rig.ues[1].ulHarq->UpdateSubframe(sf);
                rig.ues[1].ulHarq->ReceiveFeedback(retxPid, false);
            }
            else if (sf == 30)
            {
                // 2c. UL HARQ retransmission with DL NBs 0..2 reserved (chosenDlNb=3, chosenUlNb=0).
                rig.scheduler->ReserveNarrowbands(EmtcDirection::DOWNLINK, 0, 3, 30, 30);
                rig.ues[1].ulBufferBytes = 0; // Only pending HARQ retx drives scheduling
                rig.DispatchSubframe(sf, dlGrants, ulGrants30, true);
            }
        };

        Simulator::Stop(MilliSeconds(40));
        Simulator::Run();

        // Check 2a: chosenDlNb = 2 (PRBs 13..18 skipping DC PRB 12 in 25 PRB), chosenUlNb = 0.
        NS_TEST_EXPECT_MSG_EQ(ulGrants10.size(), 1u, "2a: UL grant scheduled at sf=10");
        auto mpdcch10 = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 1, 10, 10);
        auto pusch14 = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 1, 14, 14);
        NS_TEST_EXPECT_MSG_EQ(mpdcch10.size(), 1u, "2a: DL MPDCCH observed at sf=10");
        NS_TEST_EXPECT_MSG_EQ(pusch14.size(), 1u, "2a: UL PUSCH observed at sf=14");
        if (mpdcch10.size() == 1u)
        {
            AssertSignalOnNarrowband(mpdcch10[0], 2, 1, 6, 25, "2a UL-grant MPDCCH on DL NB 2");
        }
        if (pusch14.size() == 1u)
        {
            AssertSignalOnNarrowband(pusch14[0], 0, 1, 6, 25, "2a UL PUSCH on UL NB 0");
        }

        // Check 2b: chosenDlNb = 0 (avoiding reserved DL NB 1), chosenUlNb = 1 (avoiding UL NB 0).
        NS_TEST_EXPECT_MSG_EQ(ulGrants20.size(), 1u, "2b: UL grant scheduled at sf=20");
        auto mpdcch20 = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 1, 20, 20);
        auto pusch24 = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 1, 24, 24);
        NS_TEST_EXPECT_MSG_EQ(mpdcch20.size(), 1u, "2b: DL MPDCCH observed at sf=20");
        NS_TEST_EXPECT_MSG_EQ(pusch24.size(), 1u, "2b: UL PUSCH observed at sf=24");
        if (mpdcch20.size() == 1u)
        {
            AssertSignalOnNarrowband(mpdcch20[0], 0, 1, 6, 25, "2b UL-grant MPDCCH on DL NB 0");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(mpdcch20[0].dciGrantStartNb),
                                  1u,
                                  "2b: Attached UL DCI preserves PUSCH UL NB 1");
        }
        if (pusch24.size() == 1u)
        {
            AssertSignalOnNarrowband(pusch24[0], 1, 1, 6, 25, "2b UL PUSCH on UL NB 1");
        }

        // Check 2c: UL HARQ retx uses chosenDlNb = 3 (PRBs 19..24) and chosenUlNb = 0.
        NS_TEST_EXPECT_MSG_EQ(ulGrants30.size(), 1u, "2c: UL HARQ retx grant scheduled at sf=30");
        if (ulGrants30.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants30[0].harqProcessId),
                                  static_cast<uint32_t>(retxPid),
                                  "2c: Retx reused NACKed HARQ process");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants30[0].rv),
                                  1u,
                                  "2c: Retx redundancy version is 1");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants30[0].startNarrowband),
                                  0u,
                                  "2c: Retx UL PUSCH stays on UL NB 0");
        }
        auto mpdcch30 = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 1, 30, 30);
        auto pusch34 = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 1, 34, 34);
        NS_TEST_EXPECT_MSG_EQ(mpdcch30.size(), 1u, "2c: Retx DL MPDCCH observed at sf=30");
        NS_TEST_EXPECT_MSG_EQ(pusch34.size(), 1u, "2c: Retx UL PUSCH observed at sf=34");
        if (mpdcch30.size() == 1u)
        {
            AssertSignalOnNarrowband(mpdcch30[0], 3, 1, 6, 25, "2c Retx UL-grant MPDCCH on NB 3");
        }
        if (pusch34.size() == 1u)
        {
            AssertSignalOnNarrowband(pusch34[0], 0, 1, 6, 25, "2c Retx UL PUSCH on UL NB 0");
        }
    }

    /**
     * @brief Verify multi-repetition frequency-hopped UL-grant MPDCCH hops from chosenDlNb
     *        (including wrap-around modulo numNarrowbands) without colliding with concurrent DL,
     *        while UL PUSCH hops from chosenUlNb.
     */
    void VerifyHoppedMultiRepetitionUlGrantMpdcch()
    {
        std::vector<CapturedSpectrumTx> dlTxs;
        std::vector<CapturedSpectrumTx> ulTxs;
        std::vector<EmtcSchedulingGrant> dlGrants10;
        std::vector<EmtcSchedulingGrant> ulGrants10;
        std::vector<EmtcSchedulingGrant> dlGrants40;
        std::vector<EmtcSchedulingGrant> ulGrants40;

        SchedPhyRig rig(CreateObject<EmtcRrScheduler>(), 25, &dlTxs, &ulTxs);
        // 8 data reps -> 4 MPDCCH reps; hopInterval=2, hopOffset=1 across 4 narrowbands.
        rig.AddUe(1, EmtcUeCategory::CAT_M1, 8, true, 2, 1);
        rig.AddUe(2, EmtcUeCategory::CAT_M1, 8, true, 2, 1);

        rig.onSubframeHook = [&](uint64_t sf) {
            if (sf == 10)
            {
                // 3a. UE 1 DL MPDCCH hops {0, 0, 1, 1}; UE 2 UL MPDCCH must reserve chosenDlNb=1
                //     and hop {1, 1, 2, 2} while UE 2 UL PUSCH hops {0, 0, 1, 1, 0, 0, 1, 1}.
                rig.ues[1].dlBufferBytes = 500;
                rig.ues[2].ulBufferBytes = 500;
                rig.DispatchSubframe(sf, dlGrants10, ulGrants10, true);
            }
            else if (sf == 40)
            {
                // 3b. Wrap-around hopping: reserve DL NB 0 on sf 40..41 only (free on 42..43)
                //     and DL NBs 1..2 on sf 40..43 -> only chosenDlNb=3 hopping {3, 3, 0, 0} fits.
                rig.ues[1].dlBufferBytes = 0;
                rig.ues[2].ulBufferBytes = 500;
                rig.scheduler->ReserveNarrowbands(EmtcDirection::DOWNLINK, 0, 1, 40, 41);
                rig.scheduler->ReserveNarrowbands(EmtcDirection::DOWNLINK, 1, 2, 40, 43);
                rig.DispatchSubframe(sf, dlGrants40, ulGrants40, true);
            }
        };

        Simulator::Stop(MilliSeconds(60));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(dlGrants10.size(), 1u, "3a: UE 1 DL scheduled at sf=10");
        NS_TEST_EXPECT_MSG_EQ(ulGrants10.size(), 1u, "3a: UE 2 UL scheduled at sf=10");
        NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(dlTxs, true),
                              0u,
                              "3a/3b: Zero DL PRB collisions across all hopped MPDCCH/PDSCH reps");
        NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(ulTxs, true),
                              0u,
                              "3a/3b: Zero UL PRB collisions");

        // Verify 3a: UE 1 MPDCCH {0, 0, 1, 1} vs UE 2 UL-grant MPDCCH {1, 1, 2, 2}.
        auto ue1Mpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 1, 10, 13);
        auto ue2Mpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 2, 10, 13);
        auto ue2Pusch = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 2, 17, 24);

        NS_TEST_EXPECT_MSG_EQ(ue1Mpdcch.size(), 4u, "3a: UE 1 has 4 hopped DL MPDCCH reps");
        NS_TEST_EXPECT_MSG_EQ(ue2Mpdcch.size(), 4u, "3a: UE 2 has 4 hopped UL-grant MPDCCH reps");
        NS_TEST_EXPECT_MSG_EQ(ue2Pusch.size(), 8u, "3a: UE 2 has 8 hopped UL PUSCH reps");

        const std::array<uint8_t, 4> ue1ExpNbs = {0, 0, 1, 1};
        const std::array<uint8_t, 4> ue2MpdcchExpNbs = {1, 1, 2, 2};
        const std::array<bool, 4> mpdcchExpHop = {false, false, true, false};

        if (ue1Mpdcch.size() == 4u && ue2Mpdcch.size() == 4u)
        {
            for (std::size_t r = 0; r < 4; ++r)
            {
                NS_TEST_EXPECT_MSG_EQ(ue1Mpdcch[r].txStartSf, 10u + r, "3a: UE1 MPDCCH sf");
                NS_TEST_EXPECT_MSG_EQ(ue2Mpdcch[r].txStartSf, 10u + r, "3a: UE2 MPDCCH sf");
                AssertSignalOnNarrowband(ue1Mpdcch[r],
                                         ue1ExpNbs[r],
                                         1,
                                         6,
                                         25,
                                         "3a UE1 MPDCCH rep " + std::to_string(r));
                AssertSignalOnNarrowband(ue2Mpdcch[r],
                                         ue2MpdcchExpNbs[r],
                                         1,
                                         6,
                                         25,
                                         "3a UE2 UL-grant MPDCCH rep " + std::to_string(r));
                NS_TEST_EXPECT_MSG_EQ(ue1Mpdcch[r].isHopSubframe,
                                      mpdcchExpHop[r],
                                      "3a: UE1 MPDCCH hop flag rep " << r);
                NS_TEST_EXPECT_MSG_EQ(ue2Mpdcch[r].isHopSubframe,
                                      mpdcchExpHop[r],
                                      "3a: UE2 MPDCCH hop flag rep " << r);
            }
        }

        const std::array<uint8_t, 8> ue2PuschExpNbs = {0, 0, 1, 1, 0, 0, 1, 1};
        const std::array<bool, 8> ue2PuschExpHop = {
            false, false, true, false, true, false, true, false};
        if (ue2Pusch.size() == 8u)
        {
            for (std::size_t r = 0; r < 8; ++r)
            {
                NS_TEST_EXPECT_MSG_EQ(ue2Pusch[r].txStartSf, 17u + r, "3a: UE2 PUSCH sf");
                AssertSignalOnNarrowband(ue2Pusch[r],
                                         ue2PuschExpNbs[r],
                                         1,
                                         6,
                                         25,
                                         "3a UE2 UL PUSCH rep " + std::to_string(r));
                NS_TEST_EXPECT_MSG_EQ(ue2Pusch[r].isHopSubframe,
                                      ue2PuschExpHop[r],
                                      "3a: UE2 PUSCH hop flag rep " << r);
            }
        }

        // Verify 3b: wrap-around UL-grant MPDCCH {3, 3, 0, 0} while PUSCH stays on {0,0,1,1,...}.
        NS_TEST_EXPECT_MSG_EQ(ulGrants40.size(), 1u, "3b: Wrap-around UL grant scheduled at sf=40");
        auto wrapMpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 2, 40, 43);
        auto wrapPusch = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 2, 47, 54);
        NS_TEST_EXPECT_MSG_EQ(wrapMpdcch.size(), 4u, "3b: 4 wrap-around MPDCCH reps observed");
        NS_TEST_EXPECT_MSG_EQ(wrapPusch.size(), 8u, "3b: 8 UL PUSCH reps observed");

        const std::array<uint8_t, 4> wrapExpNbs = {3, 3, 0, 0};
        if (wrapMpdcch.size() == 4u)
        {
            for (std::size_t r = 0; r < 4; ++r)
            {
                NS_TEST_EXPECT_MSG_EQ(wrapMpdcch[r].txStartSf, 40u + r, "3b: wrap MPDCCH sf");
                AssertSignalOnNarrowband(wrapMpdcch[r],
                                         wrapExpNbs[r],
                                         1,
                                         6,
                                         25,
                                         "3b wrap UL-grant MPDCCH rep " + std::to_string(r));
                NS_TEST_EXPECT_MSG_EQ(wrapMpdcch[r].isHopSubframe,
                                      mpdcchExpHop[r],
                                      "3b: wrap MPDCCH hop flag rep " << r);
            }
        }
        if (wrapPusch.size() == 8u)
        {
            for (std::size_t r = 0; r < 8; ++r)
            {
                AssertSignalOnNarrowband(wrapPusch[r],
                                         ue2PuschExpNbs[r],
                                         1,
                                         6,
                                         25,
                                         "3b wrap UL PUSCH rep " + std::to_string(r));
            }
        }
    }

    /**
     * @brief Verify Cat-M2 4-NB UL PUSCH allocations with high DL MPDCCH narrowbands in 10 MHz
     *        (50 PRB, 8 NBs), including chosenDlNb > maxStartNb (NB 5 vs maxStartNb 4) and
     *        concurrent Cat-M2 DL PDSCH (NB 0..3) + Cat-M2 UL-grant MPDCCH (NB 4).
     */
    void VerifyCatM2WidebandPuschWithHighDlMpdcchNb()
    {
        std::vector<CapturedSpectrumTx> dlTxs;
        std::vector<CapturedSpectrumTx> ulTxs;
        std::vector<EmtcSchedulingGrant> dlGrants;
        std::vector<EmtcSchedulingGrant> ulGrants10;
        std::vector<EmtcSchedulingGrant> dlGrants20;
        std::vector<EmtcSchedulingGrant> ulGrants22;

        SchedPhyRig rig(CreateObject<EmtcRrScheduler>(), 50, &dlTxs, &ulTxs);
        rig.AddUe(1, EmtcUeCategory::CAT_M2, 1, false);
        rig.AddUe(2, EmtcUeCategory::CAT_M2, 1, false);

        rig.onSubframeHook = [&](uint64_t sf) {
            if (sf == 10)
            {
                // 4a. Reserve DL NBs 0..4 (5 NBs) -> Cat-M2 UL chooses chosenDlNb=5 (> maxStartNb 4)
                //     for 1-NB MPDCCH and chosenUlNb=0 (4 NBs: 0..3, 24 PRBs) for PUSCH.
                rig.scheduler->ReserveNarrowbands(EmtcDirection::DOWNLINK, 0, 5, 10, 10);
                rig.ues[2].ulBufferBytes = 1000;
                rig.DispatchSubframe(sf, dlGrants, ulGrants10, true);
            }
            else if (sf == 20)
            {
                // 4b. UE 1 Cat-M2 DL: MPDCCH at sf=20 on NB 0, PDSCH at sf=22 on NB 0..3 (PRB 1..24).
                rig.ues[1].dlBufferBytes = 1000;
                rig.ues[2].ulBufferBytes = 0;
                rig.DispatchSubframe(sf, dlGrants20, ulGrants22, true);
            }
            else if (sf == 22)
            {
                // UE 2 Cat-M2 UL at sf=22 while UE 1 PDSCH occupies DL NB 0..3 -> chosenDlNb=4,
                // chosenUlNb=0 (4 NBs: 0..3).
                rig.ues[1].dlBufferBytes = 0;
                rig.ues[2].ulBufferBytes = 1000;
                rig.DispatchSubframe(sf, dlGrants, ulGrants22, true);
            }
        };

        Simulator::Stop(MilliSeconds(35));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(dlTxs, true),
                              0u,
                              "4a/4b: Zero DL PRB collisions in 10 MHz Cat-M2 cell");
        NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(ulTxs, true),
                              0u,
                              "4a/4b: Zero UL PRB collisions in 10 MHz Cat-M2 cell");

        // Check 4a: chosenDlNb = 5 (PRBs 31..36), chosenUlNb = 0 (4 NBs, PRBs 1..24).
        NS_TEST_EXPECT_MSG_EQ(ulGrants10.size(), 1u, "4a: Cat-M2 UL scheduled at sf=10");
        if (ulGrants10.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants10[0].startNarrowband),
                                  0u,
                                  "4a: Cat-M2 UL PUSCH starts at UL NB 0");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants10[0].numNarrowbands),
                                  4u,
                                  "4a: Cat-M2 UL PUSCH spans 4 narrowbands");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants10[0].numPrbs),
                                  24u,
                                  "4a: Cat-M2 UL PUSCH spans 24 PRBs");
        }
        auto mpdcch10 = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 2, 10, 10);
        auto pusch14 = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 2, 14, 14);
        NS_TEST_EXPECT_MSG_EQ(mpdcch10.size(), 1u, "4a: Cat-M2 UL-grant MPDCCH observed sf=10");
        NS_TEST_EXPECT_MSG_EQ(pusch14.size(), 1u, "4a: Cat-M2 UL PUSCH observed sf=14");
        if (mpdcch10.size() == 1u)
        {
            AssertSignalOnNarrowband(mpdcch10[0], 5, 1, 6, 50, "4a Cat-M2 MPDCCH on DL NB 5");
        }
        if (pusch14.size() == 1u)
        {
            AssertSignalOnNarrowband(pusch14[0], 0, 4, 24, 50, "4a Cat-M2 PUSCH on UL NB 0..3");
        }

        // Check 4b: at sf=22, UE 1 PDSCH occupies DL NB 0..3 and UE 2 MPDCCH occupies DL NB 4.
        NS_TEST_EXPECT_MSG_EQ(dlGrants20.size(), 1u, "4b: Cat-M2 DL scheduled at sf=20");
        NS_TEST_EXPECT_MSG_EQ(ulGrants22.size(), 1u, "4b: Cat-M2 UL scheduled at sf=22");
        auto ue1Pdsch22 = FilterSignals(dlTxs, EmtcSignalType::DL_PDSCH, 1, 22, 22);
        auto ue2Mpdcch22 = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 2, 22, 22);
        auto ue2Pusch26 = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 2, 26, 26);
        NS_TEST_EXPECT_MSG_EQ(ue1Pdsch22.size(), 1u, "4b: UE 1 Cat-M2 PDSCH observed sf=22");
        NS_TEST_EXPECT_MSG_EQ(ue2Mpdcch22.size(), 1u, "4b: UE 2 Cat-M2 MPDCCH observed sf=22");
        NS_TEST_EXPECT_MSG_EQ(ue2Pusch26.size(), 1u, "4b: UE 2 Cat-M2 PUSCH observed sf=26");
        if (ue1Pdsch22.size() == 1u)
        {
            AssertSignalOnNarrowband(ue1Pdsch22[0], 0, 4, 24, 50, "4b UE1 PDSCH on DL NB 0..3");
        }
        if (ue2Mpdcch22.size() == 1u)
        {
            AssertSignalOnNarrowband(ue2Mpdcch22[0], 4, 1, 6, 50, "4b UE2 MPDCCH on DL NB 4");
        }
        if (ue2Pusch26.size() == 1u)
        {
            AssertSignalOnNarrowband(ue2Pusch26[0], 0, 4, 24, 50, "4b UE2 PUSCH on UL NB 0..3");
        }
    }

    /**
     * @brief Verify all scheduler subclasses (RR, PF, CE-Aware) and NTN K_offset scheduling
     *        preserve reserved DL MPDCCH narrowbands without collision.
     */
    void VerifyAllSchedulersAndNtnKOffset()
    {
        const std::array<const char*, 3> typeIds = {"ns3::EmtcRrScheduler",
                                                    "ns3::EmtcPfScheduler",
                                                    "ns3::EmtcCeAwareScheduler"};

        for (const char* schedType : typeIds)
        {
            std::vector<CapturedSpectrumTx> dlTxs;
            std::vector<CapturedSpectrumTx> ulTxs;
            std::vector<EmtcSchedulingGrant> dlGrants10;
            std::vector<EmtcSchedulingGrant> ulGrants10;

            ObjectFactory factory;
            factory.SetTypeId(schedType);
            SchedPhyRig rig(factory.Create<EmtcScheduler>(), 25, &dlTxs, &ulTxs);
            rig.AddUe(1, EmtcUeCategory::CAT_M1, 1, false, 2, 1, 40);
            rig.AddUe(2, EmtcUeCategory::CAT_M1, 1, false, 2, 1, 40);

            rig.onSubframeHook = [&](uint64_t sf) {
                if (sf == 10)
                {
                    rig.ues[1].dlBufferBytes = 500;
                    rig.ues[2].ulBufferBytes = 500;
                    rig.DispatchSubframe(sf, dlGrants10, ulGrants10, false);
                }
            };

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(dlGrants10.size(),
                                  1u,
                                  "5: NTN DL scheduled at sf=10 with " << schedType);
            NS_TEST_EXPECT_MSG_EQ(ulGrants10.size(),
                                  1u,
                                  "5: NTN UL scheduled at sf=10 with " << schedType);
            if (ulGrants10.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulGrants10[0].dataStartAbsSf,
                                      54u,
                                      "5: NTN UL PUSCH scheduled at 10 + 4 + 40 = 54 with "
                                          << schedType);
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants10[0].startNarrowband),
                                      0u,
                                      "5: NTN UL PUSCH keeps UL NB 0 with " << schedType);
            }
            NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(dlTxs, true),
                                  0u,
                                  "5: Zero DL PRB collisions in NTN with " << schedType);

            auto ue1Mpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 1, 10, 10);
            auto ue2Mpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 2, 10, 10);
            NS_TEST_EXPECT_MSG_EQ(ue1Mpdcch.size(), 1u, "5: UE1 MPDCCH observed with " << schedType);
            NS_TEST_EXPECT_MSG_EQ(ue2Mpdcch.size(), 1u, "5: UE2 MPDCCH observed with " << schedType);
            if (ue1Mpdcch.size() == 1u)
            {
                AssertSignalOnNarrowband(ue1Mpdcch[0],
                                         0,
                                         1,
                                         6,
                                         25,
                                         std::string("5 UE1 MPDCCH ") + schedType);
            }
            if (ue2Mpdcch.size() == 1u)
            {
                AssertSignalOnNarrowband(ue2Mpdcch[0],
                                         1,
                                         1,
                                         6,
                                         25,
                                         std::string("5 UE2 UL-grant MPDCCH ") + schedType);
            }
        }
    }

    /**
     * @brief Verify end-to-end EmtcEnbMac -> EmtcEnbPhy -> EmtcUePhy -> EmtcUeMac -> EmtcRlc
     *        delivery with concurrent DL and UL grants in the same subframe, zero DL self-collision,
     *        UL-grant MPDCCH hopping on reserved DL NBs, and UL PUSCH hopping on allocated UL NBs.
     */
    void VerifyEndToEndMacPhyZeroDlSelfCollision()
    {
        struct MacPhyE2eRig
        {
            const double kDlFreqHz{1.8e9};     ///< Downlink carrier frequency (Hz)
            const double kUlFreqHz{1.71e9};    ///< Uplink carrier frequency (Hz)
            const uint16_t kSystemPrbs{25};    ///< 5 MHz carrier (4 narrowbands)
            const uint16_t kCellId{1};         ///< Serving cell ID
            const double kPathlossDb{110.0};   ///< Deterministic channel pathloss (dB)

            Ptr<Node> enbNode;                   ///< eNB node
            Ptr<Node> ue1Node;                   ///< UE 1 node (DL traffic)
            Ptr<Node> ue2Node;                   ///< UE 2 node (UL traffic)
            Ptr<MultiModelSpectrumChannel> dlCh; ///< Downlink spectrum channel
            Ptr<MultiModelSpectrumChannel> ulCh; ///< Uplink spectrum channel
            Ptr<EmtcSpectrumPhy> enbDlSpec;      ///< eNB DL SpectrumPhy
            Ptr<EmtcSpectrumPhy> enbUlSpec;      ///< eNB UL SpectrumPhy
            Ptr<EmtcSpectrumPhy> dlProbeSpec;    ///< Passive DL spectrum probe
            Ptr<EmtcSpectrumPhy> ulProbeSpec;    ///< Passive UL spectrum probe
            Ptr<EmtcSpectrumPhy> ue1DlSpec;      ///< UE 1 DL SpectrumPhy
            Ptr<EmtcSpectrumPhy> ue1UlSpec;      ///< UE 1 UL SpectrumPhy
            Ptr<EmtcSpectrumPhy> ue2DlSpec;      ///< UE 2 DL SpectrumPhy
            Ptr<EmtcSpectrumPhy> ue2UlSpec;      ///< UE 2 UL SpectrumPhy
            Ptr<EmtcEnbPhy> enbPhy;              ///< eNB PHY under test
            Ptr<EmtcEnbMac> enbMac;              ///< eNB MAC under test
            Ptr<EmtcUePhy> ue1Phy;               ///< UE 1 PHY
            Ptr<EmtcUeMac> ue1Mac;               ///< UE 1 MAC
            Ptr<EmtcUePhy> ue2Phy;               ///< UE 2 PHY
            Ptr<EmtcUeMac> ue2Mac;               ///< UE 2 MAC
            Ptr<EmtcHarqEntity> ue1DlHarq;       ///< UE 1 DL HARQ entity
            Ptr<EmtcHarqEntity> ue2DlHarq;       ///< UE 2 DL HARQ entity
            Ptr<EmtcRlc> enbUe1DlRlc;            ///< eNB-side DL RLC for UE 1
            Ptr<EmtcRlc> enbUe1UlRlc;            ///< eNB-side UL RLC for UE 1
            Ptr<EmtcRlc> enbUe2DlRlc;            ///< eNB-side DL RLC for UE 2
            Ptr<EmtcRlc> enbUe2UlRlc;            ///< eNB-side UL RLC for UE 2
            Ptr<EmtcRlc> ue1DlRlc;               ///< UE 1 DL RLC
            Ptr<EmtcRlc> ue1UlRlc;               ///< UE 1 UL RLC
            Ptr<EmtcRlc> ue2DlRlc;               ///< UE 2 DL RLC
            Ptr<EmtcRlc> ue2UlRlc;               ///< UE 2 UL RLC

            /**
             * @brief Construct a 1-eNB, 2-UE full MAC+PHY+RLC stack with passive DL/UL probes.
             *
             * @param dlOut Captured DL spectrum transmissions.
             * @param ulOut Captured UL spectrum transmissions.
             * @param ue1DlRxOut Delivered DL SDU sizes at UE 1 RLC.
             * @param enbUe2UlRxOut Delivered UL SDU sizes at eNB RLC for UE 2.
             */
            MacPhyE2eRig(std::vector<CapturedSpectrumTx>* dlOut,
                         std::vector<CapturedSpectrumTx>* ulOut,
                         std::vector<uint32_t>* ue1DlRxOut,
                         std::vector<uint32_t>* enbUe2UlRxOut)
            {
                enbNode = CreateObject<Node>();
                ue1Node = CreateObject<Node>();
                ue2Node = CreateObject<Node>();

                MobilityHelper mob;
                Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                pos->Add(Vector(0.0, 0.0, 25.0));
                pos->Add(Vector(100.0, 0.0, 1.5));
                pos->Add(Vector(120.0, 0.0, 1.5));
                mob.SetPositionAllocator(pos);
                mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                mob.Install(enbNode);
                mob.Install(ue1Node);
                mob.Install(ue2Node);

                auto makeChannel = [lossDb = kPathlossDb]() {
                    auto ch = CreateObject<MultiModelSpectrumChannel>();
                    auto loss = CreateObject<FixedRssLossModel>();
                    loss->SetAttribute("Rss", DoubleValue(-lossDb));
                    ch->AddPropagationLossModel(loss);
                    return ch;
                };
                dlCh = makeChannel();
                ulCh = makeChannel();

                auto makeSpec = [](Ptr<MobilityModel> m, Ptr<MultiModelSpectrumChannel> ch) {
                    auto spec = CreateObject<EmtcSpectrumPhy>();
                    auto ant = CreateObject<IsotropicAntennaModel>();
                    ant->SetAttribute("Gain", DoubleValue(0.0));
                    spec->SetMobility(m);
                    spec->SetChannel(ch);
                    spec->SetAntenna(ant);
                    return spec;
                };

                Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
                Ptr<MobilityModel> ue1Mob = ue1Node->GetObject<MobilityModel>();
                Ptr<MobilityModel> ue2Mob = ue2Node->GetObject<MobilityModel>();

                enbDlSpec = makeSpec(enbMob, dlCh);
                enbUlSpec = makeSpec(enbMob, ulCh);
                dlProbeSpec = makeSpec(ue1Mob, dlCh);
                dlProbeSpec->ConfigureSpectrum(kDlFreqHz, kSystemPrbs, 7.0);
                ulProbeSpec = makeSpec(enbMob, ulCh);
                ulProbeSpec->ConfigureSpectrum(kUlFreqHz, kSystemPrbs, 5.0);
                ue1DlSpec = makeSpec(ue1Mob, dlCh);
                ue1UlSpec = makeSpec(ue1Mob, ulCh);
                ue2DlSpec = makeSpec(ue2Mob, dlCh);
                ue2UlSpec = makeSpec(ue2Mob, ulCh);

                enbPhy = CreateObject<EmtcEnbPhy>();
                enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
                enbPhy->SetCellId(kCellId);
                enbPhy->SetTxPowerDbm(43.0);
                enbPhy->SetNoiseFigureDb(5.0);
                enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
                enbPhy->SetSibBroadcastInterval(Seconds(10.0));
                enbPhy->GetErrorModel()->AssignStreams(600);

                enbUe1DlRlc = CreateObject<EmtcRlc>();
                enbUe1UlRlc = CreateObject<EmtcRlc>();
                enbUe2DlRlc = CreateObject<EmtcRlc>();
                enbUe2UlRlc = CreateObject<EmtcRlc>();
                ue1DlRlc = CreateObject<EmtcRlc>();
                ue1UlRlc = CreateObject<EmtcRlc>();
                ue2DlRlc = CreateObject<EmtcRlc>();
                ue2UlRlc = CreateObject<EmtcRlc>();

                enbMac = CreateObject<EmtcEnbMac>();
                enbMac->SetScheduler(CreateObject<EmtcRrScheduler>());
                enbMac->SetPhy(enbPhy);
                enbMac->RegisterUe(1,
                                   1001,
                                   EmtcUeCategory::CAT_M1,
                                   EmtcDuplexMode::HD_FDD,
                                   EmtcCeMode::CE_MODE_A,
                                   EmtcCeLevel::CE_LEVEL_0,
                                   enbUe1DlRlc,
                                   enbUe1UlRlc);
                enbMac->RegisterUe(2,
                                   1002,
                                   EmtcUeCategory::CAT_M1,
                                   EmtcDuplexMode::HD_FDD,
                                   EmtcCeMode::CE_MODE_A,
                                   EmtcCeLevel::CE_LEVEL_0,
                                   enbUe2DlRlc,
                                   enbUe2UlRlc);
                enbMac->SetUeLinkAdaptationOverride(1, 5, 4);
                enbMac->SetUeLinkAdaptationOverride(2, 5, 4);
                enbMac->SetUeFrequencyHopping(1, true, 1, 1);
                enbMac->SetUeFrequencyHopping(2, true, 1, 1);
                // Hold UE 2 UL grant until t=10.5 ms so UE 1 DL and UE 2 UL fire together at sf=11.
                enbMac->SetUeUlSyncStatus(2, false);

                auto initUe = [&](Ptr<EmtcUePhy>& phy,
                                  Ptr<EmtcUeMac>& mac,
                                  Ptr<EmtcHarqEntity>& harq,
                                  Ptr<EmtcSpectrumPhy> dlS,
                                  Ptr<EmtcSpectrumPhy> ulS,
                                  Ptr<EmtcRlc> dlR,
                                  Ptr<EmtcRlc> ulR,
                                  uint16_t rnti,
                                  uint64_t imsi,
                                  int64_t stream) {
                    phy = CreateObject<EmtcUePhy>();
                    phy->SetSpectrumPhys(dlS, ulS);
                    phy->SetCellId(kCellId);
                    phy->SetImsi(imsi);
                    phy->SetRnti(rnti);
                    phy->SetUeCategory(EmtcUeCategory::CAT_M1);
                    phy->SetDuplexMode(EmtcDuplexMode::HD_FDD);
                    phy->SetTxPowerDbm(23.0);
                    phy->SetNoiseFigureDb(7.0);
                    phy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
                    phy->SetServingEnbMobility(enbMob);
                    phy->GetErrorModel()->AssignStreams(stream);

                    harq = CreateObject<EmtcHarqEntity>();
                    harq->Configure(8, 3, true);

                    mac = CreateObject<EmtcUeMac>();
                    mac->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));
                    mac->SetPhy(phy);
                    mac->SetRlcs(dlR, ulR);
                    mac->SetDlHarqEntity(harq);
                    mac->SetImsi(imsi);
                    mac->AssignStreams(stream + 10);
                    mac->SetConnected(rnti, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                };

                initUe(ue1Phy,
                       ue1Mac,
                       ue1DlHarq,
                       ue1DlSpec,
                       ue1UlSpec,
                       ue1DlRlc,
                       ue1UlRlc,
                       1,
                       1001,
                       610);
                initUe(ue2Phy,
                       ue2Mac,
                       ue2DlHarq,
                       ue2DlSpec,
                       ue2UlSpec,
                       ue2DlRlc,
                       ue2UlRlc,
                       2,
                       1002,
                       630);

                dlProbeSpec->SetRxEndCallback(MakeBoundCallback(
                    +[](std::vector<CapturedSpectrumTx>* out,
                        Ptr<const EmtcSpectrumSignalParameters> params,
                        double /*rawSinr*/,
                        double /*rxPowerDbm*/) {
                        if (out && params)
                        {
                            out->push_back(CaptureSignal(params));
                        }
                    },
                    dlOut));

                ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
                    +[](std::vector<CapturedSpectrumTx>* out,
                        Ptr<const EmtcSpectrumSignalParameters> params,
                        double /*rawSinr*/,
                        double /*rxPowerDbm*/) {
                        if (out && params)
                        {
                            out->push_back(CaptureSignal(params));
                        }
                    },
                    ulOut));

                ue1DlRlc->SetRxSduCallback(MakeBoundCallback(
                    +[](std::vector<uint32_t>* out, Ptr<Packet> p) {
                        if (out && p)
                        {
                            out->push_back(p->GetSize());
                        }
                    },
                    ue1DlRxOut));

                enbUe2UlRlc->SetRxSduCallback(MakeBoundCallback(
                    +[](std::vector<uint32_t>* out, Ptr<Packet> p) {
                        if (out && p)
                        {
                            out->push_back(p->GetSize());
                        }
                    },
                    enbUe2UlRxOut));

                dlCh->AddRx(dlProbeSpec);
                dlCh->AddRx(ue1DlSpec);
                dlCh->AddRx(ue2DlSpec);
                ulCh->AddRx(ulProbeSpec);
                ulCh->AddRx(enbUlSpec);

                enbPhy->Initialize();
                ue1Phy->Initialize();
                ue2Phy->Initialize();
            }

            /**
             * @brief Dispose all MAC/PHY/RLC/channel objects and destroy Simulator state.
             */
            ~MacPhyE2eRig()
            {
                if (dlProbeSpec)
                {
                    dlProbeSpec->SetRxEndCallback(
                        MakeNullCallback<void,
                                         Ptr<const EmtcSpectrumSignalParameters>,
                                         double,
                                         double>());
                }
                if (ulProbeSpec)
                {
                    ulProbeSpec->SetRxEndCallback(
                        MakeNullCallback<void,
                                         Ptr<const EmtcSpectrumSignalParameters>,
                                         double,
                                         double>());
                }
                if (ue1DlRlc)
                {
                    ue1DlRlc->SetRxSduCallback(MakeNullCallback<void, Ptr<Packet>>());
                }
                if (enbUe2UlRlc)
                {
                    enbUe2UlRlc->SetRxSduCallback(MakeNullCallback<void, Ptr<Packet>>());
                }

                for (auto* obj : {static_cast<Object*>(PeekPointer(ue1Mac)),
                                  static_cast<Object*>(PeekPointer(ue2Mac)),
                                  static_cast<Object*>(PeekPointer(enbMac)),
                                  static_cast<Object*>(PeekPointer(ue1Phy)),
                                  static_cast<Object*>(PeekPointer(ue2Phy)),
                                  static_cast<Object*>(PeekPointer(enbPhy)),
                                  static_cast<Object*>(PeekPointer(ue1DlHarq)),
                                  static_cast<Object*>(PeekPointer(ue2DlHarq)),
                                  static_cast<Object*>(PeekPointer(enbUe1DlRlc)),
                                  static_cast<Object*>(PeekPointer(enbUe1UlRlc)),
                                  static_cast<Object*>(PeekPointer(enbUe2DlRlc)),
                                  static_cast<Object*>(PeekPointer(enbUe2UlRlc)),
                                  static_cast<Object*>(PeekPointer(ue1DlRlc)),
                                  static_cast<Object*>(PeekPointer(ue1UlRlc)),
                                  static_cast<Object*>(PeekPointer(ue2DlRlc)),
                                  static_cast<Object*>(PeekPointer(ue2UlRlc)),
                                  static_cast<Object*>(PeekPointer(dlProbeSpec)),
                                  static_cast<Object*>(PeekPointer(ulProbeSpec)),
                                  static_cast<Object*>(PeekPointer(enbDlSpec)),
                                  static_cast<Object*>(PeekPointer(enbUlSpec)),
                                  static_cast<Object*>(PeekPointer(ue1DlSpec)),
                                  static_cast<Object*>(PeekPointer(ue1UlSpec)),
                                  static_cast<Object*>(PeekPointer(ue2DlSpec)),
                                  static_cast<Object*>(PeekPointer(ue2UlSpec)),
                                  static_cast<Object*>(PeekPointer(dlCh)),
                                  static_cast<Object*>(PeekPointer(ulCh))})
                {
                    if (obj)
                    {
                        obj->Dispose();
                    }
                }

                ue1Mac = nullptr;
                ue2Mac = nullptr;
                enbMac = nullptr;
                ue1Phy = nullptr;
                ue2Phy = nullptr;
                enbPhy = nullptr;
                ue1DlHarq = nullptr;
                ue2DlHarq = nullptr;
                enbUe1DlRlc = nullptr;
                enbUe1UlRlc = nullptr;
                enbUe2DlRlc = nullptr;
                enbUe2UlRlc = nullptr;
                ue1DlRlc = nullptr;
                ue1UlRlc = nullptr;
                ue2DlRlc = nullptr;
                ue2UlRlc = nullptr;
                dlProbeSpec = nullptr;
                ulProbeSpec = nullptr;
                enbDlSpec = nullptr;
                enbUlSpec = nullptr;
                ue1DlSpec = nullptr;
                ue1UlSpec = nullptr;
                ue2DlSpec = nullptr;
                ue2UlSpec = nullptr;
                dlCh = nullptr;
                ulCh = nullptr;
                enbNode = nullptr;
                ue1Node = nullptr;
                ue2Node = nullptr;
                Simulator::Destroy();
            }

            MacPhyE2eRig(const MacPhyE2eRig&) = delete;
            MacPhyE2eRig& operator=(const MacPhyE2eRig&) = delete;
        };

        std::vector<CapturedSpectrumTx> dlTxs;
        std::vector<CapturedSpectrumTx> ulTxs;
        std::vector<uint32_t> ue1DlRxSizes;
        std::vector<uint32_t> enbUe2UlRxSizes;

        MacPhyE2eRig rig(&dlTxs, &ulTxs, &ue1DlRxSizes, &enbUe2UlRxSizes);

        // At t=8.2 ms: UE 2 enqueues 40 B UL SDU and sends BSR (TX [8.2, 9.2), HD-FDD clear by 10.2).
        Simulator::Schedule(MilliSeconds(8) + MicroSeconds(200), [&]() {
            rig.ue2UlRlc->EnqueueSdu(Create<Packet>(40));
            rig.ue2Mac->NotifyUlDataQueued();
        });

        // At t=10.5 ms: enqueue 40 B DL SDU for UE 1 and release UE 2 UL sync so sf=11 schedules both.
        Simulator::Schedule(MilliSeconds(10) + MicroSeconds(500), [&]() {
            rig.enbUe1DlRlc->EnqueueSdu(Create<Packet>(40));
            rig.enbMac->SetUeUlSyncStatus(2, true);
        });

        Simulator::Stop(MilliSeconds(35));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(dlTxs, true),
                              0u,
                              "6: Full MAC+PHY stack must have zero DL PRB self-collisions");
        NS_TEST_EXPECT_MSG_EQ(CountPrbCollisions(ulTxs, true),
                              0u,
                              "6: Full MAC+PHY stack must have zero UL PRB collisions");

        // At sf=11..12: UE 1 DL MPDCCH hops {0, 1}; UE 2 UL-grant MPDCCH hops {1, 2}.
        auto ue1Mpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 1, 11, 12);
        auto ue2Mpdcch = FilterSignals(dlTxs, EmtcSignalType::DL_MPDCCH, 2, 11, 12);
        auto ue2Pusch = FilterSignals(ulTxs, EmtcSignalType::UL_PUSCH, 2, 16, 19);

        NS_TEST_EXPECT_MSG_EQ(ue1Mpdcch.size(), 2u, "6: UE 1 DL MPDCCH sent at sf=11..12");
        NS_TEST_EXPECT_MSG_EQ(ue2Mpdcch.size(), 2u, "6: UE 2 UL-grant MPDCCH sent at sf=11..12");
        NS_TEST_EXPECT_MSG_EQ(ue2Pusch.size(), 4u, "6: UE 2 UL PUSCH sent at sf=16..19");

        if (ue1Mpdcch.size() == 2u && ue2Mpdcch.size() == 2u)
        {
            AssertSignalOnNarrowband(ue1Mpdcch[0], 0, 1, 6, 25, "6 UE1 DL MPDCCH sf=11");
            AssertSignalOnNarrowband(ue1Mpdcch[1], 1, 1, 6, 25, "6 UE1 DL MPDCCH sf=12");
            AssertSignalOnNarrowband(ue2Mpdcch[0], 1, 1, 6, 25, "6 UE2 UL-grant MPDCCH sf=11");
            AssertSignalOnNarrowband(ue2Mpdcch[1], 2, 1, 6, 25, "6 UE2 UL-grant MPDCCH sf=12");
        }

        const std::array<uint8_t, 4> expPuschNbs = {0, 1, 0, 1};
        if (ue2Pusch.size() == 4u)
        {
            for (std::size_t r = 0; r < 4; ++r)
            {
                NS_TEST_EXPECT_MSG_EQ(ue2Pusch[r].txStartSf, 16u + r, "6: UE2 PUSCH sf");
                AssertSignalOnNarrowband(ue2Pusch[r],
                                         expPuschNbs[r],
                                         1,
                                         6,
                                         25,
                                         "6 UE2 UL PUSCH rep " + std::to_string(r));
            }
        }

        // End-to-end RLC delivery confirms both UE 1 DL and UE 2 UL succeeded cleanly.
        NS_TEST_EXPECT_MSG_EQ(ue1DlRxSizes.size(), 1u, "6: UE 1 received 1 DL RLC SDU");
        NS_TEST_EXPECT_MSG_EQ(enbUe2UlRxSizes.size(), 1u, "6: eNB received 1 UL RLC SDU from UE 2");
        if (ue1DlRxSizes.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(ue1DlRxSizes[0], 40u, "6: UE 1 DL SDU payload is 40 bytes");
        }
        if (enbUe2UlRxSizes.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(enbUe2UlRxSizes[0], 40u, "6: UE 2 UL SDU payload is 40 bytes");
        }
        NS_TEST_EXPECT_MSG_EQ(rig.ue1Phy->GetHdFddConflictDropCount(),
                              0u,
                              "6: UE 1 had zero HD-FDD conflict drops");
        NS_TEST_EXPECT_MSG_EQ(rig.ue2Phy->GetHdFddConflictDropCount(),
                              0u,
                              "6: UE 2 had zero HD-FDD conflict drops");
    }

    void DoRun() override
    {
        VerifySameSubframeDlAndUlNoCollision();
        VerifyAsymmetricDlUlReservationsAndRetx();
        VerifyHoppedMultiRepetitionUlGrantMpdcch();
        VerifyCatM2WidebandPuschWithHighDlMpdcchNb();
        VerifyAllSchedulersAndNtnKOffset();
        VerifyEndToEndMacPhyZeroDlSelfCollision();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.214 Sec. 5.1.1 per-RE RSRP measurement (fixing +18.6..24.6 dB wideband
 *        summation error and CE0-CE3 selection distortion) and 3GPP TS 36.104 eNB total carrier
 *        TX power budget enforcement across DL channels, LTE bandwidths, and simultaneous NBs.
 */
class EmtcRsrpPerReAndEnbTxPowerBudgetTestCase : public TestCase
{
  public:
    EmtcRsrpPerReAndEnbTxPowerBudgetTestCase()
        : TestCase("eMTC per-RE RSRP (TS 36.214 Sec. 5.1.1) and eNB carrier TX power budget (TS 36.104)")
    {
    }

  private:
    static constexpr double kDlFreqHz = 1.8e9;           ///< Downlink carrier frequency (Hz)
    static constexpr double kUlFreqHz = 1.71e9;          ///< Uplink carrier frequency (Hz)
    static constexpr uint16_t kCellId = 1;               ///< Serving cell ID
    static constexpr uint16_t kSubcarriersPerPrb = 12;   ///< LTE subcarriers per PRB

    /**
     * @brief Captured raw spectrum transmission from SpectrumChannel::TxSigParams.
     */
    struct CapturedTxPsd
    {
        Time txTime;                                             ///< Transmission start time
        EmtcSignalType signalType{EmtcSignalType::DL_PDSCH};     ///< Physical channel type
        uint16_t rnti{0};                                        ///< Target/source RNTI
        uint64_t imsi{0};                                        ///< Optional UE IMSI
        uint8_t narrowbandIndex{0};                              ///< Active narrowband index
        uint16_t repetitionIndex{0};                             ///< 0-based repetition index
        uint16_t totalRepetitions{1};                            ///< Total repetitions
        std::vector<uint16_t> activePrbs;                        ///< Active PRB indices
        std::vector<double> psdValues;                           ///< Raw TX PSD per PRB (W/Hz)
        double totalTxWatts{0.0};                                ///< Integrated TX power (W)
        double totalTxDbm{-200.0};                               ///< Integrated TX power (dBm)
        std::list<Ptr<EmtcControlMessage>> ctrlMsgs;             ///< Control messages carried
    };

    /**
     * @brief Captured DL control callback event from EmtcUePhy::SetDlCtrlRxCallback.
     */
    struct CapturedDlCtrl
    {
        Time rxTime;                                             ///< Reception completion time
        EmtcControlMessage::MessageType msgType{
            EmtcControlMessage::MessageType::SIB1_BR};           ///< Control message type
        double rsrpDbm{-200.0};                                  ///< Reported DL RSRP (dBm)
        double sinrDb{-200.0};                                   ///< Reported DL SINR (dB)
    };

    /**
     * @brief Extract raw PSD, integrated TX power, and metadata from a SpectrumChannel TX trace.
     *
     * @param baseParams SpectrumSignalParameters passed by SpectrumChannel::TxSigParams.
     * @return Populated CapturedTxPsd record.
     */
    static CapturedTxPsd CaptureTxParams(Ptr<SpectrumSignalParameters> baseParams)
    {
        CapturedTxPsd rec;
        rec.txTime = Simulator::Now();
        auto params = DynamicCast<EmtcSpectrumSignalParameters>(baseParams);
        if (!params)
        {
            return rec;
        }
        rec.signalType = params->signalType;
        rec.rnti = params->rnti;
        rec.imsi = params->imsi;
        rec.narrowbandIndex = params->narrowbandIndex;
        rec.repetitionIndex = params->repetitionIndex;
        rec.totalRepetitions = params->totalRepetitions;
        rec.activePrbs = params->activePrbs;
        rec.ctrlMsgs = params->ctrlMsgList;
        if (params->psd)
        {
            const std::size_t n = params->psd->GetValuesN();
            rec.psdValues.resize(n, 0.0);
            double sumW = 0.0;
            for (std::size_t i = 0; i < n; ++i)
            {
                const double val = (*params->psd)[i];
                rec.psdValues[i] = val;
                sumW += val * EMTC_PRB_BANDWIDTH_HZ;
            }
            rec.totalTxWatts = sumW;
            rec.totalTxDbm = EmtcCommon::WattsToDbm(sumW);
        }
        return rec;
    }

    /**
     * @brief Trace sink bridging SpectrumChannel::TxSigParams into a vector of CapturedTxPsd.
     *
     * @param out Destination capture vector.
     * @param baseParams Transmitted signal parameters.
     */
    static void OnChannelTxSigParams(std::vector<CapturedTxPsd>* out,
                                     Ptr<SpectrumSignalParameters> baseParams)
    {
        if (!out || !baseParams)
        {
            return;
        }
        if (DynamicCast<EmtcSpectrumSignalParameters>(baseParams))
        {
            out->push_back(CaptureTxParams(baseParams));
        }
    }

    /**
     * @brief Assert per-PRB PSD density, zero out-of-allocation leakage, and integrated TX power.
     *
     * @param tx Captured transmission record.
     * @param systemPrbs System carrier bandwidth in PRBs.
     * @param expectedPsdWPerHz Expected PSD on every active PRB (W/Hz).
     * @param expectedTotalDbm Expected integrated TX power across the carrier (dBm).
     * @param label Descriptive assertion label.
     */
    void AssertTxPsdAndPower(const CapturedTxPsd& tx,
                             uint16_t systemPrbs,
                             double expectedPsdWPerHz,
                             double expectedTotalDbm,
                             const std::string& label)
    {
        NS_TEST_EXPECT_MSG_EQ(tx.psdValues.size(),
                              static_cast<std::size_t>(systemPrbs),
                              label << ": TX PSD length must equal systemPrbs");
        NS_TEST_EXPECT_MSG_EQ_TOL(tx.totalTxDbm,
                                  expectedTotalDbm,
                                  1e-3,
                                  label << ": integrated TX power (dBm) mismatch");

        const std::set<uint16_t> activeSet(tx.activePrbs.begin(), tx.activePrbs.end());
        if (tx.psdValues.size() == static_cast<std::size_t>(systemPrbs))
        {
            for (uint16_t prb = 0; prb < systemPrbs; ++prb)
            {
                if (activeSet.count(prb) > 0)
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(tx.psdValues[prb],
                                              expectedPsdWPerHz,
                                              expectedPsdWPerHz * 1e-5,
                                              label << ": active PRB " << prb
                                                    << " PSD density mismatch");
                }
                else
                {
                    NS_TEST_EXPECT_MSG_EQ(tx.psdValues[prb],
                                          0.0,
                                          label << ": inactive PRB " << prb
                                                << " must have zero PSD");
                }
            }
        }
    }

    /**
     * @brief Verify 3GPP TS 36.214 Sec. 5.1.1 per-RE RSRP in isolation using direct known-PSD
     *        injection across 1, 6, and 24 PRBs, multi-rep bundles, non-uniform PSD, and extra loss.
     */
    void VerifyPerReRsrpIsolationAndBwInvariance()
    {
        constexpr uint16_t kSystemPrbs = 25;
        constexpr uint16_t kRnti = 7;
        constexpr double kLossDb = 100.0;
        constexpr double kPerReTxDbm = 10.0;
        constexpr double kExpectedRsrpDbm = kPerReTxDbm - kLossDb; // -90.0 dBm

        std::vector<CapturedDlCtrl> dlCtrls;
        std::array<double, 7> sampledLastRsrp{};
        sampledLastRsrp.fill(-200.0);

        /**
         * @brief Isolated UE PHY test rig with direct PSD injection and RAII teardown.
         */
        struct IsolationRig
        {
            Ptr<Node> enbNode;                   ///< Transmitter node
            Ptr<Node> ueNode;                    ///< UE receiver node
            Ptr<MultiModelSpectrumChannel> dlCh; ///< Downlink spectrum channel
            Ptr<MultiModelSpectrumChannel> ulCh; ///< Uplink spectrum channel
            Ptr<MatrixPropagationLossModel> dlLoss; ///< Deterministic DL pathloss model
            Ptr<EmtcSpectrumPhy> enbDlSpec;      ///< TX SpectrumPhy on DL channel
            Ptr<EmtcSpectrumPhy> ueDlSpec;       ///< UE DL SpectrumPhy
            Ptr<EmtcSpectrumPhy> ueUlSpec;       ///< UE UL SpectrumPhy
            Ptr<EmtcUePhy> uePhy;                ///< UE PHY under test

            /**
             * @brief Construct the isolated UE PHY rig.
             *
             * @param ctrlOut Capture vector for DlCtrlRxCallback events.
             * @param lossDb Deterministic DL/UL channel pathloss in dB.
             */
            IsolationRig(std::vector<CapturedDlCtrl>* ctrlOut, double lossDb)
            {
                enbNode = CreateObject<Node>();
                ueNode = CreateObject<Node>();

                MobilityHelper mob;
                Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                pos->Add(Vector(0.0, 0.0, 25.0));
                pos->Add(Vector(100.0, 0.0, 1.5));
                mob.SetPositionAllocator(pos);
                mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                mob.Install(enbNode);
                mob.Install(ueNode);

                Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
                Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();

                dlCh = CreateObject<MultiModelSpectrumChannel>();
                dlLoss = CreateObject<MatrixPropagationLossModel>();
                dlLoss->SetDefaultLoss(lossDb);
                dlLoss->SetLoss(enbMob, ueMob, lossDb, true);
                dlCh->AddPropagationLossModel(dlLoss);

                ulCh = CreateObject<MultiModelSpectrumChannel>();
                auto ulLoss = CreateObject<MatrixPropagationLossModel>();
                ulLoss->SetDefaultLoss(lossDb);
                ulLoss->SetLoss(enbMob, ueMob, lossDb, true);
                ulCh->AddPropagationLossModel(ulLoss);

                auto makeSpec = [](Ptr<MobilityModel> m, Ptr<MultiModelSpectrumChannel> ch) {
                    auto spec = CreateObject<EmtcSpectrumPhy>();
                    auto ant = CreateObject<IsotropicAntennaModel>();
                    ant->SetAttribute("Gain", DoubleValue(0.0));
                    spec->SetMobility(m);
                    spec->SetChannel(ch);
                    spec->SetAntenna(ant);
                    return spec;
                };

                enbDlSpec = makeSpec(enbMob, dlCh);
                enbDlSpec->ConfigureSpectrum(kDlFreqHz, kSystemPrbs, 5.0);
                ueDlSpec = makeSpec(ueMob, dlCh);
                ueUlSpec = makeSpec(ueMob, ulCh);

                uePhy = CreateObject<EmtcUePhy>();
                uePhy->SetSpectrumPhys(ueDlSpec, ueUlSpec);
                uePhy->SetCellId(kCellId);
                uePhy->SetImsi(1);
                uePhy->SetRnti(kRnti);
                uePhy->SetUeCategory(EmtcUeCategory::CAT_M2);
                uePhy->SetDuplexMode(EmtcDuplexMode::FD_FDD);
                uePhy->SetTxPowerDbm(23.0);
                uePhy->SetNoiseFigureDb(7.0);
                uePhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
                uePhy->SetServingEnbMobility(enbMob);
                uePhy->GetErrorModel()->AssignStreams(700);
                uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                    +[](std::vector<CapturedDlCtrl>* out,
                        Ptr<EmtcControlMessage> msg,
                        double rsrpDbm,
                        double sinrDb) {
                        if (out && msg)
                        {
                            out->push_back(
                                CapturedDlCtrl{Simulator::Now(), msg->GetMessageType(), rsrpDbm, sinrDb});
                        }
                    },
                    ctrlOut));

                dlCh->AddRx(ueDlSpec);
                uePhy->Initialize();
            }

            ~IsolationRig()
            {
                if (uePhy)
                {
                    uePhy->Dispose();
                    uePhy = nullptr;
                }
                for (auto* obj : {static_cast<Object*>(PeekPointer(enbDlSpec)),
                                  static_cast<Object*>(PeekPointer(ueDlSpec)),
                                  static_cast<Object*>(PeekPointer(ueUlSpec)),
                                  static_cast<Object*>(PeekPointer(dlCh)),
                                  static_cast<Object*>(PeekPointer(ulCh))})
                {
                    if (obj)
                    {
                        obj->Dispose();
                    }
                }
                enbDlSpec = nullptr;
                ueDlSpec = nullptr;
                ueUlSpec = nullptr;
                dlLoss = nullptr;
                dlCh = nullptr;
                ulCh = nullptr;
                enbNode = nullptr;
                ueNode = nullptr;
                Simulator::Destroy();
            }

            IsolationRig(const IsolationRig&) = delete;
            IsolationRig& operator=(const IsolationRig&) = delete;
        };

        IsolationRig rig(&dlCtrls, kLossDb);

        auto makeSignal = [&](EmtcSignalType type,
                              const std::vector<uint16_t>& prbs,
                              const std::vector<double>& perReTxDbmPerPrb,
                              uint64_t logicalSf,
                              uint16_t repIdx,
                              uint16_t totalReps,
                              Ptr<EmtcControlMessage> ctrlMsg) {
            Ptr<SpectrumModel> model =
                EmtcSpectrumValueHelper::GetSpectrumModel(kDlFreqHz, kSystemPrbs);
            Ptr<SpectrumValue> psd = Create<SpectrumValue>(model);
            for (std::size_t i = 0; i < prbs.size(); ++i)
            {
                const double reDbm = perReTxDbmPerPrb[i];
                (*psd)[prbs[i]] = EmtcCommon::DbmToWatts(reDbm) / EMTC_SUBCARRIER_SPACING_HZ;
            }

            auto sig = Create<EmtcSpectrumSignalParameters>();
            sig->signalType = type;
            sig->cellId = kCellId;
            sig->rnti = (type == EmtcSignalType::DL_BROADCAST) ? 0 : kRnti;
            sig->narrowbandIndex = 0;
            sig->activePrbs = prbs;
            sig->harqProcessId = 0;
            sig->ndi = true;
            sig->mcs = 0;
            sig->tbsBytes = EmtcCommon::GetTbsBytes(0,
                                                    static_cast<uint8_t>(prbs.size()),
                                                    (prbs.size() > 6) ? EmtcUeCategory::CAT_M2
                                                                      : EmtcUeCategory::CAT_M1,
                                                    EmtcCeMode::CE_MODE_A,
                                                    EmtcDirection::DOWNLINK);
            sig->repetitionIndex = repIdx;
            sig->totalRepetitions = totalReps;
            sig->ceMode = EmtcCeMode::CE_MODE_A;
            sig->ueCategory =
                (prbs.size() > 6) ? EmtcUeCategory::CAT_M2 : EmtcUeCategory::CAT_M1;
            sig->logicalSubframe = logicalSf;
            sig->duration = MilliSeconds(EMTC_TTI_MS);
            sig->psd = psd;
            if (ctrlMsg)
            {
                sig->ctrlMsgList.push_back(ctrlMsg);
            }
            return sig;
        };

        const std::vector<uint16_t> prbs6 = EmtcCommon::GetAllocatedPrbs(0, 1, 6, kSystemPrbs);
        const std::vector<uint16_t> prbs24 = EmtcCommon::GetAllocatedPrbs(0, 4, 24, kSystemPrbs);
        const std::vector<uint16_t> prbs1 = EmtcCommon::GetAllocatedPrbs(0, 1, 1, kSystemPrbs);

        // Stage 0 (t=10 ms): 6-PRB (72 REs) DL_BROADCAST -> per-RE RSRP = -90.0 dBm
        // (old wideband bug inflated this by +10*log10(72) = +18.57 dB to -71.43 dBm).
        Simulator::Schedule(MilliSeconds(10), [&, prbs6]() {
            auto sib1 = Create<EmtcSib1BrMessage>();
            sib1->cellId = kCellId;
            rig.enbDlSpec->StartTx(makeSignal(EmtcSignalType::DL_BROADCAST,
                                              prbs6,
                                              std::vector<double>(prbs6.size(), kPerReTxDbm),
                                              10,
                                              0,
                                              1,
                                              sib1));
        });
        Simulator::Schedule(MilliSeconds(12), [&]() {
            sampledLastRsrp[0] = rig.uePhy->GetLastRsrpDbm();
        });

        // Stage 1 (t=20 ms): 24-PRB (288 REs, Cat-M2) DL_PDSCH R=1 -> per-RE RSRP = -90.0 dBm
        // (old wideband bug inflated this by +10*log10(288) = +24.59 dB to -65.41 dBm).
        Simulator::Schedule(MilliSeconds(17), [&, prbs6]() {
            auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
            dci->grant.rnti = kRnti;
            dci->grant.direction = EmtcDirection::DOWNLINK;
            dci->grant.ceMode = EmtcCeMode::CE_MODE_A;
            dci->grant.harqProcessId = 1;
            dci->grant.ndi = true;
            dci->grant.mcs = 0;
            dci->grant.tbsBytes = EmtcCommon::GetTbsBytes(0,
                                                          24,
                                                          EmtcUeCategory::CAT_M2,
                                                          EmtcCeMode::CE_MODE_A,
                                                          EmtcDirection::DOWNLINK);
            dci->grant.startNarrowband = 0;
            dci->grant.mpdcchStartNarrowband = 0;
            dci->grant.numNarrowbands = 4;
            dci->grant.numPrbs = 24;
            dci->grant.mpdcchRepetitions = 1;
            dci->grant.dataRepetitions = 1;
            dci->grant.mpdcchStartAbsSf = 17;
            dci->grant.mpdcchEndAbsSf = 17;
            dci->grant.dataStartAbsSf = 20;
            dci->grant.dataEndAbsSf = 20;
            auto sig = makeSignal(EmtcSignalType::DL_MPDCCH,
                                  prbs6,
                                  std::vector<double>(prbs6.size(), kPerReTxDbm),
                                  17,
                                  0,
                                  1,
                                  dci);
            sig->harqProcessId = 1;
            rig.enbDlSpec->StartTx(sig);
        });
        Simulator::Schedule(MilliSeconds(20), [&, prbs24]() {
            auto ta = Create<EmtcTaCommandMessage>();
            ta->rnti = kRnti;
            auto sig = makeSignal(EmtcSignalType::DL_PDSCH,
                                  prbs24,
                                  std::vector<double>(prbs24.size(), kPerReTxDbm),
                                  20,
                                  0,
                                  1,
                                  ta);
            sig->harqProcessId = 1;
            rig.enbDlSpec->StartTx(sig);
        });
        Simulator::Schedule(MilliSeconds(22), [&]() {
            sampledLastRsrp[1] = rig.uePhy->GetLastRsrpDbm();
        });

        // Stage 2 (t=30 ms): 1-PRB (12 REs) DL_PDSCH R=1 -> per-RE RSRP = -90.0 dBm
        // (old wideband bug inflated this by +10*log10(12) = +10.79 dB to -79.21 dBm).
        Simulator::Schedule(MilliSeconds(27), [&, prbs6]() {
            auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
            dci->grant.rnti = kRnti;
            dci->grant.direction = EmtcDirection::DOWNLINK;
            dci->grant.ceMode = EmtcCeMode::CE_MODE_A;
            dci->grant.harqProcessId = 2;
            dci->grant.ndi = true;
            dci->grant.mcs = 0;
            dci->grant.tbsBytes = EmtcCommon::GetTbsBytes(0,
                                                          1,
                                                          EmtcUeCategory::CAT_M1,
                                                          EmtcCeMode::CE_MODE_A,
                                                          EmtcDirection::DOWNLINK);
            dci->grant.startNarrowband = 0;
            dci->grant.mpdcchStartNarrowband = 0;
            dci->grant.numNarrowbands = 1;
            dci->grant.numPrbs = 1;
            dci->grant.mpdcchRepetitions = 1;
            dci->grant.dataRepetitions = 1;
            dci->grant.mpdcchStartAbsSf = 27;
            dci->grant.mpdcchEndAbsSf = 27;
            dci->grant.dataStartAbsSf = 30;
            dci->grant.dataEndAbsSf = 30;
            auto sig = makeSignal(EmtcSignalType::DL_MPDCCH,
                                  prbs6,
                                  std::vector<double>(prbs6.size(), kPerReTxDbm),
                                  27,
                                  0,
                                  1,
                                  dci);
            sig->harqProcessId = 2;
            rig.enbDlSpec->StartTx(sig);
        });
        Simulator::Schedule(MilliSeconds(30), [&, prbs1]() {
            auto ta = Create<EmtcTaCommandMessage>();
            ta->rnti = kRnti;
            auto sig = makeSignal(EmtcSignalType::DL_PDSCH,
                                  prbs1,
                                  std::vector<double>(prbs1.size(), kPerReTxDbm),
                                  30,
                                  0,
                                  1,
                                  ta);
            sig->harqProcessId = 2;
            rig.enbDlSpec->StartTx(sig);
        });
        Simulator::Schedule(MilliSeconds(32), [&]() {
            sampledLastRsrp[2] = rig.uePhy->GetLastRsrpDbm();
        });

        // Stage 3 (t=40..43 ms): 6-PRB DL_MPDCCH R=4 -> avgRsrpDbm in DlCtrlRxCb = -90.0 dBm,
        // also carrying the DL DCI that schedules Stage 4 (24-PRB DL_PDSCH R=4 at t=50..53 ms).
        for (uint16_t r = 0; r < 4; ++r)
        {
            Simulator::Schedule(MilliSeconds(40 + r), [&, prbs6, r]() {
                Ptr<EmtcControlMessage> msg;
                if (r == 3)
                {
                    auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                    dci->grant.rnti = kRnti;
                    dci->grant.direction = EmtcDirection::DOWNLINK;
                    dci->grant.ceMode = EmtcCeMode::CE_MODE_A;
                    dci->grant.harqProcessId = 4;
                    dci->grant.ndi = true;
                    dci->grant.mcs = 0;
                    dci->grant.tbsBytes = EmtcCommon::GetTbsBytes(0,
                                                                  24,
                                                                  EmtcUeCategory::CAT_M2,
                                                                  EmtcCeMode::CE_MODE_A,
                                                                  EmtcDirection::DOWNLINK);
                    dci->grant.startNarrowband = 0;
                    dci->grant.mpdcchStartNarrowband = 0;
                    dci->grant.numNarrowbands = 4;
                    dci->grant.numPrbs = 24;
                    dci->grant.mpdcchRepetitions = 4;
                    dci->grant.dataRepetitions = 4;
                    dci->grant.mpdcchStartAbsSf = 40;
                    dci->grant.mpdcchEndAbsSf = 43;
                    dci->grant.dataStartAbsSf = 50;
                    dci->grant.dataEndAbsSf = 53;
                    msg = dci;
                }
                auto sig = makeSignal(EmtcSignalType::DL_MPDCCH,
                                      prbs6,
                                      std::vector<double>(prbs6.size(), kPerReTxDbm),
                                      40,
                                      r,
                                      4,
                                      msg);
                sig->harqProcessId = 4;
                rig.enbDlSpec->StartTx(sig);
            });
        }
        Simulator::Schedule(MilliSeconds(46), [&]() {
            sampledLastRsrp[3] = rig.uePhy->GetLastRsrpDbm();
        });

        // Stage 4 (t=50..53 ms): 24-PRB Cat-M2 DL_PDSCH R=4 -> avgRsrpDbm in DlCtrlRxCb = -90.0 dBm.
        for (uint16_t r = 0; r < 4; ++r)
        {
            Simulator::Schedule(MilliSeconds(50 + r), [&, prbs24, r]() {
                Ptr<EmtcControlMessage> msg;
                if (r == 3)
                {
                    auto ta = Create<EmtcTaCommandMessage>();
                    ta->rnti = kRnti;
                    msg = ta;
                }
                auto sig = makeSignal(EmtcSignalType::DL_PDSCH,
                                      prbs24,
                                      std::vector<double>(prbs24.size(), kPerReTxDbm),
                                      50,
                                      r,
                                      4,
                                      msg);
                sig->harqProcessId = 4;
                rig.enbDlSpec->StartTx(sig);
            });
        }
        Simulator::Schedule(MilliSeconds(56), [&]() {
            sampledLastRsrp[4] = rig.uePhy->GetLastRsrpDbm();
        });

        // Stage 5 (t=60 ms): Frequency-selective 6-PRB PSD (3 PRBs @ +10 dBm/RE, 3 PRBs @ 0 dBm/RE).
        // TS 36.214 Sec. 5.1.1 linear average = 0.5*(10 mW + 1 mW) = 5.5 mW (+7.4036 dBm) -> -92.5964 dBm.
        const double expectedLinearAvgRsrpDbm =
            EmtcCommon::WattsToDbm(0.5 * (EmtcCommon::DbmToWatts(10.0) + EmtcCommon::DbmToWatts(0.0))) -
            kLossDb;
        Simulator::Schedule(MilliSeconds(60), [&, prbs6]() {
            auto sib1 = Create<EmtcSib1BrMessage>();
            sib1->cellId = kCellId;
            const std::vector<double> selectiveReDbm = {10.0, 10.0, 10.0, 0.0, 0.0, 0.0};
            rig.enbDlSpec->StartTx(makeSignal(EmtcSignalType::DL_BROADCAST,
                                              prbs6,
                                              selectiveReDbm,
                                              60,
                                              0,
                                              1,
                                              sib1));
        });
        Simulator::Schedule(MilliSeconds(62), [&]() {
            sampledLastRsrp[5] = rig.uePhy->GetLastRsrpDbm();
        });

        // Stage 6 (t=70 ms): ExtraRxLossDb = 20 dB on 6-PRB DL_BROADCAST -> RSRP = -110.0 dBm.
        Simulator::Schedule(MilliSeconds(69), [&]() { rig.ueDlSpec->SetExtraRxLossDb(20.0); });
        Simulator::Schedule(MilliSeconds(70), [&, prbs6]() {
            auto sib1 = Create<EmtcSib1BrMessage>();
            sib1->cellId = kCellId;
            rig.enbDlSpec->StartTx(makeSignal(EmtcSignalType::DL_BROADCAST,
                                              prbs6,
                                              std::vector<double>(prbs6.size(), kPerReTxDbm),
                                              70,
                                              0,
                                              1,
                                              sib1));
        });
        Simulator::Schedule(MilliSeconds(72), [&]() {
            sampledLastRsrp[6] = rig.uePhy->GetLastRsrpDbm();
            rig.ueDlSpec->SetExtraRxLossDb(0.0);
        });

        Simulator::Stop(MilliSeconds(80));
        Simulator::Run();

        const std::array<double, 7> expectedRsrps = {
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            expectedLinearAvgRsrpDbm,
            kExpectedRsrpDbm - 20.0,
        };
        const std::array<const char*, 7> stageNames = {
            "1a: 6-PRB (72 RE) DL_BROADCAST per-RE RSRP",
            "1b: 24-PRB (288 RE) Cat-M2 DL_PDSCH R=1 per-RE RSRP",
            "1c: 1-PRB (12 RE) DL_PDSCH R=1 per-RE RSRP",
            "1d: 6-PRB DL_MPDCCH R=4 per-RE RSRP",
            "1e: 24-PRB Cat-M2 DL_PDSCH R=4 per-RE RSRP",
            "1f: Non-uniform 6-PRB linear-averaged per-RE RSRP",
            "1g: 6-PRB DL_BROADCAST with +20 dB ExtraRxLossDb",
        };

        for (std::size_t i = 0; i < expectedRsrps.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(sampledLastRsrp[i],
                                      expectedRsrps[i],
                                      1e-3,
                                      stageNames[i] << " (GetLastRsrpDbm)");
        }

        const std::array<double, 9> expectedCtrlRsrps = {
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            kExpectedRsrpDbm,
            expectedLinearAvgRsrpDbm,
            kExpectedRsrpDbm - 20.0,
        };
        NS_TEST_EXPECT_MSG_EQ(
            dlCtrls.size(),
            9u,
            "All 7 isolated stages plus 2 scheduling MPDCCH DCIs must deliver DlCtrlRxCb");
        if (dlCtrls.size() == 9u)
        {
            for (std::size_t i = 0; i < 9u; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(dlCtrls[i].rsrpDbm,
                                          expectedCtrlRsrps[i],
                                          1e-3,
                                          "Stage event #" << i << " (DlCtrlRxCallback rsrpDbm)");
            }
        }
    }

    /**
     * @brief Verify 3GPP TS 36.104 eNB total carrier TX power budget across DL_BROADCAST,
     *        DL_MPDCCH, DL_PDSCH, and DL control, across all LTE bandwidths (6..100 PRBs),
     *        with combined eNB->UE per-RE RSRP invariance and UE UL Power Class 3 preservation.
     */
    void VerifyEnbTxPowerBudgetPerChannelAndBandwidth()
    {
        constexpr double kEnbTxDbm = 43.0;
        constexpr double kUeTxDbm = 23.0;
        constexpr double kLossDb = 115.0;
        constexpr uint16_t kRnti = 11;

        /**
         * @brief Deterministic eNB-UE PHY loopback rig capturing raw TX PSDs with RAII teardown.
         */
        struct EnbUePhyRig
        {
            uint16_t systemPrbs{25};                                 ///< Carrier bandwidth (PRBs)
            Ptr<Node> enbNode;                                       ///< eNB node
            Ptr<Node> ueNode;                                        ///< UE node
            Ptr<MultiModelSpectrumChannel> dlCh;                     ///< Downlink spectrum channel
            Ptr<MultiModelSpectrumChannel> ulCh;                     ///< Uplink spectrum channel
            Ptr<EmtcSpectrumPhy> enbDlSpec;                          ///< eNB DL SpectrumPhy
            Ptr<EmtcSpectrumPhy> enbUlSpec;                          ///< eNB UL SpectrumPhy
            Ptr<EmtcSpectrumPhy> ueDlSpec;                           ///< UE DL SpectrumPhy
            Ptr<EmtcSpectrumPhy> ueUlSpec;                           ///< UE UL SpectrumPhy
            Ptr<EmtcEnbPhy> enbPhy;                                  ///< eNB PHY under test
            Ptr<EmtcUePhy> uePhy;                                    ///< UE PHY under test
            Callback<void, Ptr<SpectrumSignalParameters>> dlTraceCb; ///< DL TxSigParams callback
            Callback<void, Ptr<SpectrumSignalParameters>> ulTraceCb; ///< UL TxSigParams callback

            /**
             * @brief Construct an eNB-UE PHY pair for a given LTE carrier bandwidth.
             *
             * @param prbs LTE carrier bandwidth in PRBs.
             * @param enbTxDbm Rated eNB carrier TX power in dBm.
             * @param ueTxDbm Rated UE TX power in dBm.
             * @param lossDb Deterministic channel pathloss in dB.
             * @param dlTxOut Capture vector for DL TX PSD records.
             * @param ulTxOut Capture vector for UL TX PSD records.
             * @param dlCtrlOut Optional capture vector for UE DL control callbacks.
             */
            EnbUePhyRig(uint16_t prbs,
                        double enbTxDbm,
                        double ueTxDbm,
                        double lossDb,
                        std::vector<CapturedTxPsd>* dlTxOut,
                        std::vector<CapturedTxPsd>* ulTxOut,
                        std::vector<CapturedDlCtrl>* dlCtrlOut)
                : systemPrbs(prbs)
            {
                enbNode = CreateObject<Node>();
                ueNode = CreateObject<Node>();

                MobilityHelper mob;
                Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                pos->Add(Vector(0.0, 0.0, 25.0));
                pos->Add(Vector(100.0, 0.0, 1.5));
                mob.SetPositionAllocator(pos);
                mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                mob.Install(enbNode);
                mob.Install(ueNode);

                Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
                Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();

                auto makeCh = [enbMob, ueMob, lossDb]() {
                    auto ch = CreateObject<MultiModelSpectrumChannel>();
                    auto loss = CreateObject<MatrixPropagationLossModel>();
                    loss->SetDefaultLoss(lossDb);
                    loss->SetLoss(enbMob, ueMob, lossDb, true);
                    ch->AddPropagationLossModel(loss);
                    return ch;
                };
                dlCh = makeCh();
                ulCh = makeCh();

                dlTraceCb = MakeBoundCallback(&EmtcRsrpPerReAndEnbTxPowerBudgetTestCase::OnChannelTxSigParams,
                                              dlTxOut);
                ulTraceCb = MakeBoundCallback(&EmtcRsrpPerReAndEnbTxPowerBudgetTestCase::OnChannelTxSigParams,
                                              ulTxOut);
                dlCh->TraceConnectWithoutContext("TxSigParams", dlTraceCb);
                ulCh->TraceConnectWithoutContext("TxSigParams", ulTraceCb);

                auto makeSpec = [](Ptr<MobilityModel> m, Ptr<MultiModelSpectrumChannel> ch) {
                    auto spec = CreateObject<EmtcSpectrumPhy>();
                    auto ant = CreateObject<IsotropicAntennaModel>();
                    ant->SetAttribute("Gain", DoubleValue(0.0));
                    spec->SetMobility(m);
                    spec->SetChannel(ch);
                    spec->SetAntenna(ant);
                    return spec;
                };

                enbDlSpec = makeSpec(enbMob, dlCh);
                enbUlSpec = makeSpec(enbMob, ulCh);
                ueDlSpec = makeSpec(ueMob, dlCh);
                ueUlSpec = makeSpec(ueMob, ulCh);

                enbPhy = CreateObject<EmtcEnbPhy>();
                enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
                enbPhy->SetCellId(kCellId);
                enbPhy->SetTxPowerDbm(enbTxDbm);
                enbPhy->SetNoiseFigureDb(5.0);
                enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, systemPrbs);
                enbPhy->SetSibBroadcastInterval(Seconds(10.0));
                enbPhy->GetErrorModel()->AssignStreams(710);

                uePhy = CreateObject<EmtcUePhy>();
                uePhy->SetSpectrumPhys(ueDlSpec, ueUlSpec);
                uePhy->SetCellId(kCellId);
                uePhy->SetImsi(1);
                uePhy->SetRnti(kRnti);
                uePhy->SetUeCategory(EmtcUeCategory::CAT_M2);
                uePhy->SetDuplexMode(EmtcDuplexMode::FD_FDD);
                uePhy->SetTxPowerDbm(ueTxDbm);
                uePhy->SetNoiseFigureDb(7.0);
                uePhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, systemPrbs);
                uePhy->SetServingEnbMobility(enbMob);
                uePhy->GetErrorModel()->AssignStreams(720);
                if (dlCtrlOut)
                {
                    uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                        +[](std::vector<CapturedDlCtrl>* out,
                            Ptr<EmtcControlMessage> msg,
                            double rsrpDbm,
                            double sinrDb) {
                            if (out && msg)
                            {
                                out->push_back(CapturedDlCtrl{Simulator::Now(),
                                                              msg->GetMessageType(),
                                                              rsrpDbm,
                                                              sinrDb});
                            }
                        },
                        dlCtrlOut));
                }

                dlCh->AddRx(ueDlSpec);
                ulCh->AddRx(enbUlSpec);

                enbPhy->Initialize();
                uePhy->Initialize();
            }

            ~EnbUePhyRig()
            {
                if (dlCh && !dlTraceCb.IsNull())
                {
                    dlCh->TraceDisconnectWithoutContext("TxSigParams", dlTraceCb);
                }
                if (ulCh && !ulTraceCb.IsNull())
                {
                    ulCh->TraceDisconnectWithoutContext("TxSigParams", ulTraceCb);
                }
                for (auto* obj : {static_cast<Object*>(PeekPointer(uePhy)),
                                  static_cast<Object*>(PeekPointer(enbPhy)),
                                  static_cast<Object*>(PeekPointer(enbDlSpec)),
                                  static_cast<Object*>(PeekPointer(enbUlSpec)),
                                  static_cast<Object*>(PeekPointer(ueDlSpec)),
                                  static_cast<Object*>(PeekPointer(ueUlSpec)),
                                  static_cast<Object*>(PeekPointer(dlCh)),
                                  static_cast<Object*>(PeekPointer(ulCh))})
                {
                    if (obj)
                    {
                        obj->Dispose();
                    }
                }
                uePhy = nullptr;
                enbPhy = nullptr;
                enbDlSpec = nullptr;
                enbUlSpec = nullptr;
                ueDlSpec = nullptr;
                ueUlSpec = nullptr;
                dlCh = nullptr;
                ulCh = nullptr;
                enbNode = nullptr;
                ueNode = nullptr;
                Simulator::Destroy();
            }

            EnbUePhyRig(const EnbUePhyRig&) = delete;
            EnbUePhyRig& operator=(const EnbUePhyRig&) = delete;
        };

        // 2a. 5 MHz (25 PRB) carrier at 43 dBm: verify all eNB DL TX paths + combined RSRP
        //     invariance + UE UL Power Class 3 preservation (23 dBm across active PRBs).
        {
            constexpr uint16_t kPrbs25 = 25;
            std::vector<CapturedTxPsd> dlTxs;
            std::vector<CapturedTxPsd> ulTxs;
            std::vector<CapturedDlCtrl> dlCtrls;
            std::array<double, 7> rsrpSamples{};
            rsrpSamples.fill(-200.0);

            EnbUePhyRig rig(kPrbs25, kEnbTxDbm, kUeTxDbm, kLossDb, &dlTxs, &ulTxs, &dlCtrls);

            // DL 0 (t=0 ms): initial automatic BroadcastSystemInfo() -> 6 PRBs on NB 0.
            Simulator::Schedule(MilliSeconds(2), [&]() {
                rsrpSamples[0] = rig.uePhy->GetLastRsrpDbm();
            });

            // DL 1 (t=20..23 ms): SendMpdcchDci() R=4 hopping NB 1 -> NB 2 -> 6 PRBs each,
            // scheduling DL 2 (t=30 ms, 6 PRBs on NB 0).
            Simulator::Schedule(MilliSeconds(20) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant.rnti = kRnti;
                dci->grant.direction = EmtcDirection::DOWNLINK;
                dci->grant.ceMode = EmtcCeMode::CE_MODE_A;
                dci->grant.harqProcessId = 2;
                dci->grant.ndi = true;
                dci->grant.mcs = 0;
                dci->grant.tbsBytes = EmtcCommon::GetTbsBytes(0,
                                                              6,
                                                              EmtcUeCategory::CAT_M1,
                                                              EmtcCeMode::CE_MODE_A,
                                                              EmtcDirection::DOWNLINK);
                dci->grant.startNarrowband = 0;
                dci->grant.mpdcchStartNarrowband = 1;
                dci->grant.numNarrowbands = 1;
                dci->grant.numPrbs = 6;
                dci->grant.mpdcchRepetitions = 4;
                dci->grant.mpdcchStartAbsSf = 20;
                dci->grant.mpdcchEndAbsSf = 23;
                dci->grant.dataRepetitions = 1;
                dci->grant.dataStartAbsSf = 30;
                dci->grant.dataEndAbsSf = 30;
                dci->grant.freqHoppingEnabled = true;
                dci->grant.hopIntervalSubframes = 2;
                dci->grant.hopOffsetNbs = 1;
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(26), [&]() {
                rsrpSamples[1] = rig.uePhy->GetLastRsrpDbm();
            });

            auto scheduleDlPdsch = [&](uint64_t startSf,
                                       uint8_t numNbs,
                                       uint8_t numPrbs,
                                       uint8_t harqId,
                                       bool sendDci,
                                       std::size_t sampleIdx) {
                if (sendDci)
                {
                    Simulator::Schedule(MilliSeconds(startSf - 3) + MicroSeconds(100),
                                        [&, startSf, numNbs, numPrbs, harqId]() {
                        auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                        dci->grant.rnti = kRnti;
                        dci->grant.direction = EmtcDirection::DOWNLINK;
                        dci->grant.ceMode = EmtcCeMode::CE_MODE_A;
                        dci->grant.harqProcessId = harqId;
                        dci->grant.ndi = true;
                        dci->grant.mcs = 0;
                        dci->grant.tbsBytes = EmtcCommon::GetTbsBytes(
                            0,
                            numPrbs,
                            (numNbs > 1) ? EmtcUeCategory::CAT_M2 : EmtcUeCategory::CAT_M1,
                            EmtcCeMode::CE_MODE_A,
                            EmtcDirection::DOWNLINK);
                        dci->grant.startNarrowband = 0;
                        dci->grant.mpdcchStartNarrowband = 0;
                        dci->grant.numNarrowbands = numNbs;
                        dci->grant.numPrbs = numPrbs;
                        dci->grant.mpdcchRepetitions = 1;
                        dci->grant.mpdcchStartAbsSf = startSf - 3;
                        dci->grant.mpdcchEndAbsSf = startSf - 3;
                        dci->grant.dataRepetitions = 1;
                        dci->grant.dataStartAbsSf = startSf;
                        dci->grant.dataEndAbsSf = startSf;
                        rig.enbPhy->SendMpdcchDci(dci);
                    });
                }
                Simulator::Schedule(MilliSeconds(startSf) + MicroSeconds(100),
                                    [&, startSf, numNbs, numPrbs, harqId]() {
                    EmtcSchedulingGrant g;
                    g.rnti = kRnti;
                    g.direction = EmtcDirection::DOWNLINK;
                    g.ceMode = EmtcCeMode::CE_MODE_A;
                    g.harqProcessId = harqId;
                    g.ndi = true;
                    g.startNarrowband = 0;
                    g.numNarrowbands = numNbs;
                    g.numPrbs = numPrbs;
                    g.mcs = 0;
                    g.tbsBytes = EmtcCommon::GetTbsBytes(
                        0,
                        numPrbs,
                        (numNbs > 1) ? EmtcUeCategory::CAT_M2 : EmtcUeCategory::CAT_M1,
                        EmtcCeMode::CE_MODE_A,
                        EmtcDirection::DOWNLINK);
                    g.dataRepetitions = 1;
                    g.dataStartAbsSf = startSf;
                    g.dataEndAbsSf = startSf;
                    auto ta = Create<EmtcTaCommandMessage>();
                    ta->rnti = kRnti;
                    rig.enbPhy->SendDlData(g, nullptr, {ta});
                });
                Simulator::Schedule(MilliSeconds(startSf + 2), [&, sampleIdx]() {
                    rsrpSamples[sampleIdx] = rig.uePhy->GetLastRsrpDbm();
                });
            };

            // DL 2 (t=30 ms): Cat-M1 6-PRB DL_PDSCH (scheduled by DL 1 MPDCCH R=4).
            scheduleDlPdsch(30, 1, 6, 2, false, 2);
            // DL 3 (t=40 ms): Partial 1-PRB DL_PDSCH (with scheduling MPDCCH at t=37 ms).
            scheduleDlPdsch(40, 1, 1, 3, true, 3);
            // DL 4 (t=50 ms): Partial 3-PRB DL_PDSCH (with scheduling MPDCCH at t=47 ms).
            scheduleDlPdsch(50, 1, 3, 4, true, 4);
            // DL 5 (t=60 ms): Cat-M2 24-PRB (4-NB) DL_PDSCH (with scheduling MPDCCH at t=57 ms).
            scheduleDlPdsch(60, 4, 24, 5, true, 5);
            // DL 6 (t=70 ms): SendDlControl() -> 6-PRB standalone control (no MPDCCH DCI).
            Simulator::Schedule(MilliSeconds(70) + MicroSeconds(100), [&]() {
                auto ta = Create<EmtcTaCommandMessage>();
                ta->rnti = kRnti;
                rig.enbPhy->SendDlControl(kRnti, ta, 1);
            });
            Simulator::Schedule(MilliSeconds(72), [&]() {
                rsrpSamples[6] = rig.uePhy->GetLastRsrpDbm();
            });

            // UL 0..3 (t=80..110 ms): verify UE UL Power Class 3 (23 dBm total across activePrbs).
            Simulator::Schedule(MilliSeconds(80), [&]() {
                auto msg1 = Create<EmtcRachPreambleMessage>();
                msg1->imsi = 1;
                msg1->preambleId = 0;
                msg1->startAbsSf = 80;
                msg1->repetitions = 1;
                rig.uePhy->SendPrachPreamble(msg1, 0);
            });
            Simulator::Schedule(MilliSeconds(90), [&]() {
                EmtcSchedulingGrant g;
                g.rnti = kRnti;
                g.direction = EmtcDirection::UPLINK;
                g.ceMode = EmtcCeMode::CE_MODE_A;
                g.startNarrowband = 0;
                g.numNarrowbands = 1;
                g.numPrbs = 6;
                g.mcs = 0;
                g.tbsBytes = 19;
                g.dataRepetitions = 1;
                g.dataStartAbsSf = 90;
                g.dataEndAbsSf = 90;
                rig.uePhy->SendUlData(g, nullptr);
            });
            Simulator::Schedule(MilliSeconds(100), [&]() {
                EmtcSchedulingGrant g;
                g.rnti = kRnti;
                g.direction = EmtcDirection::UPLINK;
                g.ceMode = EmtcCeMode::CE_MODE_A;
                g.startNarrowband = 0;
                g.numNarrowbands = 4;
                g.numPrbs = 24;
                g.mcs = 0;
                g.tbsBytes = 81;
                g.dataRepetitions = 1;
                g.dataStartAbsSf = 100;
                g.dataEndAbsSf = 100;
                rig.uePhy->SendUlData(g, nullptr);
            });
            Simulator::Schedule(MilliSeconds(110), [&]() {
                auto bsr = Create<EmtcBsrMessage>();
                bsr->rnti = kRnti;
                bsr->bufferBytes = 100;
                rig.uePhy->SendUlControl(bsr, 110, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            // Expect 1 SIB + 4 MPDCCH reps + 1 PDSCH + 3*(1 MPDCCH + 1 PDSCH) + 1 DlControl = 13 DL TXs.
            NS_TEST_EXPECT_MSG_EQ(
                dlTxs.size(),
                13u,
                "2a: Expected 13 DL transmissions (1 SIB + 7 MPDCCH + 4 PDSCH + 1 ctrl)");

            const double expectedDlPsd =
                EmtcCommon::DbmToWatts(kEnbTxDbm) / (static_cast<double>(kPrbs25) * EMTC_PRB_BANDWIDTH_HZ);
            const std::array<uint16_t, 13> expectedDlPrbCounts =
                {6, 6, 6, 6, 6, 6, 6, 1, 6, 3, 6, 24, 6};

            if (dlTxs.size() == 13u)
            {
                for (std::size_t i = 0; i < 13u; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(dlTxs[i].activePrbs.size(),
                                          static_cast<std::size_t>(expectedDlPrbCounts[i]),
                                          "2a: Unexpected active PRB count at DL TX " << i);
                    const double expectedAllocDbm =
                        kEnbTxDbm +
                        10.0 * std::log10(static_cast<double>(expectedDlPrbCounts[i]) /
                                          static_cast<double>(kPrbs25));
                    AssertTxPsdAndPower(dlTxs[i],
                                        kPrbs25,
                                        expectedDlPsd,
                                        expectedAllocDbm,
                                        "2a DL TX #" + std::to_string(i));
                }
            }

            // Combined eNB->UE RSRP must be identical across all DL channels and PRB widths:
            // RSRP = 43.0 - 10*log10(25 * 12) - 115.0 = -96.7712 dBm.
            const double expectedRsrp25 =
                kEnbTxDbm -
                10.0 * std::log10(static_cast<double>(kPrbs25 * kSubcarriersPerPrb)) - kLossDb;
            for (std::size_t i = 0; i < rsrpSamples.size(); ++i)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(rsrpSamples[i],
                                          expectedRsrp25,
                                          1e-3,
                                          "2a: Combined eNB->UE RSRP must be allocation-invariant at stage "
                                              << i);
            }
            NS_TEST_EXPECT_MSG_EQ(
                dlCtrls.size(),
                11u,
                "2a: Expected 11 DL control callbacks (SIB1+SIB31 + 4 MPDCCH + 4 PDSCH + 1 ctrl)");
            for (std::size_t i = 0; i < dlCtrls.size(); ++i)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(dlCtrls[i].rsrpDbm,
                                          expectedRsrp25,
                                          1e-3,
                                          "2a: DlCtrlRxCallback RSRP mismatch at event " << i);
            }

            // UE UL Power Class 3 (23 dBm) must remain concentrated over each UE's active PRBs.
            NS_TEST_EXPECT_MSG_EQ(ulTxs.size(),
                                  4u,
                                  "2c: Expected 4 UL transmissions (PRACH 6, PUSCH 6, PUSCH 24, PUCCH 1)");
            const std::array<uint16_t, 4> expectedUlPrbCounts = {6, 6, 24, 1};
            if (ulTxs.size() == 4u)
            {
                for (std::size_t i = 0; i < 4u; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(ulTxs[i].activePrbs.size(),
                                          static_cast<std::size_t>(expectedUlPrbCounts[i]),
                                          "2c: Unexpected UL active PRB count at TX " << i);
                    const double expectedUlPsd =
                        EmtcCommon::DbmToWatts(kUeTxDbm) /
                        (static_cast<double>(expectedUlPrbCounts[i]) * EMTC_PRB_BANDWIDTH_HZ);
                    AssertTxPsdAndPower(ulTxs[i],
                                        kPrbs25,
                                        expectedUlPsd,
                                        kUeTxDbm,
                                        "2c UL TX #" + std::to_string(i));
                }
            }
        }

        // 2b. Verify carrier TX power budget and RSRP across all standard LTE bandwidths.
        const std::array<uint16_t, 6> allLtePrbs = {6, 15, 25, 50, 75, 100};
        for (uint16_t sysPrbs : allLtePrbs)
        {
            std::vector<CapturedTxPsd> dlTxs;
            std::vector<CapturedTxPsd> ulTxs;
            std::array<double, 3> rsrpBw{};
            rsrpBw.fill(-200.0);

            EnbUePhyRig rig(sysPrbs, kEnbTxDbm, kUeTxDbm, kLossDb, &dlTxs, &ulTxs, nullptr);

            // t=0 ms: initial automatic BroadcastSystemInfo() -> 6 PRBs on NB 0.
            Simulator::Schedule(MilliSeconds(2), [&]() { rsrpBw[0] = rig.uePhy->GetLastRsrpDbm(); });

            Simulator::Schedule(MilliSeconds(15) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g;
                g.rnti = kRnti;
                g.direction = EmtcDirection::DOWNLINK;
                g.startNarrowband = 0;
                g.numNarrowbands = 1;
                g.numPrbs = 6;
                g.mcs = 0;
                g.tbsBytes = 19;
                g.dataRepetitions = 1;
                g.dataStartAbsSf = 15;
                g.dataEndAbsSf = 15;
                rig.enbPhy->SendDlData(g, nullptr);
            });
            Simulator::Schedule(MilliSeconds(17), [&]() { rsrpBw[1] = rig.uePhy->GetLastRsrpDbm(); });

            Simulator::Schedule(MilliSeconds(25) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g;
                g.rnti = kRnti;
                g.direction = EmtcDirection::DOWNLINK;
                g.startNarrowband = 0;
                g.numNarrowbands = 1;
                g.numPrbs = 1;
                g.mcs = 0;
                g.tbsBytes = 2;
                g.dataRepetitions = 1;
                g.dataStartAbsSf = 25;
                g.dataEndAbsSf = 25;
                rig.enbPhy->SendDlData(g, nullptr);
            });
            Simulator::Schedule(MilliSeconds(27), [&]() { rsrpBw[2] = rig.uePhy->GetLastRsrpDbm(); });

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();

            const double expectedPsd =
                EmtcCommon::DbmToWatts(kEnbTxDbm) /
                (static_cast<double>(sysPrbs) * EMTC_PRB_BANDWIDTH_HZ);
            const double expectedRsrp =
                kEnbTxDbm -
                10.0 * std::log10(static_cast<double>(sysPrbs * kSubcarriersPerPrb)) - kLossDb;

            NS_TEST_EXPECT_MSG_EQ(dlTxs.size(),
                                  3u,
                                  "2b: Expected 3 DL TXs for sysPrbs=" << sysPrbs);
            if (dlTxs.size() == 3u)
            {
                const std::array<uint16_t, 3> prbCounts = {6, 6, 1};
                for (std::size_t i = 0; i < 3u; ++i)
                {
                    const double expDbm =
                        kEnbTxDbm + 10.0 * std::log10(static_cast<double>(prbCounts[i]) /
                                                      static_cast<double>(sysPrbs));
                    AssertTxPsdAndPower(dlTxs[i],
                                        sysPrbs,
                                        expectedPsd,
                                        expDbm,
                                        "2b sysPrbs=" + std::to_string(sysPrbs) + " tx#" +
                                            std::to_string(i));
                }
                // All narrowbands scheduled simultaneously must stay within rated carrier power.
                const uint8_t numNbs = EmtcCommon::GetNumNarrowbands(sysPrbs);
                const double allNbAggregateW =
                    static_cast<double>(numNbs) * dlTxs[1].totalTxWatts;
                NS_TEST_EXPECT_MSG_LT_OR_EQ(allNbAggregateW,
                                            EmtcCommon::DbmToWatts(kEnbTxDbm) * (1.0 + 1e-6),
                                            "2b: All-NB aggregate TX power exceeds rated 43 dBm for sysPrbs="
                                                << sysPrbs);
            }

            for (std::size_t i = 0; i < 3u; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(rsrpBw[i],
                                          expectedRsrp,
                                          1e-3,
                                          "2b: Per-RE RSRP mismatch for sysPrbs="
                                              << sysPrbs << " stage " << i);
            }
        }
    }

    /**
     * @brief Verify 3GPP TS 36.104 aggregate eNB TX power budget when all 4 narrowbands of a
     *        5 MHz (25-PRB) carrier are scheduled simultaneously, both directly at PHY and
     *        end-to-end through EmtcEnbMac + EmtcRrScheduler + EmtcEnbPhy.
     */
    void VerifySimultaneousMultiNbAggregateTxPowerBudget()
    {
        constexpr uint16_t kSystemPrbs = 25;
        constexpr double kEnbTxDbm = 43.0;
        constexpr double kLossDb = 115.0;
        const double ratedCarrierW = EmtcCommon::DbmToWatts(kEnbTxDbm);
        const double expected4NbDbm =
            kEnbTxDbm + 10.0 * std::log10(24.0 / static_cast<double>(kSystemPrbs));

        // 3a. Direct PHY: 4 concurrent 6-PRB DL transmissions across NB 0..3 in the same subframe.
        {
            std::vector<CapturedTxPsd> dlTxs;

            /**
             * @brief Standalone eNB PHY rig for direct 4-narrowband simultaneous TX verification.
             */
            struct Direct4NbRig
            {
                Ptr<Node> enbNode;                                       ///< eNB node
                Ptr<MultiModelSpectrumChannel> dlCh;                     ///< DL spectrum channel
                Ptr<MultiModelSpectrumChannel> ulCh;                     ///< UL spectrum channel
                Ptr<EmtcSpectrumPhy> enbDlSpec;                          ///< eNB DL SpectrumPhy
                Ptr<EmtcSpectrumPhy> enbUlSpec;                          ///< eNB UL SpectrumPhy
                Ptr<EmtcEnbPhy> enbPhy;                                  ///< eNB PHY under test
                Callback<void, Ptr<SpectrumSignalParameters>> dlTraceCb; ///< DL TxSigParams hook

                /**
                 * @brief Construct the standalone eNB PHY rig.
                 *
                 * @param dlOut Capture vector for DL TX PSD records.
                 */
                Direct4NbRig(std::vector<CapturedTxPsd>* dlOut)
                {
                    enbNode = CreateObject<Node>();
                    MobilityHelper mob;
                    Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                    pos->Add(Vector(0.0, 0.0, 25.0));
                    mob.SetPositionAllocator(pos);
                    mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                    mob.Install(enbNode);

                    Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
                    dlCh = CreateObject<MultiModelSpectrumChannel>();
                    ulCh = CreateObject<MultiModelSpectrumChannel>();
                    dlTraceCb =
                        MakeBoundCallback(&EmtcRsrpPerReAndEnbTxPowerBudgetTestCase::OnChannelTxSigParams,
                                          dlOut);
                    dlCh->TraceConnectWithoutContext("TxSigParams", dlTraceCb);

                    auto makeSpec = [enbMob](Ptr<MultiModelSpectrumChannel> ch) {
                        auto spec = CreateObject<EmtcSpectrumPhy>();
                        auto ant = CreateObject<IsotropicAntennaModel>();
                        ant->SetAttribute("Gain", DoubleValue(0.0));
                        spec->SetMobility(enbMob);
                        spec->SetChannel(ch);
                        spec->SetAntenna(ant);
                        return spec;
                    };
                    enbDlSpec = makeSpec(dlCh);
                    enbUlSpec = makeSpec(ulCh);

                    enbPhy = CreateObject<EmtcEnbPhy>();
                    enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
                    enbPhy->SetCellId(kCellId);
                    enbPhy->SetTxPowerDbm(kEnbTxDbm);
                    enbPhy->SetNoiseFigureDb(5.0);
                    enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
                    enbPhy->SetSibBroadcastInterval(Seconds(10.0));
                    enbPhy->Initialize();
                }

                ~Direct4NbRig()
                {
                    if (dlCh && !dlTraceCb.IsNull())
                    {
                        dlCh->TraceDisconnectWithoutContext("TxSigParams", dlTraceCb);
                    }
                    for (auto* obj : {static_cast<Object*>(PeekPointer(enbPhy)),
                                      static_cast<Object*>(PeekPointer(enbDlSpec)),
                                      static_cast<Object*>(PeekPointer(enbUlSpec)),
                                      static_cast<Object*>(PeekPointer(dlCh)),
                                      static_cast<Object*>(PeekPointer(ulCh))})
                    {
                        if (obj)
                        {
                            obj->Dispose();
                        }
                    }
                    enbPhy = nullptr;
                    enbDlSpec = nullptr;
                    enbUlSpec = nullptr;
                    dlCh = nullptr;
                    ulCh = nullptr;
                    enbNode = nullptr;
                    Simulator::Destroy();
                }

                Direct4NbRig(const Direct4NbRig&) = delete;
                Direct4NbRig& operator=(const Direct4NbRig&) = delete;
            };

            Direct4NbRig rig(&dlTxs);

            // Subframe 10: 2 DL_MPDCCH (NB 0, 1) + 2 DL_PDSCH (NB 2, 3) simultaneously.
            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(100), [&]() {
                for (uint8_t nb = 0; nb < 2; ++nb)
                {
                    auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                    dci->grant.rnti = static_cast<uint16_t>(nb + 1);
                    dci->grant.startNarrowband = nb;
                    dci->grant.mpdcchStartNarrowband = nb;
                    dci->grant.mpdcchRepetitions = 1;
                    dci->grant.mpdcchStartAbsSf = 10;
                    dci->grant.mpdcchEndAbsSf = 10;
                    rig.enbPhy->SendMpdcchDci(dci);
                }
                for (uint8_t nb = 2; nb < 4; ++nb)
                {
                    EmtcSchedulingGrant g;
                    g.rnti = static_cast<uint16_t>(nb + 1);
                    g.direction = EmtcDirection::DOWNLINK;
                    g.startNarrowband = nb;
                    g.numNarrowbands = 1;
                    g.numPrbs = 6;
                    g.mcs = 0;
                    g.tbsBytes = 19;
                    g.dataRepetitions = 1;
                    g.dataStartAbsSf = 10;
                    g.dataEndAbsSf = 10;
                    rig.enbPhy->SendDlData(g, nullptr);
                }
            });

            // Subframe 20: 4 DL_PDSCH (NB 0..3) simultaneously.
            Simulator::Schedule(MilliSeconds(20) + MicroSeconds(100), [&]() {
                for (uint8_t nb = 0; nb < 4; ++nb)
                {
                    EmtcSchedulingGrant g;
                    g.rnti = static_cast<uint16_t>(nb + 1);
                    g.direction = EmtcDirection::DOWNLINK;
                    g.startNarrowband = nb;
                    g.numNarrowbands = 1;
                    g.numPrbs = 6;
                    g.mcs = 0;
                    g.tbsBytes = 19;
                    g.dataRepetitions = 1;
                    g.dataStartAbsSf = 20;
                    g.dataEndAbsSf = 20;
                    rig.enbPhy->SendDlData(g, nullptr);
                }
            });

            Simulator::Stop(MilliSeconds(25));
            Simulator::Run();

            for (int64_t sf : {int64_t{10}, int64_t{20}})
            {
                double sumWatts = 0.0;
                uint32_t count = 0;
                std::set<uint16_t> uniquePrbs;
                for (const auto& tx : dlTxs)
                {
                    if (tx.txTime.GetMilliSeconds() == sf)
                    {
                        sumWatts += tx.totalTxWatts;
                        ++count;
                        for (uint16_t p : tx.activePrbs)
                        {
                            uniquePrbs.insert(p);
                        }
                    }
                }
                NS_TEST_EXPECT_MSG_EQ(count,
                                      4u,
                                      "3a: Expected 4 concurrent narrowband TXs at sf=" << sf);
                NS_TEST_EXPECT_MSG_EQ(uniquePrbs.size(),
                                      24u,
                                      "3a: 4 concurrent NBs must occupy 24 disjoint PRBs at sf="
                                          << sf);
                NS_TEST_EXPECT_MSG_LT_OR_EQ(sumWatts,
                                            ratedCarrierW * (1.0 + 1e-6),
                                            "3a: 4-NB aggregate TX power must not exceed rated 43 dBm at sf="
                                                << sf);
                NS_TEST_EXPECT_MSG_EQ_TOL(EmtcCommon::WattsToDbm(sumWatts),
                                          expected4NbDbm,
                                          1e-3,
                                          "3a: 4-NB aggregate TX power must equal 43 + 10*log10(24/25) dBm at sf="
                                              << sf);
            }
        }

        // 3b. End-to-end 4-UE MAC + EmtcRrScheduler + PHY simultaneous 4-NB DL scheduling.
        {
            std::vector<CapturedTxPsd> dlTxs;
            std::array<std::vector<uint32_t>, 4> ueDlRxSizes;

            /**
             * @brief End-to-end 4-UE MAC+Scheduler+PHY rig for 4-narrowband simultaneous DL TX.
             */
            struct FourUeSchedRig
            {
                Ptr<Node> enbNode;                                       ///< eNB node
                std::array<Ptr<Node>, 4> ueNodes;                        ///< 4 UE nodes
                Ptr<MultiModelSpectrumChannel> dlCh;                     ///< DL spectrum channel
                Ptr<MultiModelSpectrumChannel> ulCh;                     ///< UL spectrum channel
                Ptr<EmtcSpectrumPhy> enbDlSpec;                          ///< eNB DL SpectrumPhy
                Ptr<EmtcSpectrumPhy> enbUlSpec;                          ///< eNB UL SpectrumPhy
                Ptr<EmtcEnbPhy> enbPhy;                                  ///< eNB PHY
                Ptr<EmtcEnbMac> enbMac;                                  ///< eNB MAC + scheduler
                std::array<Ptr<EmtcSpectrumPhy>, 4> ueDlSpecs;           ///< UE DL SpectrumPhys
                std::array<Ptr<EmtcSpectrumPhy>, 4> ueUlSpecs;           ///< UE UL SpectrumPhys
                std::array<Ptr<EmtcUePhy>, 4> uePhys;                    ///< UE PHYs
                std::array<Ptr<EmtcUeMac>, 4> ueMacs;                    ///< UE MACs
                std::array<Ptr<EmtcHarqEntity>, 4> ueDlHarqs;            ///< UE DL HARQ entities
                std::array<Ptr<EmtcRlc>, 4> enbDlRlcs;                   ///< eNB DL RLCs
                std::array<Ptr<EmtcRlc>, 4> enbUlRlcs;                   ///< eNB UL RLCs
                std::array<Ptr<EmtcRlc>, 4> ueDlRlcs;                    ///< UE DL RLCs
                std::array<Ptr<EmtcRlc>, 4> ueUlRlcs;                    ///< UE UL RLCs
                Callback<void, Ptr<SpectrumSignalParameters>> dlTraceCb; ///< DL TxSigParams hook

                /**
                 * @brief Construct and wire the 4-UE MAC+PHY stack.
                 *
                 * @param dlOut Capture vector for DL TX PSD records.
                 * @param rxSizesOut Per-UE received DL SDU sizes.
                 */
                FourUeSchedRig(std::vector<CapturedTxPsd>* dlOut,
                               std::array<std::vector<uint32_t>, 4>* rxSizesOut)
                {
                    enbNode = CreateObject<Node>();
                    NodeContainer allNodes;
                    allNodes.Add(enbNode);
                    for (std::size_t i = 0; i < 4; ++i)
                    {
                        ueNodes[i] = CreateObject<Node>();
                        allNodes.Add(ueNodes[i]);
                    }

                    MobilityHelper mob;
                    Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                    pos->Add(Vector(0.0, 0.0, 25.0));
                    for (std::size_t i = 0; i < 4; ++i)
                    {
                        pos->Add(Vector(100.0 + 10.0 * static_cast<double>(i), 0.0, 1.5));
                    }
                    mob.SetPositionAllocator(pos);
                    mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                    mob.Install(allNodes);

                    Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();

                    dlCh = CreateObject<MultiModelSpectrumChannel>();
                    ulCh = CreateObject<MultiModelSpectrumChannel>();
                    auto dlLoss = CreateObject<MatrixPropagationLossModel>();
                    auto ulLoss = CreateObject<MatrixPropagationLossModel>();
                    dlLoss->SetDefaultLoss(kLossDb);
                    ulLoss->SetDefaultLoss(kLossDb);
                    for (std::size_t i = 0; i < 4; ++i)
                    {
                        Ptr<MobilityModel> ueMob = ueNodes[i]->GetObject<MobilityModel>();
                        dlLoss->SetLoss(enbMob, ueMob, kLossDb, true);
                        ulLoss->SetLoss(enbMob, ueMob, kLossDb, true);
                    }
                    dlCh->AddPropagationLossModel(dlLoss);
                    ulCh->AddPropagationLossModel(ulLoss);

                    dlTraceCb =
                        MakeBoundCallback(&EmtcRsrpPerReAndEnbTxPowerBudgetTestCase::OnChannelTxSigParams,
                                          dlOut);
                    dlCh->TraceConnectWithoutContext("TxSigParams", dlTraceCb);

                    auto makeSpec = [](Ptr<MobilityModel> m, Ptr<MultiModelSpectrumChannel> ch) {
                        auto spec = CreateObject<EmtcSpectrumPhy>();
                        auto ant = CreateObject<IsotropicAntennaModel>();
                        ant->SetAttribute("Gain", DoubleValue(0.0));
                        spec->SetMobility(m);
                        spec->SetChannel(ch);
                        spec->SetAntenna(ant);
                        return spec;
                    };

                    enbDlSpec = makeSpec(enbMob, dlCh);
                    enbUlSpec = makeSpec(enbMob, ulCh);

                    enbPhy = CreateObject<EmtcEnbPhy>();
                    enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
                    enbPhy->SetCellId(kCellId);
                    enbPhy->SetTxPowerDbm(kEnbTxDbm);
                    enbPhy->SetNoiseFigureDb(5.0);
                    enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
                    enbPhy->SetSibBroadcastInterval(Seconds(10.0));
                    enbPhy->GetErrorModel()->AssignStreams(730);

                    enbMac = CreateObject<EmtcEnbMac>();
                    enbMac->SetScheduler(CreateObject<EmtcRrScheduler>());
                    enbMac->SetPhy(enbPhy);

                    ulCh->AddRx(enbUlSpec);

                    for (std::size_t i = 0; i < 4; ++i)
                    {
                        const uint16_t rnti = static_cast<uint16_t>(i + 1);
                        const uint64_t imsi = 2000 + i;
                        Ptr<MobilityModel> ueMob = ueNodes[i]->GetObject<MobilityModel>();

                        ueDlSpecs[i] = makeSpec(ueMob, dlCh);
                        ueUlSpecs[i] = makeSpec(ueMob, ulCh);

                        enbDlRlcs[i] = CreateObject<EmtcRlc>();
                        enbUlRlcs[i] = CreateObject<EmtcRlc>();
                        ueDlRlcs[i] = CreateObject<EmtcRlc>();
                        ueUlRlcs[i] = CreateObject<EmtcRlc>();

                        enbMac->RegisterUe(rnti,
                                           imsi,
                                           EmtcUeCategory::CAT_M1,
                                           EmtcDuplexMode::FD_FDD,
                                           EmtcCeMode::CE_MODE_A,
                                           EmtcCeLevel::CE_LEVEL_0,
                                           enbDlRlcs[i],
                                           enbUlRlcs[i]);
                        enbMac->SetUeLinkAdaptationOverride(rnti, 5, 1);

                        uePhys[i] = CreateObject<EmtcUePhy>();
                        uePhys[i]->SetSpectrumPhys(ueDlSpecs[i], ueUlSpecs[i]);
                        uePhys[i]->SetCellId(kCellId);
                        uePhys[i]->SetImsi(imsi);
                        uePhys[i]->SetRnti(rnti);
                        uePhys[i]->SetUeCategory(EmtcUeCategory::CAT_M1);
                        uePhys[i]->SetDuplexMode(EmtcDuplexMode::FD_FDD);
                        uePhys[i]->SetTxPowerDbm(23.0);
                        uePhys[i]->SetNoiseFigureDb(7.0);
                        uePhys[i]->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
                        uePhys[i]->SetServingEnbMobility(enbMob);
                        uePhys[i]->GetErrorModel()->AssignStreams(740 + static_cast<int64_t>(i));

                        ueDlHarqs[i] = CreateObject<EmtcHarqEntity>();
                        ueDlHarqs[i]->Configure(8, 3, true);

                        ueMacs[i] = CreateObject<EmtcUeMac>();
                        ueMacs[i]->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));
                        ueMacs[i]->SetPhy(uePhys[i]);
                        ueMacs[i]->SetRlcs(ueDlRlcs[i], ueUlRlcs[i]);
                        ueMacs[i]->SetDlHarqEntity(ueDlHarqs[i]);
                        ueMacs[i]->SetImsi(imsi);
                        ueMacs[i]->AssignStreams(750 + static_cast<int64_t>(i));
                        ueMacs[i]->SetConnected(rnti, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

                        ueDlRlcs[i]->SetRxSduCallback(MakeBoundCallback(
                            +[](std::vector<uint32_t>* out, Ptr<Packet> p) {
                                if (out && p)
                                {
                                    out->push_back(p->GetSize());
                                }
                            },
                            &(*rxSizesOut)[i]));

                        dlCh->AddRx(ueDlSpecs[i]);
                    }

                    enbPhy->Initialize();
                    for (std::size_t i = 0; i < 4; ++i)
                    {
                        uePhys[i]->Initialize();
                    }
                }

                ~FourUeSchedRig()
                {
                    if (dlCh && !dlTraceCb.IsNull())
                    {
                        dlCh->TraceDisconnectWithoutContext("TxSigParams", dlTraceCb);
                    }
                    for (std::size_t i = 0; i < 4; ++i)
                    {
                        if (ueDlRlcs[i])
                        {
                            ueDlRlcs[i]->SetRxSduCallback(MakeNullCallback<void, Ptr<Packet>>());
                        }
                    }
                    for (std::size_t i = 0; i < 4; ++i)
                    {
                        for (auto* obj : {static_cast<Object*>(PeekPointer(ueMacs[i])),
                                          static_cast<Object*>(PeekPointer(uePhys[i])),
                                          static_cast<Object*>(PeekPointer(ueDlHarqs[i])),
                                          static_cast<Object*>(PeekPointer(enbDlRlcs[i])),
                                          static_cast<Object*>(PeekPointer(enbUlRlcs[i])),
                                          static_cast<Object*>(PeekPointer(ueDlRlcs[i])),
                                          static_cast<Object*>(PeekPointer(ueUlRlcs[i])),
                                          static_cast<Object*>(PeekPointer(ueDlSpecs[i])),
                                          static_cast<Object*>(PeekPointer(ueUlSpecs[i]))})
                        {
                            if (obj)
                            {
                                obj->Dispose();
                            }
                        }
                        ueMacs[i] = nullptr;
                        uePhys[i] = nullptr;
                        ueDlHarqs[i] = nullptr;
                        enbDlRlcs[i] = nullptr;
                        enbUlRlcs[i] = nullptr;
                        ueDlRlcs[i] = nullptr;
                        ueUlRlcs[i] = nullptr;
                        ueDlSpecs[i] = nullptr;
                        ueUlSpecs[i] = nullptr;
                        ueNodes[i] = nullptr;
                    }
                    for (auto* obj : {static_cast<Object*>(PeekPointer(enbMac)),
                                      static_cast<Object*>(PeekPointer(enbPhy)),
                                      static_cast<Object*>(PeekPointer(enbDlSpec)),
                                      static_cast<Object*>(PeekPointer(enbUlSpec)),
                                      static_cast<Object*>(PeekPointer(dlCh)),
                                      static_cast<Object*>(PeekPointer(ulCh))})
                    {
                        if (obj)
                        {
                            obj->Dispose();
                        }
                    }
                    enbMac = nullptr;
                    enbPhy = nullptr;
                    enbDlSpec = nullptr;
                    enbUlSpec = nullptr;
                    dlCh = nullptr;
                    ulCh = nullptr;
                    enbNode = nullptr;
                    Simulator::Destroy();
                }

                FourUeSchedRig(const FourUeSchedRig&) = delete;
                FourUeSchedRig& operator=(const FourUeSchedRig&) = delete;
            };

            FourUeSchedRig rig(&dlTxs, &ueDlRxSizes);

            // Enqueue 40 B DL SDU for all 4 UEs at t=5.5 ms so sf=6 schedules all 4 NBs at once.
            Simulator::Schedule(MilliSeconds(5) + MicroSeconds(500), [&]() {
                for (std::size_t i = 0; i < 4; ++i)
                {
                    rig.enbDlRlcs[i]->EnqueueSdu(Create<Packet>(40));
                }
            });

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();

            std::map<int64_t, double> sfPowerWatts;
            std::map<int64_t, std::set<uint8_t>> sfNbs;
            for (const auto& tx : dlTxs)
            {
                const int64_t sf = tx.txTime.GetMilliSeconds();
                sfPowerWatts[sf] += tx.totalTxWatts;
                sfNbs[sf].insert(tx.narrowbandIndex);
            }

            uint32_t peakConcurrentNbs = 0;
            double peak4NbDbm = -200.0;
            for (const auto& kv : sfPowerWatts)
            {
                const int64_t sf = kv.first;
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    kv.second,
                    ratedCarrierW * (1.0 + 1e-6),
                    "3b: Subframe " << sf
                                    << " aggregate eNB DL TX power must not exceed rated 43 dBm");
                const uint32_t nNbs = static_cast<uint32_t>(sfNbs[sf].size());
                if (nNbs > peakConcurrentNbs)
                {
                    peakConcurrentNbs = nNbs;
                    peak4NbDbm = EmtcCommon::WattsToDbm(kv.second);
                }
            }

            NS_TEST_EXPECT_MSG_EQ(peakConcurrentNbs,
                                  4u,
                                  "3b: Scheduler must schedule all 4 narrowbands concurrently");
            NS_TEST_EXPECT_MSG_EQ_TOL(peak4NbDbm,
                                      expected4NbDbm,
                                      1e-3,
                                      "3b: 4-NB scheduled subframe TX power must equal 43 + 10*log10(24/25) dBm");
            for (std::size_t i = 0; i < 4; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(ueDlRxSizes[i].size(),
                                      1u,
                                      "3b: UE " << (i + 1) << " must receive 1 DL SDU");
                if (ueDlRxSizes[i].size() == 1u)
                {
                    NS_TEST_EXPECT_MSG_EQ(ueDlRxSizes[i][0],
                                          40u,
                                          "3b: UE " << (i + 1) << " DL SDU size must be 40 bytes");
                }
            }
        }
    }

    /**
     * @brief Verify RSRP-driven CE0..CE3 RACH level selection (including CE0/CE1 threshold boundary
     *        and post-Cat-M2 24-PRB PDSCH invariance) plus Msg3 and periodic CQI RSRP reporting.
     */
    void VerifyCeLevelSelectionAndCqiMsg3RsrpReporting()
    {
        constexpr uint16_t kSystemPrbs = 25;
        constexpr double kEnbTxDbm = 43.0;
        // Per-RE TX power (EPRE) = 43.0 - 10*log10(25 * 12) = +18.2287875 dBm.
        const double enbEpreDbm =
            kEnbTxDbm - 10.0 * std::log10(static_cast<double>(kSystemPrbs * kSubcarriersPerPrb));

        /**
         * @brief Per-UE RSRP and CE-level RACH expectation entry.
         */
        struct UeCeExpectation
        {
            uint64_t imsi;                 ///< UE IMSI
            EmtcUeCategory cat;            ///< UE category (Cat-M1 or Cat-M2)
            double targetRsrpDbm;          ///< Expected per-RE RSRP (dBm)
            EmtcCeLevel expectedCeLevel;   ///< Expected RACH CE level (CE0..CE3)
            EmtcCeMode expectedCeMode;     ///< Expected CE mode (A or B)
            uint16_t expectedPreambleReps; ///< Expected PRACH preamble repetitions
            uint8_t firstPreambleId;       ///< Lower bound of CE level preamble pool
            uint8_t numPreambles;          ///< Size of CE level preamble pool
            uint64_t rachStartMs;          ///< Scheduled RACH trigger time (ms)
        };

        // Default SIB1-BR RACH CE thresholds: CE0 >= -110, CE1 >= -120, CE2 >= -130, CE3 < -130.
        const std::array<UeCeExpectation, 7> ueSpecs = {{
            {3001, EmtcUeCategory::CAT_M1, -105.0, EmtcCeLevel::CE_LEVEL_0, EmtcCeMode::CE_MODE_A, 1, 0, 16, 10},
            {3002, EmtcUeCategory::CAT_M2, -115.0, EmtcCeLevel::CE_LEVEL_1, EmtcCeMode::CE_MODE_A, 4, 16, 16, 70},
            {3003, EmtcUeCategory::CAT_M1, -109.5, EmtcCeLevel::CE_LEVEL_0, EmtcCeMode::CE_MODE_A, 1, 0, 16, 110},
            {3004, EmtcUeCategory::CAT_M1, -110.5, EmtcCeLevel::CE_LEVEL_1, EmtcCeMode::CE_MODE_A, 4, 16, 16, 135},
            {3005, EmtcUeCategory::CAT_M1, -115.0, EmtcCeLevel::CE_LEVEL_1, EmtcCeMode::CE_MODE_A, 4, 16, 16, 170},
            {3006, EmtcUeCategory::CAT_M1, -125.0, EmtcCeLevel::CE_LEVEL_2, EmtcCeMode::CE_MODE_B, 16, 32, 16, 210},
            {3007, EmtcUeCategory::CAT_M1, -135.0, EmtcCeLevel::CE_LEVEL_3, EmtcCeMode::CE_MODE_B, 64, 48, 16, 290},
        }};

        std::vector<CapturedTxPsd> ulTxs;
        std::array<double, 7> measuredRsrpBeforeRach{};
        measuredRsrpBeforeRach.fill(-200.0);
        std::array<EmtcCeLevel, 7> selectedCeLevels{};
        std::array<EmtcCeMode, 7> selectedCeModes{};

        /**
         * @brief Multi-UE RACH CE-level selection and RSRP reporting rig with RAII teardown.
         */
        struct CeRachRig
        {
            Ptr<Node> enbNode;                                       ///< eNB node
            std::array<Ptr<Node>, 7> ueNodes;                        ///< 7 UE nodes
            Ptr<MultiModelSpectrumChannel> dlCh;                     ///< DL spectrum channel
            Ptr<MultiModelSpectrumChannel> ulCh;                     ///< UL spectrum channel
            Ptr<EmtcSpectrumPhy> enbDlSpec;                          ///< eNB DL SpectrumPhy
            Ptr<EmtcSpectrumPhy> enbUlSpec;                          ///< eNB UL SpectrumPhy
            Ptr<EmtcEnbPhy> enbPhy;                                  ///< eNB PHY
            Ptr<EmtcEnbMac> enbMac;                                  ///< eNB MAC
            std::array<Ptr<EmtcSpectrumPhy>, 7> ueDlSpecs;           ///< UE DL SpectrumPhys
            std::array<Ptr<EmtcSpectrumPhy>, 7> ueUlSpecs;           ///< UE UL SpectrumPhys
            std::array<Ptr<EmtcUePhy>, 7> uePhys;                    ///< UE PHYs
            std::array<Ptr<EmtcUeMac>, 7> ueMacs;                    ///< UE MACs
            std::array<Ptr<EmtcHarqEntity>, 7> ueDlHarqs;            ///< UE DL HARQ entities
            std::array<Ptr<EmtcRlc>, 7> ueDlRlcs;                    ///< UE DL RLCs
            std::array<Ptr<EmtcRlc>, 7> ueUlRlcs;                    ///< UE UL RLCs
            Callback<void, Ptr<SpectrumSignalParameters>> ulTraceCb; ///< UL TxSigParams hook

            /**
             * @brief Construct and wire the 7-UE RACH CE-level test topology.
             *
             * @param specs Per-UE RSRP and CE-level expectations.
             * @param epreDbm eNB per-RE transmit power (dBm).
             * @param ulOut Capture vector for UL TX records.
             */
            CeRachRig(const std::array<UeCeExpectation, 7>& specs,
                      double epreDbm,
                      std::vector<CapturedTxPsd>* ulOut)
            {
                enbNode = CreateObject<Node>();
                NodeContainer allNodes;
                allNodes.Add(enbNode);
                for (std::size_t i = 0; i < 7; ++i)
                {
                    ueNodes[i] = CreateObject<Node>();
                    allNodes.Add(ueNodes[i]);
                }

                MobilityHelper mob;
                Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                pos->Add(Vector(0.0, 0.0, 25.0));
                for (std::size_t i = 0; i < 7; ++i)
                {
                    pos->Add(Vector(200.0 + 10.0 * static_cast<double>(i), 0.0, 1.5));
                }
                mob.SetPositionAllocator(pos);
                mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                mob.Install(allNodes);

                Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();

                dlCh = CreateObject<MultiModelSpectrumChannel>();
                ulCh = CreateObject<MultiModelSpectrumChannel>();
                auto dlLoss = CreateObject<MatrixPropagationLossModel>();
                auto ulLoss = CreateObject<MatrixPropagationLossModel>();
                dlLoss->SetDefaultLoss(130.0);
                ulLoss->SetDefaultLoss(130.0);
                for (std::size_t i = 0; i < 7; ++i)
                {
                    const double lossDb = epreDbm - specs[i].targetRsrpDbm;
                    Ptr<MobilityModel> ueMob = ueNodes[i]->GetObject<MobilityModel>();
                    dlLoss->SetLoss(enbMob, ueMob, lossDb, true);
                    ulLoss->SetLoss(enbMob, ueMob, lossDb, true);
                }
                dlCh->AddPropagationLossModel(dlLoss);
                ulCh->AddPropagationLossModel(ulLoss);

                ulTraceCb =
                    MakeBoundCallback(&EmtcRsrpPerReAndEnbTxPowerBudgetTestCase::OnChannelTxSigParams,
                                      ulOut);
                ulCh->TraceConnectWithoutContext("TxSigParams", ulTraceCb);

                auto makeSpec = [](Ptr<MobilityModel> m, Ptr<MultiModelSpectrumChannel> ch) {
                    auto spec = CreateObject<EmtcSpectrumPhy>();
                    auto ant = CreateObject<IsotropicAntennaModel>();
                    ant->SetAttribute("Gain", DoubleValue(0.0));
                    spec->SetMobility(m);
                    spec->SetChannel(ch);
                    spec->SetAntenna(ant);
                    return spec;
                };

                enbDlSpec = makeSpec(enbMob, dlCh);
                enbUlSpec = makeSpec(enbMob, ulCh);

                enbPhy = CreateObject<EmtcEnbPhy>();
                enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
                enbPhy->SetCellId(kCellId);
                enbPhy->SetTxPowerDbm(kEnbTxDbm);
                enbPhy->SetNoiseFigureDb(5.0);
                enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
                enbPhy->SetSibBroadcastInterval(Seconds(10.0));
                enbPhy->GetErrorModel()->AssignStreams(760);

                enbMac = CreateObject<EmtcEnbMac>();
                enbMac->SetScheduler(CreateObject<EmtcRrScheduler>());
                enbMac->SetPhy(enbPhy);

                ulCh->AddRx(enbUlSpec);

                for (std::size_t i = 0; i < 7; ++i)
                {
                    Ptr<MobilityModel> ueMob = ueNodes[i]->GetObject<MobilityModel>();
                    ueDlSpecs[i] = makeSpec(ueMob, dlCh);
                    ueUlSpecs[i] = makeSpec(ueMob, ulCh);

                    uePhys[i] = CreateObject<EmtcUePhy>();
                    uePhys[i]->SetSpectrumPhys(ueDlSpecs[i], ueUlSpecs[i]);
                    uePhys[i]->SetCellId(kCellId);
                    uePhys[i]->SetImsi(specs[i].imsi);
                    uePhys[i]->SetUeCategory(specs[i].cat);
                    uePhys[i]->SetDuplexMode(EmtcDuplexMode::HD_FDD);
                    uePhys[i]->SetTxPowerDbm(23.0);
                    uePhys[i]->SetNoiseFigureDb(7.0);
                    uePhys[i]->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
                    uePhys[i]->SetServingEnbMobility(enbMob);
                    uePhys[i]->GetErrorModel()->AssignStreams(770 + static_cast<int64_t>(i));

                    ueDlHarqs[i] = CreateObject<EmtcHarqEntity>();
                    ueDlHarqs[i]->Configure(8, 3, true);
                    ueDlRlcs[i] = CreateObject<EmtcRlc>();
                    ueUlRlcs[i] = CreateObject<EmtcRlc>();

                    ueMacs[i] = CreateObject<EmtcUeMac>();
                    ueMacs[i]->SetAttribute(
                        "BsrReportPeriod",
                        TimeValue((i == 0) ? MilliSeconds(20) : Seconds(10.0)));
                    ueMacs[i]->SetPhy(uePhys[i]);
                    ueMacs[i]->SetRlcs(ueDlRlcs[i], ueUlRlcs[i]);
                    ueMacs[i]->SetDlHarqEntity(ueDlHarqs[i]);
                    ueMacs[i]->SetImsi(specs[i].imsi);
                    ueMacs[i]->AssignStreams(780 + static_cast<int64_t>(i));

                    dlCh->AddRx(ueDlSpecs[i]);
                }

                enbPhy->Initialize();
                for (std::size_t i = 0; i < 7; ++i)
                {
                    uePhys[i]->Initialize();
                }
            }

            ~CeRachRig()
            {
                if (ulCh && !ulTraceCb.IsNull())
                {
                    ulCh->TraceDisconnectWithoutContext("TxSigParams", ulTraceCb);
                }
                for (std::size_t i = 0; i < 7; ++i)
                {
                    for (auto* obj : {static_cast<Object*>(PeekPointer(ueMacs[i])),
                                      static_cast<Object*>(PeekPointer(uePhys[i])),
                                      static_cast<Object*>(PeekPointer(ueDlHarqs[i])),
                                      static_cast<Object*>(PeekPointer(ueDlRlcs[i])),
                                      static_cast<Object*>(PeekPointer(ueUlRlcs[i])),
                                      static_cast<Object*>(PeekPointer(ueDlSpecs[i])),
                                      static_cast<Object*>(PeekPointer(ueUlSpecs[i]))})
                    {
                        if (obj)
                        {
                            obj->Dispose();
                        }
                    }
                    ueMacs[i] = nullptr;
                    uePhys[i] = nullptr;
                    ueDlHarqs[i] = nullptr;
                    ueDlRlcs[i] = nullptr;
                    ueUlRlcs[i] = nullptr;
                    ueDlSpecs[i] = nullptr;
                    ueUlSpecs[i] = nullptr;
                    ueNodes[i] = nullptr;
                }
                for (auto* obj : {static_cast<Object*>(PeekPointer(enbMac)),
                                  static_cast<Object*>(PeekPointer(enbPhy)),
                                  static_cast<Object*>(PeekPointer(enbDlSpec)),
                                  static_cast<Object*>(PeekPointer(enbUlSpec)),
                                  static_cast<Object*>(PeekPointer(dlCh)),
                                  static_cast<Object*>(PeekPointer(ulCh))})
                {
                    if (obj)
                    {
                        obj->Dispose();
                    }
                }
                enbMac = nullptr;
                enbPhy = nullptr;
                enbDlSpec = nullptr;
                enbUlSpec = nullptr;
                dlCh = nullptr;
                ulCh = nullptr;
                enbNode = nullptr;
                Simulator::Destroy();
            }

            CeRachRig(const CeRachRig&) = delete;
            CeRachRig& operator=(const CeRachRig&) = delete;
        };

        CeRachRig rig(ueSpecs, enbEpreDbm, &ulTxs);

        // UE 1 (index 1, Cat-M2 @ -115.0 dBm): receive a scheduled 24-PRB Cat-M2 DL_PDSCH at
        // t=65 ms prior to RACH at t=70 ms to prove wideband 24-PRB RX does not skew CE1 into CE0.
        constexpr uint16_t kCatM2ProbeRnti = 400;
        Simulator::Schedule(MilliSeconds(62) + MicroSeconds(100), [&]() {
            rig.uePhys[1]->SetRnti(kCatM2ProbeRnti);
            auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
            dci->grant.rnti = kCatM2ProbeRnti;
            dci->grant.direction = EmtcDirection::DOWNLINK;
            dci->grant.ceMode = EmtcCeMode::CE_MODE_A;
            dci->grant.harqProcessId = 1;
            dci->grant.ndi = true;
            dci->grant.startNarrowband = 0;
            dci->grant.mpdcchStartNarrowband = 0;
            dci->grant.numNarrowbands = 4;
            dci->grant.numPrbs = 24;
            dci->grant.mcs = 0;
            dci->grant.tbsBytes = 81;
            dci->grant.mpdcchRepetitions = 1;
            dci->grant.mpdcchStartAbsSf = 62;
            dci->grant.mpdcchEndAbsSf = 62;
            dci->grant.dataRepetitions = 1;
            dci->grant.dataStartAbsSf = 65;
            dci->grant.dataEndAbsSf = 65;
            dci->grant.harqFeedbackEnabled = false;
            rig.enbPhy->SendMpdcchDci(dci);
        });
        Simulator::Schedule(MilliSeconds(65) + MicroSeconds(100), [&]() {
            EmtcSchedulingGrant g;
            g.rnti = kCatM2ProbeRnti;
            g.direction = EmtcDirection::DOWNLINK;
            g.ceMode = EmtcCeMode::CE_MODE_A;
            g.harqProcessId = 1;
            g.ndi = true;
            g.startNarrowband = 0;
            g.numNarrowbands = 4;
            g.numPrbs = 24;
            g.mcs = 0;
            g.tbsBytes = 81;
            g.dataRepetitions = 1;
            g.dataStartAbsSf = 65;
            g.dataEndAbsSf = 65;
            g.harqFeedbackEnabled = false;
            rig.enbPhy->SendDlData(g, nullptr);
        });

        for (std::size_t i = 0; i < ueSpecs.size(); ++i)
        {
            const uint64_t tMs = ueSpecs[i].rachStartMs;
            Simulator::Schedule(MilliSeconds(tMs), [&, i]() {
                measuredRsrpBeforeRach[i] = rig.uePhys[i]->GetLastRsrpDbm();
                rig.ueMacs[i]->StartRandomAccess();
            });
            Simulator::Schedule(MilliSeconds(tMs + 1), [&, i]() {
                selectedCeLevels[i] = rig.ueMacs[i]->GetCurrentCeLevel();
                selectedCeModes[i] = rig.ueMacs[i]->GetCurrentCeMode();
            });
        }

        Simulator::Stop(MilliSeconds(310));
        Simulator::Run();

        // Map each UE IMSI to its first emitted UL_PRACH preamble message.
        std::map<uint64_t, Ptr<EmtcRachPreambleMessage>> firstPrachByImsi;
        std::optional<double> ue0Msg3RsrpDbm;
        std::optional<double> ue0CqiRsrpDbm;

        for (const auto& tx : ulTxs)
        {
            for (const auto& msg : tx.ctrlMsgs)
            {
                if (!msg)
                {
                    continue;
                }
                if (msg->GetMessageType() == EmtcControlMessage::MessageType::RACH_PREAMBLE &&
                    tx.repetitionIndex == 0)
                {
                    auto prach = DynamicCast<EmtcRachPreambleMessage>(msg);
                    if (prach && firstPrachByImsi.find(prach->imsi) == firstPrachByImsi.end())
                    {
                        firstPrachByImsi[prach->imsi] = prach;
                    }
                }
                else if (msg->GetMessageType() ==
                         EmtcControlMessage::MessageType::RRC_CONN_REQUEST)
                {
                    auto req = DynamicCast<EmtcRrcConnRequestMessage>(msg);
                    if (req && req->imsi == ueSpecs[0].imsi && !ue0Msg3RsrpDbm.has_value())
                    {
                        ue0Msg3RsrpDbm = req->measuredRsrpDbm;
                    }
                }
                else if (msg->GetMessageType() == EmtcControlMessage::MessageType::CQI_REPORT)
                {
                    auto cqi = DynamicCast<EmtcCqiReportMessage>(msg);
                    if (cqi && tx.imsi == ueSpecs[0].imsi && !ue0CqiRsrpDbm.has_value())
                    {
                        ue0CqiRsrpDbm = cqi->rsrpDbm;
                    }
                }
            }
        }

        for (std::size_t i = 0; i < ueSpecs.size(); ++i)
        {
            const auto& spec = ueSpecs[i];
            NS_TEST_EXPECT_MSG_EQ_TOL(measuredRsrpBeforeRach[i],
                                      spec.targetRsrpDbm,
                                      0.01,
                                      "4: UE IMSI=" << spec.imsi << " pre-RACH per-RE RSRP mismatch");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(selectedCeLevels[i]),
                                  static_cast<uint32_t>(spec.expectedCeLevel),
                                  "4: UE IMSI=" << spec.imsi << " selected wrong RACH CE level");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(selectedCeModes[i]),
                                  static_cast<uint32_t>(spec.expectedCeMode),
                                  "4: UE IMSI=" << spec.imsi << " selected wrong RACH CE mode");

            auto it = firstPrachByImsi.find(spec.imsi);
            NS_TEST_EXPECT_MSG_EQ(it != firstPrachByImsi.end(),
                                  true,
                                  "4: UE IMSI=" << spec.imsi << " must transmit Msg1 PRACH");
            if (it != firstPrachByImsi.end() && it->second)
            {
                const auto& prach = it->second;
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(prach->ceLevel),
                                      static_cast<uint32_t>(spec.expectedCeLevel),
                                      "4: UE IMSI=" << spec.imsi << " Msg1 ceLevel mismatch");
                NS_TEST_EXPECT_MSG_EQ(prach->repetitions,
                                      spec.expectedPreambleReps,
                                      "4: UE IMSI=" << spec.imsi
                                                    << " Msg1 preamble repetitions mismatch");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    static_cast<uint32_t>(prach->preambleId),
                    static_cast<uint32_t>(spec.firstPreambleId),
                    "4: UE IMSI=" << spec.imsi << " Msg1 preambleId below CE pool lower bound");
                NS_TEST_EXPECT_MSG_LT(
                    static_cast<uint32_t>(prach->preambleId),
                    static_cast<uint32_t>(spec.firstPreambleId + spec.numPreambles),
                    "4: UE IMSI=" << spec.imsi << " Msg1 preambleId above CE pool upper bound");
            }
        }

        // Verify Msg3 RRCConnectionRequest and periodic CQI report carry per-RE RSRP (-105.0 dBm).
        NS_TEST_EXPECT_MSG_EQ(ue0Msg3RsrpDbm.has_value(),
                              true,
                              "4: UE 0 must complete RAR->Msg3 carrying measuredRsrpDbm");
        if (ue0Msg3RsrpDbm.has_value())
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(*ue0Msg3RsrpDbm,
                                      ueSpecs[0].targetRsrpDbm,
                                      0.01,
                                      "4: UE 0 Msg3 measuredRsrpDbm must be per-RE RSRP (-105.0 dBm)");
        }
        NS_TEST_EXPECT_MSG_EQ(ue0CqiRsrpDbm.has_value(),
                              true,
                              "4: UE 0 must transmit periodic CQI report carrying rsrpDbm");
        if (ue0CqiRsrpDbm.has_value())
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(*ue0CqiRsrpDbm,
                                      ueSpecs[0].targetRsrpDbm,
                                      0.01,
                                      "4: UE 0 CQI rsrpDbm must be per-RE RSRP (-105.0 dBm)");
        }
    }

    void DoRun() override
    {
        VerifyPerReRsrpIsolationAndBwInvariance();
        VerifyEnbTxPowerBudgetPerChannelAndBandwidth();
        VerifySimultaneousMultiNbAggregateTxPowerBudget();
        VerifyCeLevelSelectionAndCqiMsg3RsrpReporting();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.213 / TS 36.321 link-level DL control/data semantics:
 *        (1) SIB1-BR / SIB31 DL_BROADCAST error-model gating and no out-of-band SIB31 injection
 *            in EmtcHelper::AttachViaRach,
 *        (2) PDSCH decoding, HARQ soft-combining, and RLC delivery gated on decoded MPDCCH DCI,
 *        (3) Isolation of EmtcEnbPhy::SendDlControl (TA Command, Paging) from UE HARQ process 0
 *            RX soft buffer and EmtcUeMac active DL grant / PUCCH HARQ feedback state.
 */
class EmtcSibBlerMpdcchGateAndDlCtrlHarqIsolationTestCase : public TestCase
{
  public:
    EmtcSibBlerMpdcchGateAndDlCtrlHarqIsolationTestCase()
        : TestCase("eMTC SIB1-BR and SIB31 BLER, MPDCCH-gated PDSCH, and SendDlControl HARQ 0 isolation")
    {
    }

  private:
    static constexpr double kDlFreqHz = 1.8e9;         ///< Downlink carrier frequency (Hz)
    static constexpr double kUlFreqHz = 1.71e9;        ///< Uplink carrier frequency (Hz)
    static constexpr uint16_t kCellId = 1;             ///< Serving cell ID
    static constexpr uint16_t kSystemPrbs = 25;        ///< 5 MHz (25 PRB / 4 NB) carrier
    static constexpr double kEnbTxDbm = 43.0;          ///< Rated eNB carrier TX power (dBm)
    static constexpr double kUeTxDbm = 23.0;           ///< Power Class 3 UE TX power (dBm)
    static constexpr double kUeNoiseFigureDb = 7.0;    ///< UE receiver noise figure (dB)
    static constexpr uint16_t kRnti = 1;               ///< UE C-RNTI
    static constexpr uint64_t kImsi = 1001;            ///< UE IMSI

    /**
     * @brief Compute deterministic DL pathloss (dB) producing a target raw per-RE SNR (dB)
     *        at 0 dBi antennas and 0 dB ExtraRxLossDb.
     *
     * @param targetSnrDb Desired per-RE SNR in dB.
     * @return Required DL pathloss in dB.
     */
    static double ComputePathlossForTargetSnrDb(double targetSnrDb)
    {
        const double enbEpreDbm =
            kEnbTxDbm - 10.0 * std::log10(static_cast<double>(kSystemPrbs) * 12.0);
        const double ueNoisePerReDbm = EMTC_THERMAL_NOISE_DBM_PER_HZ +
                                       10.0 * std::log10(EMTC_SUBCARRIER_SPACING_HZ) +
                                       kUeNoiseFigureDb;
        return enbEpreDbm - (ueNoisePerReDbm + targetSnrDb);
    }

    /**
     * @brief Build a Cat-M1 CE Mode A DL scheduling grant for unit-level PHY/MAC tests.
     *
     * @param harqProcId HARQ process ID.
     * @param ndi New Data Indicator flag.
     * @param mcs MCS index.
     * @param mpdcchStartSf MPDCCH start subframe.
     * @param dataStartSf PDSCH start subframe.
     * @param dataReps PDSCH repetition count.
     * @param fbAbsSf Expected PUCCH HARQ feedback subframe.
     * @param fbEnabled Whether HARQ feedback is enabled.
     * @return Populated EmtcSchedulingGrant.
     */
    static EmtcSchedulingGrant MakeDlGrant(uint8_t harqProcId,
                                           bool ndi,
                                           uint8_t mcs,
                                           uint64_t mpdcchStartSf,
                                           uint64_t dataStartSf,
                                           uint16_t dataReps = 1,
                                           uint64_t fbAbsSf = 0,
                                           bool fbEnabled = true)
    {
        EmtcSchedulingGrant g;
        g.rnti = kRnti;
        g.direction = EmtcDirection::DOWNLINK;
        g.ceMode = EmtcCeMode::CE_MODE_A;
        g.harqProcessId = harqProcId;
        g.ndi = ndi;
        g.mcs = mcs;
        g.tbsBytes = EmtcCommon::GetTbsBytes(mcs,
                                             EMTC_PRBS_PER_NARROWBAND,
                                             EmtcUeCategory::CAT_M1,
                                             EmtcCeMode::CE_MODE_A,
                                             EmtcDirection::DOWNLINK);
        g.startNarrowband = 0;
        g.mpdcchStartNarrowband = 0;
        g.numNarrowbands = 1;
        g.numPrbs = EMTC_PRBS_PER_NARROWBAND;
        g.mpdcchRepetitions = 1;
        g.dataRepetitions = dataReps;
        g.pucchRepetitions = 1;
        g.mpdcchStartAbsSf = mpdcchStartSf;
        g.mpdcchEndAbsSf = mpdcchStartSf;
        g.dataStartAbsSf = dataStartSf;
        g.dataEndAbsSf = dataStartSf + dataReps - 1;
        g.harqFeedbackAbsSf = (fbAbsSf > 0) ? fbAbsSf : (g.dataEndAbsSf + 4);
        g.harqFeedbackEnabled = fbEnabled;
        return g;
    }

    /**
     * @brief Captured UE PHY DL data decode callback event.
     */
    struct DlDataEvent
    {
        Time rxTime;                ///< Event timestamp
        uint8_t harqProcId{0};      ///< HARQ process ID
        bool decodedOk{false};      ///< Decode result
        uint32_t totalBytes{0};     ///< Sum of packet sizes in delivered burst
        double combinedSinrDb{0.0}; ///< Combined SINR reported by UE PHY (dB)
        double bler{0.0};           ///< Computed BLER
    };

    /**
     * @brief Captured UE PHY DlPhyRx trace event.
     */
    struct DlPhyTraceEvent
    {
        Time rxTime;                ///< Trace timestamp
        uint16_t rnti{0};           ///< Target RNTI
        uint8_t mcs{0};             ///< MCS index
        double combinedSinrDb{0.0}; ///< Combined SINR (dB)
        bool decodedOk{false};      ///< Decode result
    };

    /**
     * @brief Captured UE PHY DL control callback event.
     */
    struct DlCtrlEvent
    {
        Time rxTime; ///< Event timestamp
        EmtcControlMessage::MessageType msgType{
            EmtcControlMessage::MessageType::SIB1_BR}; ///< Control message type
        double rsrpDbm{-200.0};                        ///< Reported DL RSRP (dBm)
        double sinrDb{-200.0};                         ///< Reported DL SINR (dB)
    };

    /**
     * @brief Captured UL PUCCH HARQ feedback message from UL SpectrumChannel::TxSigParams.
     */
    struct UlHarqFbEvent
    {
        Time txTime;           ///< Transmission start time
        uint16_t rnti{0};      ///< Reporting UE RNTI
        uint8_t harqProcId{0}; ///< HARQ process ID
        bool ack{false};       ///< True = ACK, false = NACK
    };

    /**
     * @brief Trace sink extracting HARQ_FEEDBACK messages from UL SpectrumChannel::TxSigParams.
     *
     * @param out Destination capture vector.
     * @param baseParams Transmitted SpectrumSignalParameters.
     */
    static void CaptureUlHarqFb(std::vector<UlHarqFbEvent>* out,
                                Ptr<SpectrumSignalParameters> baseParams)
    {
        if (!out || !baseParams)
        {
            return;
        }
        auto params = DynamicCast<EmtcSpectrumSignalParameters>(baseParams);
        if (!params)
        {
            return;
        }
        for (const auto& msg : params->ctrlMsgList)
        {
            if (msg && msg->GetMessageType() == EmtcControlMessage::MessageType::HARQ_FEEDBACK)
            {
                auto fb = DynamicCast<EmtcHarqFeedbackMessage>(msg);
                if (fb)
                {
                    out->push_back(
                        UlHarqFbEvent{Simulator::Now(), fb->rnti, fb->harqProcessId, fb->ack});
                }
            }
        }
    }

    /**
     * @brief Deterministic PHY-only eNB-UE rig with DL HARQ entity and RAII teardown.
     */
    struct PhyTestRig
    {
        Ptr<Node> enbNode;                             ///< eNB node
        Ptr<Node> ueNode;                              ///< UE node
        Ptr<MultiModelSpectrumChannel> dlCh;           ///< Downlink spectrum channel
        Ptr<MultiModelSpectrumChannel> ulCh;           ///< Uplink spectrum channel
        Ptr<EmtcSpectrumPhy> enbDlSpec;                ///< eNB DL SpectrumPhy
        Ptr<EmtcSpectrumPhy> enbUlSpec;                ///< eNB UL SpectrumPhy
        Ptr<EmtcSpectrumPhy> ueDlSpec;                 ///< UE DL SpectrumPhy
        Ptr<EmtcSpectrumPhy> ueUlSpec;                 ///< UE UL SpectrumPhy
        Ptr<EmtcEnbPhy> enbPhy;                        ///< eNB PHY
        Ptr<EmtcUePhy> uePhy;                          ///< UE PHY under test
        Ptr<EmtcHarqEntity> ueDlHarq;                  ///< UE DL HARQ entity
        Callback<void, uint16_t, uint16_t, uint8_t, uint16_t, double, double, bool>
            dlPhyTraceCb;                              ///< DlPhyRx trace hook

        /**
         * @brief Construct a deterministic PHY rig at @p baseSnrDb baseline raw DL SNR.
         *
         * @param baseSnrDb Baseline per-RE raw DL SNR in dB (at ExtraRxLossDb = 0).
         * @param dataOut Optional capture vector for DlDataRxCallback events.
         * @param ctrlOut Optional capture vector for DlCtrlRxCallback events.
         * @param traceOut Optional capture vector for DlPhyRx trace events.
         * @param stopEnbClock If true, stops the eNB subframe clock after Initialize().
         */
        PhyTestRig(double baseSnrDb,
                   std::vector<DlDataEvent>* dataOut,
                   std::vector<DlCtrlEvent>* ctrlOut,
                   std::vector<DlPhyTraceEvent>* traceOut,
                   bool stopEnbClock = false)
        {
            enbNode = CreateObject<Node>();
            ueNode = CreateObject<Node>();

            MobilityHelper mob;
            Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
            pos->Add(Vector(0.0, 0.0, 25.0));
            pos->Add(Vector(100.0, 0.0, 1.5));
            mob.SetPositionAllocator(pos);
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(enbNode);
            mob.Install(ueNode);

            Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
            Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();

            const double lossDb = ComputePathlossForTargetSnrDb(baseSnrDb);
            auto makeCh = [enbMob, ueMob, lossDb]() {
                auto ch = CreateObject<MultiModelSpectrumChannel>();
                auto loss = CreateObject<MatrixPropagationLossModel>();
                loss->SetDefaultLoss(lossDb);
                loss->SetLoss(enbMob, ueMob, lossDb, true);
                ch->AddPropagationLossModel(loss);
                return ch;
            };
            dlCh = makeCh();
            ulCh = makeCh();

            auto makeSpec = [](Ptr<MobilityModel> m, Ptr<MultiModelSpectrumChannel> ch) {
                auto spec = CreateObject<EmtcSpectrumPhy>();
                auto ant = CreateObject<IsotropicAntennaModel>();
                ant->SetAttribute("Gain", DoubleValue(0.0));
                spec->SetMobility(m);
                spec->SetChannel(ch);
                spec->SetAntenna(ant);
                return spec;
            };

            enbDlSpec = makeSpec(enbMob, dlCh);
            enbUlSpec = makeSpec(enbMob, ulCh);
            ueDlSpec = makeSpec(ueMob, dlCh);
            ueUlSpec = makeSpec(ueMob, ulCh);

            enbPhy = CreateObject<EmtcEnbPhy>();
            enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
            enbPhy->SetCellId(kCellId);
            enbPhy->SetTxPowerDbm(kEnbTxDbm);
            enbPhy->SetNoiseFigureDb(5.0);
            enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
            enbPhy->SetSibBroadcastInterval(Seconds(10.0));
            enbPhy->GetErrorModel()->AssignStreams(910);

            ueDlHarq = CreateObject<EmtcHarqEntity>();
            ueDlHarq->Configure(8, 3, true);

            uePhy = CreateObject<EmtcUePhy>();
            uePhy->SetSpectrumPhys(ueDlSpec, ueUlSpec);
            uePhy->SetCellId(kCellId);
            uePhy->SetImsi(kImsi);
            uePhy->SetRnti(kRnti);
            uePhy->SetUeCategory(EmtcUeCategory::CAT_M1);
            uePhy->SetDuplexMode(EmtcDuplexMode::HD_FDD);
            uePhy->SetTxPowerDbm(kUeTxDbm);
            uePhy->SetNoiseFigureDb(kUeNoiseFigureDb);
            uePhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
            uePhy->SetServingEnbMobility(enbMob);
            uePhy->SetDlHarqEntity(ueDlHarq);
            uePhy->GetErrorModel()->AssignStreams(920);

            if (dataOut)
            {
                uePhy->SetDlDataRxCallback(MakeBoundCallback(
                    +[](std::vector<DlDataEvent>* out,
                        uint8_t harqProcId,
                        bool decodedOk,
                        Ptr<PacketBurst> burst,
                        double combinedSinrDb,
                        double bler,
                        uint16_t /*reps*/) {
                        uint32_t bytes = 0;
                        if (burst)
                        {
                            for (auto it = burst->Begin(); it != burst->End(); ++it)
                            {
                                bytes += (*it)->GetSize();
                            }
                        }
                        out->push_back(DlDataEvent{Simulator::Now(),
                                                   harqProcId,
                                                   decodedOk,
                                                   bytes,
                                                   combinedSinrDb,
                                                   bler});
                    },
                    dataOut));
            }
            if (ctrlOut)
            {
                uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                    +[](std::vector<DlCtrlEvent>* out,
                        Ptr<EmtcControlMessage> msg,
                        double rsrpDbm,
                        double sinrDb) {
                        if (msg)
                        {
                            out->push_back(DlCtrlEvent{Simulator::Now(),
                                                       msg->GetMessageType(),
                                                       rsrpDbm,
                                                       sinrDb});
                        }
                    },
                    ctrlOut));
            }
            if (traceOut)
            {
                dlPhyTraceCb = MakeBoundCallback(
                    +[](std::vector<DlPhyTraceEvent>* out,
                        uint16_t /*cellId*/,
                        uint16_t rnti,
                        uint8_t mcs,
                        uint16_t /*reps*/,
                        double combinedSinrDb,
                        double /*bler*/,
                        bool ok) {
                        out->push_back(
                            DlPhyTraceEvent{Simulator::Now(), rnti, mcs, combinedSinrDb, ok});
                    },
                    traceOut);
                uePhy->TraceConnectWithoutContext("DlPhyRx", dlPhyTraceCb);
            }

            dlCh->AddRx(ueDlSpec);
            ulCh->AddRx(enbUlSpec);

            enbPhy->Initialize();
            if (stopEnbClock)
            {
                enbPhy->Stop();
            }
            uePhy->Initialize();
        }

        ~PhyTestRig()
        {
            if (uePhy && !dlPhyTraceCb.IsNull())
            {
                uePhy->TraceDisconnectWithoutContext("DlPhyRx", dlPhyTraceCb);
            }
            for (auto* obj : {static_cast<Object*>(PeekPointer(uePhy)),
                              static_cast<Object*>(PeekPointer(enbPhy)),
                              static_cast<Object*>(PeekPointer(ueDlHarq)),
                              static_cast<Object*>(PeekPointer(enbDlSpec)),
                              static_cast<Object*>(PeekPointer(enbUlSpec)),
                              static_cast<Object*>(PeekPointer(ueDlSpec)),
                              static_cast<Object*>(PeekPointer(ueUlSpec)),
                              static_cast<Object*>(PeekPointer(dlCh)),
                              static_cast<Object*>(PeekPointer(ulCh))})
            {
                if (obj)
                {
                    obj->Dispose();
                }
            }
            uePhy = nullptr;
            enbPhy = nullptr;
            ueDlHarq = nullptr;
            enbDlSpec = nullptr;
            enbUlSpec = nullptr;
            ueDlSpec = nullptr;
            ueUlSpec = nullptr;
            dlCh = nullptr;
            ulCh = nullptr;
            enbNode = nullptr;
            ueNode = nullptr;
            Simulator::Destroy();
        }

        PhyTestRig(const PhyTestRig&) = delete;
        PhyTestRig& operator=(const PhyTestRig&) = delete;
    };

    /**
     * @brief Full eNB+UE PHY/MAC/RLC/HARQ rig with UL HARQ-feedback capture and RAII teardown.
     */
    struct MacPhyTestRig
    {
        Ptr<Node> enbNode;                                         ///< eNB node
        Ptr<Node> ueNode;                                          ///< UE node
        Ptr<MultiModelSpectrumChannel> dlCh;                       ///< Downlink spectrum channel
        Ptr<MultiModelSpectrumChannel> ulCh;                       ///< Uplink spectrum channel
        Ptr<EmtcSpectrumPhy> enbDlSpec;                            ///< eNB DL SpectrumPhy
        Ptr<EmtcSpectrumPhy> enbUlSpec;                            ///< eNB UL SpectrumPhy
        Ptr<EmtcSpectrumPhy> ueDlSpec;                             ///< UE DL SpectrumPhy
        Ptr<EmtcSpectrumPhy> ueUlSpec;                             ///< UE UL SpectrumPhy
        Ptr<EmtcEnbPhy> enbPhy;                                    ///< eNB PHY
        Ptr<EmtcEnbMac> enbMac;                                    ///< eNB MAC
        Ptr<EmtcUePhy> uePhy;                                      ///< UE PHY
        Ptr<EmtcUeMac> ueMac;                                      ///< UE MAC
        Ptr<EmtcHarqEntity> ueDlHarq;                              ///< UE DL HARQ entity
        Ptr<EmtcRlc> enbDlRlc;                                     ///< eNB DL RLC
        Ptr<EmtcRlc> enbUlRlc;                                     ///< eNB UL RLC
        Ptr<EmtcRlc> ueDlRlc;                                      ///< UE DL RLC
        Ptr<EmtcRlc> ueUlRlc;                                      ///< UE UL RLC
        Callback<void, Ptr<SpectrumSignalParameters>> ulTraceCb;   ///< UL TxSigParams hook

        /**
         * @brief Construct a connected 1-UE eNB+UE MAC/RLC/PHY test topology.
         *
         * @param baseSnrDb Baseline raw per-RE DL/UL SNR in dB.
         * @param harqFbEnabled Whether DL/UL HARQ feedback is enabled.
         * @param ueDlSduSizesOut Capture vector for UE DL RLC reassembled SDU sizes.
         * @param ulHarqFbOut Capture vector for UE UL PUCCH HARQ feedback events.
         */
        MacPhyTestRig(double baseSnrDb,
                      bool harqFbEnabled,
                      std::vector<uint32_t>* ueDlSduSizesOut,
                      std::vector<UlHarqFbEvent>* ulHarqFbOut)
        {
            enbNode = CreateObject<Node>();
            ueNode = CreateObject<Node>();

            MobilityHelper mob;
            Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
            pos->Add(Vector(0.0, 0.0, 25.0));
            pos->Add(Vector(100.0, 0.0, 1.5));
            mob.SetPositionAllocator(pos);
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(enbNode);
            mob.Install(ueNode);

            Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
            Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();

            const double lossDb = ComputePathlossForTargetSnrDb(baseSnrDb);
            auto makeCh = [enbMob, ueMob, lossDb]() {
                auto ch = CreateObject<MultiModelSpectrumChannel>();
                auto loss = CreateObject<MatrixPropagationLossModel>();
                loss->SetDefaultLoss(lossDb);
                loss->SetLoss(enbMob, ueMob, lossDb, true);
                ch->AddPropagationLossModel(loss);
                return ch;
            };
            dlCh = makeCh();
            ulCh = makeCh();

            if (ulHarqFbOut)
            {
                ulTraceCb = MakeBoundCallback(
                    &EmtcSibBlerMpdcchGateAndDlCtrlHarqIsolationTestCase::CaptureUlHarqFb,
                    ulHarqFbOut);
                ulCh->TraceConnectWithoutContext("TxSigParams", ulTraceCb);
            }

            auto makeSpec = [](Ptr<MobilityModel> m, Ptr<MultiModelSpectrumChannel> ch) {
                auto spec = CreateObject<EmtcSpectrumPhy>();
                auto ant = CreateObject<IsotropicAntennaModel>();
                ant->SetAttribute("Gain", DoubleValue(0.0));
                spec->SetMobility(m);
                spec->SetChannel(ch);
                spec->SetAntenna(ant);
                return spec;
            };

            enbDlSpec = makeSpec(enbMob, dlCh);
            enbUlSpec = makeSpec(enbMob, ulCh);
            ueDlSpec = makeSpec(ueMob, dlCh);
            ueUlSpec = makeSpec(ueMob, ulCh);

            enbPhy = CreateObject<EmtcEnbPhy>();
            enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
            enbPhy->SetCellId(kCellId);
            enbPhy->SetTxPowerDbm(kEnbTxDbm);
            enbPhy->SetNoiseFigureDb(5.0);
            enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
            enbPhy->SetSibBroadcastInterval(Seconds(10.0));
            enbPhy->GetErrorModel()->AssignStreams(930);

            enbMac = CreateObject<EmtcEnbMac>();
            enbMac->ConfigureHarqDefaults(8, 3, harqFbEnabled);
            enbMac->SetScheduler(CreateObject<EmtcRrScheduler>());
            enbMac->SetPhy(enbPhy);

            ueDlHarq = CreateObject<EmtcHarqEntity>();
            ueDlHarq->Configure(8, 3, harqFbEnabled);

            uePhy = CreateObject<EmtcUePhy>();
            uePhy->SetSpectrumPhys(ueDlSpec, ueUlSpec);
            uePhy->SetCellId(kCellId);
            uePhy->SetImsi(kImsi);
            uePhy->SetUeCategory(EmtcUeCategory::CAT_M1);
            uePhy->SetDuplexMode(EmtcDuplexMode::HD_FDD);
            uePhy->SetTxPowerDbm(kUeTxDbm);
            uePhy->SetNoiseFigureDb(kUeNoiseFigureDb);
            uePhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kSystemPrbs);
            uePhy->SetServingEnbMobility(enbMob);
            uePhy->GetErrorModel()->AssignStreams(940);

            enbDlRlc = CreateObject<EmtcRlc>();
            enbUlRlc = CreateObject<EmtcRlc>();
            ueDlRlc = CreateObject<EmtcRlc>();
            ueUlRlc = CreateObject<EmtcRlc>();
            if (ueDlSduSizesOut)
            {
                ueDlRlc->SetRxSduCallback(MakeBoundCallback(
                    +[](std::vector<uint32_t>* out, Ptr<Packet> p) {
                        if (out && p)
                        {
                            out->push_back(p->GetSize());
                        }
                    },
                    ueDlSduSizesOut));
            }

            ueMac = CreateObject<EmtcUeMac>();
            ueMac->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));
            ueMac->SetPhy(uePhy);
            ueMac->SetRlcs(ueDlRlc, ueUlRlc);
            ueMac->SetDlHarqEntity(ueDlHarq);
            ueMac->SetImsi(kImsi);
            ueMac->AssignStreams(950);

            enbMac->RegisterUe(kRnti,
                               kImsi,
                               EmtcUeCategory::CAT_M1,
                               EmtcDuplexMode::HD_FDD,
                               EmtcCeMode::CE_MODE_A,
                               EmtcCeLevel::CE_LEVEL_0,
                               enbDlRlc,
                               enbUlRlc);
            enbMac->SetUeLinkAdaptationOverride(kRnti, uint8_t{5}, uint16_t{1});
            ueMac->SetConnected(kRnti, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

            dlCh->AddRx(ueDlSpec);
            ulCh->AddRx(enbUlSpec);

            enbPhy->Initialize();
            uePhy->Initialize();
        }

        ~MacPhyTestRig()
        {
            if (ulCh && !ulTraceCb.IsNull())
            {
                ulCh->TraceDisconnectWithoutContext("TxSigParams", ulTraceCb);
            }
            for (auto* obj : {static_cast<Object*>(PeekPointer(ueMac)),
                              static_cast<Object*>(PeekPointer(enbMac)),
                              static_cast<Object*>(PeekPointer(uePhy)),
                              static_cast<Object*>(PeekPointer(enbPhy)),
                              static_cast<Object*>(PeekPointer(ueDlHarq)),
                              static_cast<Object*>(PeekPointer(enbDlRlc)),
                              static_cast<Object*>(PeekPointer(enbUlRlc)),
                              static_cast<Object*>(PeekPointer(ueDlRlc)),
                              static_cast<Object*>(PeekPointer(ueUlRlc)),
                              static_cast<Object*>(PeekPointer(enbDlSpec)),
                              static_cast<Object*>(PeekPointer(enbUlSpec)),
                              static_cast<Object*>(PeekPointer(ueDlSpec)),
                              static_cast<Object*>(PeekPointer(ueUlSpec)),
                              static_cast<Object*>(PeekPointer(dlCh)),
                              static_cast<Object*>(PeekPointer(ulCh))})
            {
                if (obj)
                {
                    obj->Dispose();
                }
            }
            ueMac = nullptr;
            enbMac = nullptr;
            uePhy = nullptr;
            enbPhy = nullptr;
            ueDlHarq = nullptr;
            enbDlRlc = nullptr;
            enbUlRlc = nullptr;
            ueDlRlc = nullptr;
            ueUlRlc = nullptr;
            enbDlSpec = nullptr;
            enbUlSpec = nullptr;
            ueDlSpec = nullptr;
            ueUlSpec = nullptr;
            dlCh = nullptr;
            ulCh = nullptr;
            enbNode = nullptr;
            ueNode = nullptr;
            Simulator::Destroy();
        }

        MacPhyTestRig(const MacPhyTestRig&) = delete;
        MacPhyTestRig& operator=(const MacPhyTestRig&) = delete;
    };

    /**
     * @brief Sub-test 1a: Verify DL_BROADCAST (SIB1-BR / SIB31) passes through EmtcErrorModel:
     *        fails at low SINR (-25 dB) and severe CFO (20 kHz), decodes at clean high SINR
     *        (+15 dB) or when EmtcErrorModel::Enabled is false, while preserving CRS RSRP updates.
     */
    void VerifySibBroadcastErrorModel()
    {
        // Stage A: Deep low SINR (-25 dB) -> SIB1-BR and SIB31 must fail decoding (NOT 0% BLER).
        {
            std::vector<DlCtrlEvent> dlCtrls;
            double sampledRsrpDbm = -200.0;
            PhyTestRig rig(-25.0, nullptr, &dlCtrls, nullptr, true);

            EmtcNtnSib31Config sib31;
            sib31.ntnEnabled = true;
            sib31.kCellOffsetMs = 45;
            sib31.kMacMs = 12;
            rig.enbPhy->SetSib31Config(sib31);

            for (uint32_t i = 0; i < 10; ++i)
            {
                Simulator::Schedule(MilliSeconds(10 + 10 * i),
                                    &EmtcEnbPhy::BroadcastSystemInfo,
                                    rig.enbPhy);
            }
            Simulator::Schedule(MilliSeconds(12), [&]() {
                sampledRsrpDbm = rig.uePhy->GetLastRsrpDbm();
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            const double expectedLowRsrpDbm =
                EMTC_THERMAL_NOISE_DBM_PER_HZ +
                10.0 * std::log10(EMTC_SUBCARRIER_SPACING_HZ) + kUeNoiseFigureDb - 25.0;
            NS_TEST_EXPECT_MSG_EQ_TOL(sampledRsrpDbm,
                                      expectedLowRsrpDbm,
                                      0.05,
                                      "1a-A: CRS RSRP must still update even when SIB decode fails");
            NS_TEST_EXPECT_MSG_EQ(dlCtrls.size(),
                                  0u,
                                  "1a-A: SIB1-BR/SIB31 at -25 dB SINR must fail error model");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetSib31Config().ntnEnabled,
                                  false,
                                  "1a-A: Failed SIB31 broadcast must not enable NTN config");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetSib31Config().kCellOffsetMs,
                                  0u,
                                  "1a-A: Failed SIB31 broadcast must not update kCellOffsetMs");
        }

        // Stage B: Strong raw SNR (+15 dB) with 20 kHz residual CFO -> ICI collapse must fail SIB.
        {
            std::vector<DlCtrlEvent> dlCtrls;
            PhyTestRig rig(15.0, nullptr, &dlCtrls, nullptr, true);

            const std::vector<uint16_t> prbs =
                EmtcCommon::GetAllocatedPrbs(0, 1, EMTC_PRBS_PER_NARROWBAND, kSystemPrbs);
            for (uint32_t i = 0; i < 5; ++i)
            {
                Simulator::Schedule(MilliSeconds(10 + 10 * i), [&, prbs, i]() {
                    auto sib1 = Create<EmtcSib1BrMessage>();
                    sib1->cellId = kCellId;
                    auto sib31Msg = Create<EmtcSib31NtnMessage>();
                    sib31Msg->cellId = kCellId;
                    sib31Msg->ntnInfo.ntnEnabled = true;
                    sib31Msg->ntnInfo.kCellOffsetMs = 48;

                    auto sig = Create<EmtcSpectrumSignalParameters>();
                    sig->signalType = EmtcSignalType::DL_BROADCAST;
                    sig->cellId = kCellId;
                    sig->rnti = 0;
                    sig->narrowbandIndex = 0;
                    sig->activePrbs = prbs;
                    sig->logicalSubframe = 10 + 10 * i;
                    sig->residualFreqOffsetHz = 20000.0; // > 7.5 kHz half subcarrier spacing
                    sig->duration = MilliSeconds(EMTC_TTI_MS);
                    sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(
                        kDlFreqHz,
                        kSystemPrbs,
                        kEnbTxDbm,
                        prbs);
                    sig->ctrlMsgList.push_back(sib1);
                    sig->ctrlMsgList.push_back(sib31Msg);
                    rig.enbDlSpec->StartTx(sig);
                });
            }

            Simulator::Stop(MilliSeconds(70));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(dlCtrls.size(),
                                  0u,
                                  "1a-B: 20 kHz CFO ICI must fail SIB1-BR/SIB31 decoding");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetSib31Config().ntnEnabled,
                                  false,
                                  "1a-B: CFO-corrupted SIB31 must not be applied");
        }

        // Stage C: ErrorModel Enabled=false at -25 dB -> proves DL_BROADCAST obeys EmtcErrorModel.
        {
            std::vector<DlCtrlEvent> dlCtrls;
            PhyTestRig rig(-25.0, nullptr, &dlCtrls, nullptr, true);
            rig.uePhy->GetErrorModel()->SetAttribute("Enabled", BooleanValue(false));

            EmtcNtnSib31Config sib31;
            sib31.ntnEnabled = true;
            sib31.kCellOffsetMs = 45;
            sib31.kMacMs = 12;
            rig.enbPhy->SetSib31Config(sib31);

            Simulator::Schedule(MilliSeconds(10),
                                &EmtcEnbPhy::BroadcastSystemInfo,
                                rig.enbPhy);

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(dlCtrls.size(),
                                  2u,
                                  "1a-C: With ErrorModel disabled, SIB1-BR and SIB31 must decode");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetSib31Config().ntnEnabled,
                                  true,
                                  "1a-C: With ErrorModel disabled, SIB31 must apply");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetSib31Config().kCellOffsetMs,
                                  45u,
                                  "1a-C: Decoded SIB31 kCellOffsetMs mismatch");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetSib31Config().kMacMs,
                                  12u,
                                  "1a-C: Decoded SIB31 kMacMs mismatch");
        }

        // Stage D: Clean high SINR (+15 dB, ErrorModel enabled) -> SIB1-BR and SIB31 decode cleanly.
        {
            std::vector<DlCtrlEvent> dlCtrls;
            PhyTestRig rig(15.0, nullptr, &dlCtrls, nullptr, true);

            EmtcNtnSib31Config sib31;
            sib31.ntnEnabled = true;
            sib31.kCellOffsetMs = 55;
            sib31.kMacMs = 16;
            rig.enbPhy->SetSib31Config(sib31);

            for (uint32_t i = 0; i < 5; ++i)
            {
                Simulator::Schedule(MilliSeconds(10 + 10 * i),
                                    &EmtcEnbPhy::BroadcastSystemInfo,
                                    rig.enbPhy);
            }

            Simulator::Stop(MilliSeconds(70));
            Simulator::Run();

            uint32_t sib1Count = 0;
            uint32_t sib31Count = 0;
            for (const auto& ev : dlCtrls)
            {
                if (ev.msgType == EmtcControlMessage::MessageType::SIB1_BR)
                {
                    ++sib1Count;
                }
                else if (ev.msgType == EmtcControlMessage::MessageType::SIB31_NTN)
                {
                    ++sib31Count;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(sib1Count,
                                  5u,
                                  "1a-D: All 5 SIB1-BR broadcasts at +15 dB SINR must decode");
            NS_TEST_EXPECT_MSG_EQ(sib31Count,
                                  5u,
                                  "1a-D: All 5 SIB31 broadcasts at +15 dB SINR must decode");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetSib31Config().ntnEnabled,
                                  true,
                                  "1a-D: Clean SIB31 broadcast must enable NTN config");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetSib31Config().kCellOffsetMs,
                                  55u,
                                  "1a-D: Clean SIB31 kCellOffsetMs mismatch");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetSib31Config().kMacMs,
                                  16u,
                                  "1a-D: Clean SIB31 kMacMs mismatch");
        }
    }

    /**
     * @brief Sub-test 1b: Verify EmtcHelper::AttachViaRach does not inject SIB31 out-of-band;
     *        UE acquires SIB31 strictly over-the-air via DL_BROADCAST subject to BLER.
     */
    void VerifyAttachViaRachNoOobSib31AndOtaAcquisition()
    {
        /**
         * @brief RAII guard ensuring Simulator::Destroy() runs on any scope exit.
         */
        struct SimDestroyGuard
        {
            ~SimDestroyGuard()
            {
                Simulator::Destroy();
            }
        };

        auto runCase = [&](double extraLossDb, bool expectSuccess) {
            bool sib31BeforeRun = true;
            EmtcNtnSib31Config sib31At50Ms;
            EmtcNtnSib31Config sib31AtEnd;
            EmtcNtnSib31Config satSib31;
            EmtcRrcState finalRrcState = EmtcRrcState::RRC_IDLE;

            {
                SimDestroyGuard simGuard;

                NodeContainer satNodes;
                satNodes.Create(1);
                NodeContainer ueNodes;
                ueNodes.Create(1);

                // Static LEO-600 zenith satellite (0, 0, 600 km) above ground UE (0, 0, 0).
                EmtcNtnHelper::InstallLeoSatelliteMobility(satNodes.Get(0),
                                                           600.0,
                                                           53.0,
                                                           0.0,
                                                           0.0,
                                                           false);
                EmtcNtnHelper::InstallGroundUeMobility(ueNodes, 0.0, 0.0, 0.0);

                Ptr<EmtcHelper> helper = CreateObject<EmtcHelper>();
                Ptr<EmtcNtnHelper> ntnHelper = CreateObject<EmtcNtnHelper>();
                ntnHelper->ConfigureNtnSystem(helper,
                                              EmtcNtnScenario::NTN_RURAL,
                                              EmtcNtnOrbitType::LEO_600,
                                              EmtcNtnPayloadType::TRANSPARENT,
                                              2.0e9,
                                              1.98e9,
                                              25,
                                              false);
                helper->SetExtraChannelLossDb(extraLossDb);

                NetDeviceContainer satDevs = helper->InstallEnbDevice(satNodes);
                NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(satDevs, 960);
                helper->AssignStreams(ueDevs, 970);

                Ptr<EmtcEnbNetDevice> satDev = DynamicCast<EmtcEnbNetDevice>(satDevs.Get(0));
                Ptr<EmtcUeNetDevice> ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                satSib31 = satDev->GetPhy()->GetSib31Config();

                helper->AttachViaRach(ueDevs, satDev, MilliSeconds(100), MilliSeconds(0));
                sib31BeforeRun = ueDev->GetPhy()->GetSib31Config().ntnEnabled;

                Simulator::Schedule(MilliSeconds(50), [&]() {
                    sib31At50Ms = ueDev->GetPhy()->GetSib31Config();
                });

                Simulator::Stop(expectSuccess ? MilliSeconds(1000) : MilliSeconds(300));
                Simulator::Run();

                sib31AtEnd = ueDev->GetPhy()->GetSib31Config();
                finalRrcState = ueDev->GetRrc()->GetState();
            }

            NS_TEST_EXPECT_MSG_EQ(
                sib31BeforeRun,
                false,
                "1b: AttachViaRach must not pre-inject SIB31 out-of-band before OTA broadcast");

            if (!expectSuccess)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    sib31At50Ms.ntnEnabled,
                    false,
                    "1b-outage: UE under 80 dB extra loss must not acquire SIB31 at t=50 ms");
                NS_TEST_EXPECT_MSG_EQ(
                    sib31AtEnd.ntnEnabled,
                    false,
                    "1b-outage: UE under 80 dB extra loss must not acquire SIB31 after 300 ms");
                NS_TEST_EXPECT_MSG_NE(
                    finalRrcState,
                    EmtcRrcState::RRC_CONNECTED,
                    "1b-outage: UE under 80 dB extra loss must not reach RRC_CONNECTED");
            }
            else
            {
                NS_TEST_EXPECT_MSG_EQ(
                    sib31At50Ms.ntnEnabled,
                    true,
                    "1b-healthy: UE must acquire SIB31 over-the-air before RACH at t=100 ms");
                NS_TEST_EXPECT_MSG_EQ(sib31At50Ms.kCellOffsetMs,
                                      satSib31.kCellOffsetMs,
                                      "1b-healthy: OTA SIB31 kCellOffsetMs must match satellite");
                NS_TEST_EXPECT_MSG_EQ(sib31At50Ms.kMacMs,
                                      satSib31.kMacMs,
                                      "1b-healthy: OTA SIB31 kMacMs must match satellite");
                NS_TEST_EXPECT_MSG_EQ(
                    finalRrcState,
                    EmtcRrcState::RRC_CONNECTED,
                    "1b-healthy: UE must complete 4-step NTN RACH after OTA SIB31 acquisition");
            }
        };

        runCase(80.0, false);
        runCase(0.0, true);
    }

    /**
     * @brief Sub-test 2: Verify PDSCH decoding, HARQ RX soft combining, and UE MAC->RLC delivery
     *        are strictly gated on prior successful MPDCCH DL DCI decoding.
     */
    void VerifyPdschGatedOnMpdcchPhyAndMac()
    {
        // 2a. PHY + HARQ soft-buffer gating (no decode, no phantom Chase-combining gain).
        {
            std::vector<DlDataEvent> dlDataEvents;
            std::vector<DlCtrlEvent> dlCtrlEvents;
            std::vector<DlPhyTraceEvent> dlPhyEvents;

            PhyTestRig rig(20.0, &dlDataEvents, &dlCtrlEvents, &dlPhyEvents, false);

            // 2a-i (t=10 ms): Unscheduled DL_PDSCH (harq=1, +20 dB) with NO preceding MPDCCH.
            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(1, false, 0, 8, 10, 1);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });

            // 2a-ii (t=20..22 ms): Failed DL_MPDCCH (-25 dB) -> high-SNR R=1 DL_PDSCH (+20 dB).
            Simulator::Schedule(MilliSeconds(19) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(45.0); // 20 - 45 = -25 dB
            });
            Simulator::Schedule(MilliSeconds(20) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(2, false, 0, 20, 22, 1);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(21) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0); // Restore +20 dB before PDSCH
            });
            Simulator::Schedule(MilliSeconds(22) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(2, false, 0, 20, 22, 1);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });

            // 2a-iii (t=30..35 ms): Failed DL_MPDCCH (-25 dB) -> high-SNR R=4 DL_PDSCH (+20 dB).
            Simulator::Schedule(MilliSeconds(29) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(45.0);
            });
            Simulator::Schedule(MilliSeconds(30) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(3, false, 0, 30, 32, 4);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(31) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0);
            });
            Simulator::Schedule(MilliSeconds(32) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(3, false, 0, 30, 32, 4);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });

            // 2a-iv (t=40..53 ms): Unseen PDSCH #1 (failed MPDCCH) must NOT enter HARQ 4 soft buffer.
            // MCS 9 (6 PRBs, TBS=117 B, 50%-BLER threshold +4.5 dB) at -1.0 dB raw SNR has
            // BLER ~ 0.999995 (zero low-SINR impl loss because -1 dB >= -6 dB).
            // If unseen PDSCH #1 polluted HARQ 4, PDSCH #2 would Chase-combine to +2.01 dB
            // instead of remaining at -1.00 dB.
            Simulator::Schedule(MilliSeconds(39) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(45.0); // -25 dB -> MPDCCH #1 fails
            });
            Simulator::Schedule(MilliSeconds(40) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(4, false, 9, 40, 42, 1);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(41) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(21.0); // 20 - 21 = -1.0 dB raw SNR
            });
            Simulator::Schedule(MilliSeconds(42) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(4, false, 9, 40, 42, 1);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });
            Simulator::Schedule(MilliSeconds(49) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0); // +20 dB -> MPDCCH #2 succeeds
            });
            Simulator::Schedule(MilliSeconds(50) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(4, false, 9, 50, 52, 1);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(51) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(21.0); // -1.0 dB raw SNR for PDSCH #2
            });
            Simulator::Schedule(MilliSeconds(52) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(4, false, 9, 50, 52, 1);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });

            // 2a-v (t=60..73 ms): Positive control + wrong HARQ ID rejection + single-use grant.
            Simulator::Schedule(MilliSeconds(59) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0); // +20 dB
            });
            Simulator::Schedule(MilliSeconds(60) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(5, false, 0, 60, 62, 1);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            // Stray PDSCH on wrong HARQ ID 6 at t=62 ms must NOT decode and must NOT consume HARQ 5.
            Simulator::Schedule(MilliSeconds(62) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant wrongHarq = MakeDlGrant(6, false, 0, 60, 62, 1);
                auto burstWrong = CreateObject<PacketBurst>();
                burstWrong->AddPacket(Create<Packet>(wrongHarq.tbsBytes));
                rig.enbPhy->SendDlData(wrongHarq, burstWrong);

                EmtcSchedulingGrant matchHarq = MakeDlGrant(5, false, 0, 60, 62, 1);
                auto burstMatch = CreateObject<PacketBurst>();
                burstMatch->AddPacket(Create<Packet>(matchHarq.tbsBytes));
                rig.enbPhy->SendDlData(matchHarq, burstMatch);
            });
            // Duplicate PDSCH on HARQ 5 at t=70 ms WITHOUT a new MPDCCH must NOT decode.
            Simulator::Schedule(MilliSeconds(70) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant dupGrant = MakeDlGrant(5, false, 0, 60, 70, 1);
                auto burstDup = CreateObject<PacketBurst>();
                burstDup->AddPacket(Create<Packet>(dupGrant.tbsBytes));
                rig.enbPhy->SendDlData(dupGrant, burstDup);
            });

            Simulator::Stop(MilliSeconds(80));
            Simulator::Run();

            // Count decoded DL_MPDCCH events (only t=50 ms for HARQ 4 and t=60 ms for HARQ 5).
            uint32_t decodedMpdcchCount = 0;
            for (const auto& ev : dlCtrlEvents)
            {
                if (ev.msgType == EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
                {
                    ++decodedMpdcchCount;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(decodedMpdcchCount,
                                  2u,
                                  "2a: Only the two high-SNR MPDCCH DCIs (t=50, t=60 ms) must decode");

            // Check every DlDataRxCallback and DlPhyRx event.
            std::vector<DlDataEvent> harq4Events;
            std::vector<DlDataEvent> decodedEvents;
            for (const auto& ev : dlDataEvents)
            {
                if (ev.harqProcId == 4)
                {
                    harq4Events.push_back(ev);
                }
                if (ev.decodedOk)
                {
                    decodedEvents.push_back(ev);
                }
                // Unscheduled/failed-MPDCCH HARQ IDs (1, 2, 3, 6) must NEVER decode.
                const uint32_t pid = static_cast<uint32_t>(ev.harqProcId);
                NS_TEST_EXPECT_MSG_NE(pid,
                                      1u,
                                      "2a-i: Unscheduled PDSCH (HARQ 1) must not trigger DlDataRx");
                NS_TEST_EXPECT_MSG_NE(pid,
                                      2u,
                                      "2a-ii: Failed-MPDCCH R=1 PDSCH (HARQ 2) must not trigger DlDataRx");
                NS_TEST_EXPECT_MSG_NE(pid,
                                      3u,
                                      "2a-iii: Failed-MPDCCH R=4 PDSCH (HARQ 3) must not trigger DlDataRx");
                NS_TEST_EXPECT_MSG_NE(pid,
                                      6u,
                                      "2a-v: Wrong-HARQ PDSCH (HARQ 6) must not trigger DlDataRx");
            }

            // HARQ 4: only the second PDSCH (t=52 ms, after decoded MPDCCH at t=50 ms) is evaluated,
            // and its combinedSinrDb must be -1.00 dB (zero phantom Chase-combining from t=42 ms).
            NS_TEST_EXPECT_MSG_EQ(harq4Events.size(),
                                  1u,
                                  "2a-iv: Only MPDCCH-authorized HARQ 4 PDSCH #2 must be decoded");
            if (!harq4Events.empty())
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    harq4Events.back().combinedSinrDb,
                    -1.0,
                    0.1,
                    "2a-iv: Unseen PDSCH #1 must not give phantom +3 dB soft-combining gain");
            }

            // Exactly one decoded PDSCH overall: HARQ 5 at t=62..63 ms (not duplicate at t=70 ms).
            NS_TEST_EXPECT_MSG_EQ(decodedEvents.size(),
                                  1u,
                                  "2a-v: Exactly one PDSCH (HARQ 5 at t=62 ms) must decode");
            if (decodedEvents.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(decodedEvents[0].harqProcId),
                                      5u,
                                      "2a-v: Decoded PDSCH must be HARQ 5");
                NS_TEST_EXPECT_MSG_EQ(decodedEvents[0].totalBytes,
                                      19u,
                                      "2a-v: Decoded HARQ 5 payload size must be 19 bytes");
                NS_TEST_EXPECT_MSG_LT(decodedEvents[0].rxTime,
                                      MilliSeconds(66),
                                      "2a-v: Duplicate HARQ 5 PDSCH at t=70 ms must not decode");
            }

            uint32_t phyTraceDecodedCount = 0;
            for (const auto& tr : dlPhyEvents)
            {
                if (tr.decodedOk)
                {
                    ++phyTraceDecodedCount;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(phyTraceDecodedCount,
                                  1u,
                                  "2a: DlPhyRx trace must report decodedOk=true only for HARQ 5");
        }

        // 2b-i. End-to-end MAC + RLC + HARQ (feedback enabled): failed initial MPDCCH yields
        //       0 RLC SDUs and 0 PUCCH HARQ feedback (DTX) before timeout, then recovers via retx.
        {
            std::vector<uint32_t> ueDlSduSizes;
            std::vector<UlHarqFbEvent> ulHarqFbs;
            std::size_t sdusAt20Ms = 999;
            std::size_t fbsAt20Ms = 999;

            MacPhyTestRig rig(20.0, true, &ueDlSduSizes, &ulHarqFbs);

            // Enqueue 40 B SDU at t=10.1 ms -> eNB scheduler emits MPDCCH at sf=11, PDSCH at sf=13,
            // harqFeedbackAbsSf = 17, feedback timeout after sf = 21 (retx scheduled at sf = 22).
            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(100), [&]() {
                rig.enbDlRlc->EnqueueSdu(Create<Packet>(40));
            });
            // Attenuate ONLY the initial DL_MPDCCH subframe at t=11 ms; restore +20 dB for PDSCH.
            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(45.0);
            });
            Simulator::Schedule(MilliSeconds(12) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0);
            });
            Simulator::Schedule(MilliSeconds(20), [&]() {
                sdusAt20Ms = ueDlSduSizes.size();
                fbsAt20Ms = ulHarqFbs.size();
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            const EmtcHarqStats enbDlHarqStats = rig.enbMac->GetUeDlHarqStats(kRnti);

            NS_TEST_EXPECT_MSG_EQ(
                sdusAt20Ms,
                0u,
                "2b-i: Failed MPDCCH must prevent UE MAC/RLC from delivering PDSCH SDU at t=20 ms");
            NS_TEST_EXPECT_MSG_EQ(
                fbsAt20Ms,
                0u,
                "2b-i: Failed MPDCCH must produce PUCCH DTX (0 HARQ-ACK/NACK) before timeout");
            NS_TEST_EXPECT_MSG_EQ(
                ueDlSduSizes.size(),
                1u,
                "2b-i: SDU must be delivered after HARQ feedback-timeout retransmission");
            if (ueDlSduSizes.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ueDlSduSizes[0], 40u, "2b-i: Recovered SDU size mismatch");
            }
            NS_TEST_EXPECT_MSG_EQ(ulHarqFbs.size(),
                                  1u,
                                  "2b-i: Exactly one HARQ-ACK expected after clean retx");
            if (ulHarqFbs.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulHarqFbs[0].ack,
                                      true,
                                      "2b-i: Retransmission feedback must be ACK");
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(enbDlHarqStats.retxCount,
                                        1u,
                                        "2b-i: eNB must retransmit after MPDCCH-loss DTX timeout");
            NS_TEST_EXPECT_MSG_EQ(enbDlHarqStats.ackCount,
                                  1u,
                                  "2b-i: eNB must receive ACK for retransmitted TB");
        }

        // 2b-ii. End-to-end MAC + RLC with Rel-17 HARQ feedback disabled: failed MPDCCH drops TB.
        {
            std::vector<uint32_t> ueDlSduSizes;
            std::vector<UlHarqFbEvent> ulHarqFbs;

            MacPhyTestRig rig(20.0, false, &ueDlSduSizes, &ulHarqFbs);

            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(100), [&]() {
                rig.enbDlRlc->EnqueueSdu(Create<Packet>(40));
            });
            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(45.0);
            });
            Simulator::Schedule(MilliSeconds(12) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0);
            });

            Simulator::Stop(MilliSeconds(40));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                ueDlSduSizes.size(),
                0u,
                "2b-ii: With HARQ feedback disabled, failed MPDCCH must drop TB permanently");
            NS_TEST_EXPECT_MSG_EQ(ulHarqFbs.size(),
                                  0u,
                                  "2b-ii: HARQ feedback disabled must emit zero PUCCH feedback");
        }
    }

    /**
     * @brief Sub-test 3: Verify EmtcEnbPhy::SendDlControl (TA Command, Paging) is completely
     *        isolated from UE HARQ process 0 soft-combining buffer and UE MAC m_activeDlGrants[0].
     */
    void VerifySendDlControlHarq0Isolation()
    {
        // 3a. UE PHY HARQ 0 RX soft-buffer isolation (ndi=false and ndi=true, unicast TA and
        //     broadcast Paging, succeeded and failed SendDlControl, plus R=1 vs R=32 combining).
        {
            std::vector<DlDataEvent> dlDataEvents;
            std::vector<DlCtrlEvent> dlCtrlEvents;
            std::size_t dlDataCountAt28Ms = 999;

            PhyTestRig rig(20.0, &dlDataEvents, &dlCtrlEvents, nullptr, false);

            // --- Case 3a-i: HARQ 0 pending failed TB with ndi=false at -1.0 dB (MCS 9, TBS=117 B)
            //     interrupted by high-SNR unicast SendDlControl(TA) and broadcast SendDlControl(Paging).
            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(0, false, 9, 10, 12, 1);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(21.0); // -1.0 dB raw SNR (BLER ~ 0.999995)
            });
            Simulator::Schedule(MilliSeconds(12) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(0, false, 9, 10, 12, 1);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });

            // Restore +20 dB and transmit unicast TA + broadcast Paging via SendDlControl.
            Simulator::Schedule(MilliSeconds(19) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0);
            });
            Simulator::Schedule(MilliSeconds(20) + MicroSeconds(100), [&]() {
                auto ta = Create<EmtcTaCommandMessage>();
                ta->rnti = kRnti;
                ta->taAdjustmentUs = 5.0;
                rig.enbPhy->SendDlControl(kRnti, ta, 1);
            });
            Simulator::Schedule(MilliSeconds(24) + MicroSeconds(100), [&]() {
                auto paging = Create<EmtcPagingMessage>();
                paging->imsi = kImsi;
                paging->rnti = kRnti;
                rig.enbPhy->SendDlControl(0, paging, 1);
            });
            Simulator::Schedule(MilliSeconds(28), [&]() {
                dlDataCountAt28Ms = dlDataEvents.size();
            });

            // Retransmit HARQ 0 (ndi=false) at -1.0 dB: must Chase-combine to +2.01 dB!
            Simulator::Schedule(MilliSeconds(30) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(0, false, 9, 30, 32, 1);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(31) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(21.0); // -1.0 dB raw SNR
            });
            Simulator::Schedule(MilliSeconds(32) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(0, false, 9, 30, 32, 1);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });

            // --- Case 3a-ii: HARQ 0 pending failed TB with ndi=true at -1.0 dB interrupted by
            //     BOTH high-SNR (+20 dB) SendDlControl AND low-SNR (-25 dB) failed SendDlControl.
            Simulator::Schedule(MilliSeconds(49) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0);
            });
            Simulator::Schedule(MilliSeconds(50) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(0, true, 9, 50, 52, 1);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(51) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(21.0); // -1.0 dB raw SNR
            });
            Simulator::Schedule(MilliSeconds(52) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(0, true, 9, 50, 52, 1);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });

            // High-SNR SendDlControl (+20 dB) at t=60 ms (same ndi=true as default grant!).
            Simulator::Schedule(MilliSeconds(59) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0);
            });
            Simulator::Schedule(MilliSeconds(60) + MicroSeconds(100), [&]() {
                auto ta = Create<EmtcTaCommandMessage>();
                ta->rnti = kRnti;
                ta->taAdjustmentUs = 3.0;
                rig.enbPhy->SendDlControl(kRnti, ta, 1);
            });
            // Low-SNR failed SendDlControl (-25 dB) at t=64 ms.
            Simulator::Schedule(MilliSeconds(63) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(45.0);
            });
            Simulator::Schedule(MilliSeconds(64) + MicroSeconds(100), [&]() {
                auto ta = Create<EmtcTaCommandMessage>();
                ta->rnti = kRnti;
                ta->taAdjustmentUs = 9.0;
                rig.enbPhy->SendDlControl(kRnti, ta, 1);
            });

            // Retransmit HARQ 0 (ndi=true) at -1.0 dB: must Chase-combine to +2.01 dB!
            Simulator::Schedule(MilliSeconds(69) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0);
            });
            Simulator::Schedule(MilliSeconds(70) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(0, true, 9, 70, 72, 1);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(71) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(21.0); // -1.0 dB raw SNR
            });
            Simulator::Schedule(MilliSeconds(72) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(0, true, 9, 70, 72, 1);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });

            // --- Case 3a-iii: SendDlControl repetition combining at -14 dB raw SNR:
            //     R=1 fails (eff SINR -15.2 dB), R=32 succeeds (combined SINR ~ -0.15 dB).
            Simulator::Schedule(MilliSeconds(89) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(34.0); // 20 - 34 = -14.0 dB raw SNR
            });
            Simulator::Schedule(MilliSeconds(90) + MicroSeconds(100), [&]() {
                auto taFail = Create<EmtcTaCommandMessage>();
                taFail->rnti = kRnti;
                taFail->taAdjustmentUs = 1.0;
                rig.enbPhy->SendDlControl(kRnti, taFail, 1);
            });
            Simulator::Schedule(MilliSeconds(100) + MicroSeconds(100), [&]() {
                auto taRep32 = Create<EmtcTaCommandMessage>();
                taRep32->rnti = kRnti;
                taRep32->taAdjustmentUs = 2.0;
                rig.enbPhy->SendDlControl(kRnti, taRep32, 32);
            });

            Simulator::Stop(MilliSeconds(145));
            Simulator::Run();

            // Verify SendDlControl never invokes DlDataRxCallback.
            NS_TEST_EXPECT_MSG_EQ(
                dlDataCountAt28Ms,
                1u,
                "3a-i: SendDlControl (TA + Paging) must not invoke DlDataRxCallback on HARQ 0");
            NS_TEST_EXPECT_MSG_EQ(
                dlDataEvents.size(),
                4u,
                "3a: Expected exactly 4 DlDataRx events (the 4 scheduled HARQ 0 PDSCH TXs)");

            auto findEventInWindow = [&](Time start, Time end) -> std::optional<DlDataEvent> {
                for (const auto& ev : dlDataEvents)
                {
                    if (ev.rxTime >= start && ev.rxTime < end)
                    {
                        return ev;
                    }
                }
                return std::nullopt;
            };

            const auto evNdiFalseInit = findEventInWindow(MilliSeconds(12), MilliSeconds(15));
            const auto evNdiFalseRetx = findEventInWindow(MilliSeconds(32), MilliSeconds(35));
            const auto evNdiTrueInit = findEventInWindow(MilliSeconds(52), MilliSeconds(55));
            const auto evNdiTrueRetx = findEventInWindow(MilliSeconds(72), MilliSeconds(75));

            NS_TEST_EXPECT_MSG_EQ(evNdiFalseInit.has_value(),
                                  true,
                                  "3a-i: Initial HARQ 0 TB (ndi=false) event missing");
            NS_TEST_EXPECT_MSG_EQ(evNdiFalseRetx.has_value(),
                                  true,
                                  "3a-i: Retx HARQ 0 TB (ndi=false) event missing");
            NS_TEST_EXPECT_MSG_EQ(evNdiTrueInit.has_value(),
                                  true,
                                  "3a-ii: Initial HARQ 0 TB (ndi=true) event missing");
            NS_TEST_EXPECT_MSG_EQ(evNdiTrueRetx.has_value(),
                                  true,
                                  "3a-ii: Retx HARQ 0 TB (ndi=true) event missing");

            const double expectedCombinedSinrDb = -1.0 + 10.0 * std::log10(2.0); // +2.0103 dB
            if (evNdiFalseInit.has_value())
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    evNdiFalseInit->combinedSinrDb,
                    -1.0,
                    0.1,
                    "3a-i: Initial HARQ 0 TB (ndi=false) must see -1.0 dB SNR");
            }
            if (evNdiFalseRetx.has_value())
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    evNdiFalseRetx->combinedSinrDb,
                    expectedCombinedSinrDb,
                    0.1,
                    "3a-i: HARQ 0 retx (ndi=false) must preserve +3.01 dB Chase gain after SendDlControl");
            }
            if (evNdiTrueInit.has_value())
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    evNdiTrueInit->combinedSinrDb,
                    -1.0,
                    0.1,
                    "3a-ii: Initial HARQ 0 TB (ndi=true) must see -1.0 dB SNR");
            }
            if (evNdiTrueRetx.has_value())
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    evNdiTrueRetx->combinedSinrDb,
                    expectedCombinedSinrDb,
                    0.1,
                    "3a-ii: HARQ 0 retx (ndi=true) must preserve +3.01 dB Chase gain after SendDlControl");
            }

            // Count decoded TA_COMMAND and PAGING messages:
            // TA_COMMAND: t=20 (+20 dB OK), t=60 (+20 dB OK), t=64 (-25 dB FAIL),
            //             t=90 (-14 dB R=1 FAIL), t=100..131 (-14 dB R=32 OK) => 3 total.
            // PAGING: t=24 (+20 dB OK) => 1 total.
            uint32_t taRxCount = 0;
            uint32_t pagingRxCount = 0;
            for (const auto& ev : dlCtrlEvents)
            {
                if (ev.msgType == EmtcControlMessage::MessageType::TA_COMMAND)
                {
                    ++taRxCount;
                }
                else if (ev.msgType == EmtcControlMessage::MessageType::PAGING)
                {
                    ++pagingRxCount;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                taRxCount,
                3u,
                "3a: Expected 3 decoded TA commands (t=20, t=60, and t=100 R=32; not t=64/t=90)");
            NS_TEST_EXPECT_MSG_EQ(pagingRxCount,
                                  1u,
                                  "3a: Expected 1 decoded broadcast Paging message (t=24)");
        }

        // 3b. UE MAC m_activeDlGrants[0] & PUCCH HARQ-ACK isolation against SendTaCommand and
        //     broadcast SendPaging for another UE arriving between MPDCCH and HARQ 0 PDSCH.
        {
            std::vector<uint32_t> ueDlSduSizes;
            std::vector<UlHarqFbEvent> ulHarqFbs;

            MacPhyTestRig rig(20.0, true, &ueDlSduSizes, &ulHarqFbs);

            // Round 1 (t=10..30 ms): MPDCCH for HARQ 0 -> SendTaCommand(kRnti) -> failed HARQ 0 PDSCH.
            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(0, false, 0, 10, 15, 1, 22, true);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(12) + MicroSeconds(100), [&]() {
                rig.enbMac->SendTaCommand(kRnti, 5.0);
            });
            Simulator::Schedule(MilliSeconds(14) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(45.0); // -25 dB -> real HARQ 0 PDSCH fails
            });
            Simulator::Schedule(MilliSeconds(15) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(0, false, 0, 10, 15, 1, 22, true);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });
            Simulator::Schedule(MilliSeconds(16) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0);
            });

            // Round 2 (t=40..60 ms): MPDCCH for HARQ 0 -> broadcast SendPaging(other UE) -> failed HARQ 0 PDSCH.
            Simulator::Schedule(MilliSeconds(40) + MicroSeconds(100), [&]() {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = MakeDlGrant(0, true, 0, 40, 45, 1, 52, true);
                rig.enbPhy->SendMpdcchDci(dci);
            });
            Simulator::Schedule(MilliSeconds(42) + MicroSeconds(100), [&]() {
                rig.enbMac->SendPaging(9999, 0); // Paging for an unrelated idle UE
            });
            Simulator::Schedule(MilliSeconds(44) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(45.0); // -25 dB -> real HARQ 0 PDSCH fails
            });
            Simulator::Schedule(MilliSeconds(45) + MicroSeconds(100), [&]() {
                EmtcSchedulingGrant g = MakeDlGrant(0, true, 0, 40, 45, 1, 52, true);
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbPhy->SendDlData(g, burst);
            });
            Simulator::Schedule(MilliSeconds(46) + MicroSeconds(500), [&]() {
                rig.ueDlSpec->SetExtraRxLossDb(0.0);
            });

            Simulator::Stop(MilliSeconds(65));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                rig.ueMac->GetAppliedTaCommands(),
                1u,
                "3b: TA command sent via SendDlControl must still be applied by UE MAC");

            std::vector<UlHarqFbEvent> round1Fbs;
            std::vector<UlHarqFbEvent> round2Fbs;
            for (const auto& fb : ulHarqFbs)
            {
                if (fb.txTime < MilliSeconds(35))
                {
                    round1Fbs.push_back(fb);
                }
                else
                {
                    round2Fbs.push_back(fb);
                }
            }

            NS_TEST_EXPECT_MSG_EQ(
                round1Fbs.size(),
                1u,
                "3b-round1: Exactly one PUCCH HARQ feedback expected for HARQ 0 PDSCH");
            if (round1Fbs.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(round1Fbs[0].harqProcId),
                                      0u,
                                      "3b-round1: HARQ feedback must be for process 0");
                NS_TEST_EXPECT_MSG_EQ(
                    round1Fbs[0].ack,
                    false,
                    "3b-round1: SendTaCommand must not steal m_activeDlGrants[0] to send fake ACK");
            }

            NS_TEST_EXPECT_MSG_EQ(
                round2Fbs.size(),
                1u,
                "3b-round2: Exactly one PUCCH HARQ feedback expected for HARQ 0 PDSCH");
            if (round2Fbs.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(round2Fbs[0].harqProcId),
                                      0u,
                                      "3b-round2: HARQ feedback must be for process 0");
                NS_TEST_EXPECT_MSG_EQ(
                    round2Fbs[0].ack,
                    false,
                    "3b-round2: Broadcast SendPaging must not steal m_activeDlGrants[0] for fake ACK");
            }
        }
    }

    void DoRun() override
    {
        VerifySibBroadcastErrorModel();
        VerifyAttachViaRachNoOobSib31AndOtaAcquisition();
        VerifyPdschGatedOnMpdcchPhyAndMac();
        VerifySendDlControlHarq0Isolation();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.331 Sec. 5.3.3 / 5.3.8 and TS 24.301 PSM/IDLE/TAU alignment:
 *        (1) C-RNTI release on RRC_IDLE / RRC_PSM entry and 4-step OTA RACH on MO UL wake-up,
 *        (2) removal of m_servingEnbMac 0 ms out-of-band reachability/connected backdoor,
 *        (3) OTA 4-step RACH on MT Paging reception in RRC_IDLE (no 0 ms teleport),
 *        (4) real OTA radio signaling and TX energy on T3412 periodic TAU wake-up, and
 *        (5) concurrent T3324/T3412 start on RRC_IDLE entry with no extra T3412 wait when
 *            T3412 <= T3324.
 */
class EmtcPsmIdleRachAndOtaTauTestCase : public TestCase
{
  public:
    EmtcPsmIdleRachAndOtaTauTestCase()
        : TestCase("eMTC PSM and IDLE RNTI release, OTA RACH wake-up, no OOB backdoor, and OTA TAU")
    {
    }

  private:
    /**
     * @brief Captured UE RRC state transition from EmtcUeRrc::RrcStateChange.
     */
    struct RrcTransition
    {
        Time at;                                           ///< Transition timestamp
        EmtcRrcState oldState{EmtcRrcState::RRC_IDLE};     ///< Previous RRC state
        EmtcRrcState newState{EmtcRrcState::RRC_IDLE};     ///< New RRC state
    };

    /**
     * @brief Captured UL radio transmission bundle from UL SpectrumChannel::TxSigParams.
     */
    struct UlSignalRecord
    {
        Time at;                                           ///< Transmission start timestamp
        EmtcSignalType signalType{EmtcSignalType::UL_PRACH}; ///< UL channel type
        bool hasMsg3RrcReq{false};                         ///< True if bundle carries Msg3
    };

    /**
     * @brief Captured DL Paging transmission from DL SpectrumChannel::TxSigParams.
     */
    struct DlPagingRecord
    {
        Time at;           ///< Transmission start timestamp
        uint64_t imsi{0};  ///< Paged UE IMSI
        uint16_t rnti{0};  ///< Paging RNTI field
    };

    /**
     * @brief Captured UL SDU delivered to EmtcEnbRrc UL packet RX callback.
     */
    struct EnbUlPacketRecord
    {
        Time at;            ///< Delivery timestamp
        uint16_t rnti{0};   ///< Source UE C-RNTI
        uint32_t bytes{0};  ///< Reassembled SDU size in bytes
    };

    /**
     * @brief RAII guard that disconnects traces, disposes standalone objects, and destroys
     *        the ns-3 simulator before outer-scope test buffers go out of scope.
     */
    struct SimGuard
    {
        std::vector<std::function<void()>> cleanups; ///< Pre-destroy cleanup actions
        std::vector<Ptr<Object>> toDispose;          ///< Standalone ns-3 objects to Dispose

        SimGuard() = default;
        ~SimGuard()
        {
            for (auto it = cleanups.rbegin(); it != cleanups.rend(); ++it)
            {
                (*it)();
            }
            cleanups.clear();
            for (auto& obj : toDispose)
            {
                if (obj)
                {
                    obj->Dispose();
                }
            }
            toDispose.clear();
            Simulator::Destroy();
        }

        SimGuard(const SimGuard&) = delete;
        SimGuard& operator=(const SimGuard&) = delete;
    };

    /**
     * @brief Trace sink recording UE RRC state transitions.
     *
     * @param out Destination vector for transition records.
     * @param imsi UE IMSI.
     * @param oldState Encoded previous EmtcRrcState.
     * @param newState Encoded new EmtcRrcState.
     */
    static void OnRrcStateChange(std::vector<RrcTransition>* out,
                                 uint64_t imsi,
                                 uint8_t oldState,
                                 uint8_t newState)
    {
        (void)imsi;
        out->push_back(RrcTransition{Simulator::Now(),
                                     static_cast<EmtcRrcState>(oldState),
                                     static_cast<EmtcRrcState>(newState)});
    }

    /**
     * @brief Trace sink recording UL spectrum transmissions (first repetition per bundle).
     *
     * @param out Destination vector for UL transmission records.
     * @param baseParams SpectrumSignalParameters from UL SpectrumChannel::TxSigParams.
     */
    static void OnUlChannelTx(std::vector<UlSignalRecord>* out,
                              Ptr<SpectrumSignalParameters> baseParams)
    {
        auto p = DynamicCast<EmtcSpectrumSignalParameters>(baseParams);
        if (!p)
        {
            return;
        }
        bool hasMsg3 = false;
        for (const auto& m : p->ctrlMsgList)
        {
            if (m && m->GetMessageType() == EmtcControlMessage::MessageType::RRC_CONN_REQUEST)
            {
                hasMsg3 = true;
                break;
            }
        }
        if (p->repetitionIndex == 0 || hasMsg3)
        {
            out->push_back(UlSignalRecord{Simulator::Now(), p->signalType, hasMsg3});
        }
    }

    /**
     * @brief Trace sink recording DL Paging messages emitted on the DL spectrum channel.
     *
     * @param out Destination vector for DL Paging records.
     * @param baseParams SpectrumSignalParameters from DL SpectrumChannel::TxSigParams.
     */
    static void OnDlChannelPagingTx(std::vector<DlPagingRecord>* out,
                                    Ptr<SpectrumSignalParameters> baseParams)
    {
        auto p = DynamicCast<EmtcSpectrumSignalParameters>(baseParams);
        if (!p)
        {
            return;
        }
        for (const auto& m : p->ctrlMsgList)
        {
            if (m && m->GetMessageType() == EmtcControlMessage::MessageType::PAGING)
            {
                auto paging = DynamicCast<EmtcPagingMessage>(m);
                if (paging)
                {
                    out->push_back(DlPagingRecord{Simulator::Now(), paging->imsi, paging->rnti});
                }
            }
        }
    }

    /**
     * @brief Callback recording UL packets delivered to EmtcEnbRrc.
     *
     * @param out Destination vector for received UL packet records.
     * @param pkt Reassembled UL SDU.
     * @param rnti Source UE C-RNTI.
     */
    static void OnEnbUlPacketRx(std::vector<EnbUlPacketRecord>* out,
                                Ptr<Packet> pkt,
                                uint16_t rnti)
    {
        if (pkt)
        {
            out->push_back(EnbUlPacketRecord{Simulator::Now(), rnti, pkt->GetSize()});
        }
    }

    /**
     * @brief Create a deterministic terrestrial single-eNB, single-UE CE0 topology.
     *
     * @param streamBase Base RNG stream number.
     * @param outEnbDev Output eNB net device.
     * @param outUeDev Output UE net device.
     * @param outHelper Output EmtcHelper instance.
     * @param outEnbNodes Output eNB NodeContainer.
     * @param outUeNodes Output UE NodeContainer.
     * @param outEnbDevs Output eNB NetDeviceContainer.
     * @param outUeDevs Output UE NetDeviceContainer.
     */
    static void BuildSingleUeCell(int64_t streamBase,
                                  Ptr<EmtcEnbNetDevice>& outEnbDev,
                                  Ptr<EmtcUeNetDevice>& outUeDev,
                                  Ptr<EmtcHelper>& outHelper,
                                  NodeContainer& outEnbNodes,
                                  NodeContainer& outUeNodes,
                                  NetDeviceContainer& outEnbDevs,
                                  NetDeviceContainer& outUeDevs)
    {
        outEnbNodes.Create(1);
        outUeNodes.Create(1);

        MobilityHelper mob;
        Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
        pos->Add(Vector(0.0, 0.0, 25.0));
        pos->Add(Vector(300.0, 0.0, 1.5));
        mob.SetPositionAllocator(pos);
        mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        mob.Install(outEnbNodes);
        mob.Install(outUeNodes);

        outHelper = CreateObject<EmtcHelper>();
        outHelper->SetCarrierConfiguration(1.8e9, 1.71e9, 25);
        outEnbDevs = outHelper->InstallEnbDevice(outEnbNodes);
        outUeDevs = outHelper->InstallUeDevice(outUeNodes);
        outHelper->AssignStreams(outEnbDevs, streamBase);
        outHelper->AssignStreams(outUeDevs, streamBase + 10);

        outEnbDev = DynamicCast<EmtcEnbNetDevice>(outEnbDevs.Get(0));
        outUeDev = DynamicCast<EmtcUeNetDevice>(outUeDevs.Get(0));
    }

    /**
     * @brief Sub-test 1: Verify C-RNTI is released on entering RRC_IDLE and RRC_PSM, and MO UL
     *        data wake-up from both RRC_IDLE and RRC_PSM goes through RRC_CONNECTING + 4-step
     *        OTA RACH (never 0 ms teleporting to RRC_CONNECTED).
     */
    void VerifyRntiReleaseOnIdleAndPsmAndMoRachWakeup()
    {
        // Part 1a: Direct attach -> RRC_IDLE (RNTI released) -> MO SendUlData -> 4-step OTA RACH.
        {
            std::vector<RrcTransition> transitions;
            std::vector<UlSignalRecord> ulSignals;
            std::vector<EnbUlPacketRecord> enbUlRx;

            uint16_t oldRnti = 0;
            EmtcRrcState stateInIdle = EmtcRrcState::RRC_CONNECTED;
            uint16_t rrcRntiInIdle = 999;
            uint16_t phyRntiInIdle = 999;
            uint64_t rachSuccessBeforeWake = 0;
            uint32_t rachAttemptsBeforeWake = 0;

            EmtcRrcState stateAtWake = EmtcRrcState::RRC_IDLE;
            uint16_t rrcRntiAtWake = 999;
            uint64_t rachSuccessAtWake = 999;

            EmtcRrcState stateAfterWake = EmtcRrcState::RRC_IDLE;
            uint16_t rrcRntiAfterWake = 0;
            uint16_t phyRntiAfterWake = 0;
            uint64_t rachSuccessAfterWake = 0;
            uint32_t rachAttemptsAfterWake = 0;
            Time lastRachDelayAfterWake = Seconds(0.0);

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1000,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                EmtcHelper::EnablePsm(ueDev, Seconds(1.0), Seconds(5.0), MilliSeconds(200));
                helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                oldRnti = ueDev->GetRrc()->GetRnti();

                auto stateCb = MakeBoundCallback(&OnRrcStateChange, &transitions);
                auto ulCb = MakeBoundCallback(&OnUlChannelTx, &ulSignals);
                ueDev->GetRrc()->TraceConnectWithoutContext("RrcStateChange", stateCb);
                helper->GetUlChannel()->TraceConnectWithoutContext("TxSigParams", ulCb);
                enbDev->GetRrc()->SetUlPacketRxCallback(
                    MakeBoundCallback(&OnEnbUlPacketRx, &enbUlRx));
                simGuard.cleanups.push_back([ueDev, helper, stateCb, ulCb]() {
                    ueDev->GetRrc()->TraceDisconnectWithoutContext("RrcStateChange", stateCb);
                    helper->GetUlChannel()->TraceDisconnectWithoutContext("TxSigParams", ulCb);
                });

                Simulator::Schedule(MilliSeconds(250), [&]() {
                    stateInIdle = ueDev->GetRrc()->GetState();
                    rrcRntiInIdle = ueDev->GetRrc()->GetRnti();
                    phyRntiInIdle = ueDev->GetPhy()->GetRnti();
                    rachSuccessBeforeWake = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsBeforeWake = ueDev->GetMac()->GetRachAttempts();

                    ueDev->GetRrc()->SendUlData(Create<Packet>(64));

                    stateAtWake = ueDev->GetRrc()->GetState();
                    rrcRntiAtWake = ueDev->GetRrc()->GetRnti();
                    rachSuccessAtWake = enbDev->GetMac()->GetRachSuccessCount();
                });

                Simulator::Schedule(MilliSeconds(400), [&]() {
                    stateAfterWake = ueDev->GetRrc()->GetState();
                    rrcRntiAfterWake = ueDev->GetRrc()->GetRnti();
                    phyRntiAfterWake = ueDev->GetPhy()->GetRnti();
                    rachSuccessAfterWake = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsAfterWake = ueDev->GetMac()->GetRachAttempts();
                    lastRachDelayAfterWake = ueDev->GetRrc()->GetLastRachDelay();
                });

                Simulator::Stop(MilliSeconds(420));
                Simulator::Run();
            }

            uint32_t prachAfterWake = 0;
            uint32_t msg3AfterWake = 0;
            for (const auto& s : ulSignals)
            {
                if (s.at >= MilliSeconds(250))
                {
                    if (s.signalType == EmtcSignalType::UL_PRACH)
                    {
                        ++prachAfterWake;
                    }
                    if (s.hasMsg3RrcReq)
                    {
                        ++msg3AfterWake;
                    }
                }
            }

            bool sawDirectIdleToConnected = false;
            bool sawConnectingToConnected = false;
            for (const auto& tr : transitions)
            {
                if (tr.at >= MilliSeconds(250))
                {
                    if (tr.oldState == EmtcRrcState::RRC_IDLE &&
                        tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        sawDirectIdleToConnected = true;
                    }
                    if (tr.oldState == EmtcRrcState::RRC_CONNECTING &&
                        tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        sawConnectingToConnected = true;
                    }
                }
            }

            NS_TEST_EXPECT_MSG_NE(oldRnti, 0u, "1a: Initial attach must assign a non-zero C-RNTI");
            NS_TEST_EXPECT_MSG_EQ(stateInIdle,
                                  EmtcRrcState::RRC_IDLE,
                                  "1a: Inactivity timeout must transition UE to RRC_IDLE");
            NS_TEST_EXPECT_MSG_EQ(rrcRntiInIdle,
                                  0u,
                                  "1a: UE RRC must release C-RNTI (0) upon entering RRC_IDLE");
            NS_TEST_EXPECT_MSG_EQ(phyRntiInIdle,
                                  0u,
                                  "1a: UE PHY must clear C-RNTI (0) upon entering RRC_IDLE");
            NS_TEST_EXPECT_MSG_EQ(
                stateAtWake,
                EmtcRrcState::RRC_CONNECTING,
                "1a: MO SendUlData from RRC_IDLE must enter RRC_CONNECTING, not teleport to CONNECTED");
            NS_TEST_EXPECT_MSG_EQ(rrcRntiAtWake,
                                  0u,
                                  "1a: C-RNTI must stay 0 immediately after SendUlData before RACH");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAtWake,
                                  rachSuccessBeforeWake,
                                  "1a: eNB RACH success count must not increment in 0 ms");
            NS_TEST_EXPECT_MSG_EQ(stateAfterWake,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "1a: UE must reach RRC_CONNECTED after OTA 4-step RACH");
            NS_TEST_EXPECT_MSG_NE(rrcRntiAfterWake,
                                  0u,
                                  "1a: UE must acquire a valid C-RNTI after RACH");
            NS_TEST_EXPECT_MSG_NE(rrcRntiAfterWake,
                                  oldRnti,
                                  "1a: OTA RACH wake-up must allocate a fresh C-RNTI");
            NS_TEST_EXPECT_MSG_EQ(phyRntiAfterWake,
                                  rrcRntiAfterWake,
                                  "1a: UE PHY RNTI must match newly allocated RRC C-RNTI");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAfterWake,
                                  rachSuccessBeforeWake + 1,
                                  "1a: eNB must record 1 OTA RACH completion for MO wake-up");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(rachAttemptsAfterWake,
                                        rachAttemptsBeforeWake + 1,
                                        "1a: UE MAC must perform >= 1 RACH attempt for MO wake-up");
            NS_TEST_EXPECT_MSG_GT(lastRachDelayAfterWake,
                                  Seconds(0.0),
                                  "1a: OTA RACH access delay must be strictly positive");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(prachAfterWake,
                                        1u,
                                        "1a: UE must transmit Msg1 UL_PRACH on MO wake-up");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(msg3AfterWake,
                                        1u,
                                        "1a: UE must transmit Msg3 RRC_CONN_REQUEST on MO wake-up");
            NS_TEST_EXPECT_MSG_EQ(sawDirectIdleToConnected,
                                  false,
                                  "1a: Direct RRC_IDLE -> RRC_CONNECTED teleport is forbidden");
            NS_TEST_EXPECT_MSG_EQ(sawConnectingToConnected,
                                  true,
                                  "1a: UE must transition RRC_CONNECTING -> RRC_CONNECTED");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(enbUlRx.size(),
                                        1u,
                                        "1a: Queued MO UL packet must be delivered after RACH");
            if (!enbUlRx.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(enbUlRx[0].rnti,
                                      rrcRntiAfterWake,
                                      "1a: Delivered UL packet must use the new RACH C-RNTI");
                NS_TEST_EXPECT_MSG_EQ(enbUlRx[0].bytes,
                                      64u,
                                      "1a: Delivered MO UL packet size must match 64 bytes");
            }
        }

        // Part 1b: AttachViaRach -> RRC_IDLE -> T3324 -> RRC_PSM (RNTI=0) -> MO SendUlData ->
        //          2nd 4-step OTA RACH and UL packet delivery.
        {
            std::vector<RrcTransition> transitions;
            std::vector<UlSignalRecord> ulSignals;
            std::vector<EnbUlPacketRecord> enbUlRx;

            EmtcRrcState firstState = EmtcRrcState::RRC_IDLE;
            uint16_t firstRnti = 0;
            uint64_t rachSuccessAfterInitial = 0;

            EmtcRrcState stateInIdle = EmtcRrcState::RRC_CONNECTED;
            uint16_t rrcRntiInIdle = 999;
            uint16_t phyRntiInIdle = 999;

            EmtcRrcState stateInPsm = EmtcRrcState::RRC_CONNECTED;
            uint16_t rrcRntiInPsm = 999;
            uint16_t phyRntiInPsm = 999;
            bool isInPsmBeforeWake = false;
            bool isReachableInPsm = true;

            uint64_t rachSuccessBeforeWake = 0;
            uint32_t rachAttemptsBeforeWake = 0;
            EmtcRrcState stateAtWake = EmtcRrcState::RRC_PSM;
            uint16_t rrcRntiAtWake = 999;
            bool isInPsmAtWake = true;
            bool isReachableAtWake = false;
            uint64_t rachSuccessAtWake = 999;

            EmtcRrcState stateAfterWake = EmtcRrcState::RRC_PSM;
            uint16_t rrcRntiAfterWake = 0;
            uint16_t phyRntiAfterWake = 0;
            uint64_t rachSuccessAfterWake = 0;
            uint32_t rachAttemptsAfterWake = 0;
            Time lastRachDelayAfterWake = Seconds(0.0);

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1020,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                EmtcHelper::EnablePsm(ueDev, MilliSeconds(200), Seconds(5.0), MilliSeconds(250));
                helper->AttachViaRach(ueDevs, enbDev, MilliSeconds(100), MilliSeconds(0));

                auto stateCb = MakeBoundCallback(&OnRrcStateChange, &transitions);
                auto ulCb = MakeBoundCallback(&OnUlChannelTx, &ulSignals);
                ueDev->GetRrc()->TraceConnectWithoutContext("RrcStateChange", stateCb);
                helper->GetUlChannel()->TraceConnectWithoutContext("TxSigParams", ulCb);
                enbDev->GetRrc()->SetUlPacketRxCallback(
                    MakeBoundCallback(&OnEnbUlPacketRx, &enbUlRx));
                simGuard.cleanups.push_back([ueDev, helper, stateCb, ulCb]() {
                    ueDev->GetRrc()->TraceDisconnectWithoutContext("RrcStateChange", stateCb);
                    helper->GetUlChannel()->TraceDisconnectWithoutContext("TxSigParams", ulCb);
                });

                Simulator::Schedule(MilliSeconds(250), [&]() {
                    firstState = ueDev->GetRrc()->GetState();
                    firstRnti = ueDev->GetRrc()->GetRnti();
                    rachSuccessAfterInitial = enbDev->GetMac()->GetRachSuccessCount();
                });

                Simulator::Schedule(MilliSeconds(450), [&]() {
                    stateInIdle = ueDev->GetRrc()->GetState();
                    rrcRntiInIdle = ueDev->GetRrc()->GetRnti();
                    phyRntiInIdle = ueDev->GetPhy()->GetRnti();
                });

                Simulator::Schedule(MilliSeconds(650), [&]() {
                    stateInPsm = ueDev->GetRrc()->GetState();
                    rrcRntiInPsm = ueDev->GetRrc()->GetRnti();
                    phyRntiInPsm = ueDev->GetPhy()->GetRnti();
                    isInPsmBeforeWake = ueDev->GetRrc()->GetPowerSavingModel()->IsInPsm();
                    isReachableInPsm = ueDev->GetRrc()->GetPowerSavingModel()->IsReachableForDl();
                });

                Simulator::Schedule(MilliSeconds(700), [&]() {
                    rachSuccessBeforeWake = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsBeforeWake = ueDev->GetMac()->GetRachAttempts();

                    ueDev->GetRrc()->SendUlData(Create<Packet>(64));

                    stateAtWake = ueDev->GetRrc()->GetState();
                    rrcRntiAtWake = ueDev->GetRrc()->GetRnti();
                    isInPsmAtWake = ueDev->GetRrc()->GetPowerSavingModel()->IsInPsm();
                    isReachableAtWake = ueDev->GetRrc()->GetPowerSavingModel()->IsReachableForDl();
                    rachSuccessAtWake = enbDev->GetMac()->GetRachSuccessCount();
                });

                Simulator::Schedule(MilliSeconds(900), [&]() {
                    stateAfterWake = ueDev->GetRrc()->GetState();
                    rrcRntiAfterWake = ueDev->GetRrc()->GetRnti();
                    phyRntiAfterWake = ueDev->GetPhy()->GetRnti();
                    rachSuccessAfterWake = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsAfterWake = ueDev->GetMac()->GetRachAttempts();
                    lastRachDelayAfterWake = ueDev->GetRrc()->GetLastRachDelay();
                });

                Simulator::Stop(MilliSeconds(920));
                Simulator::Run();
            }

            uint32_t prachAfterWake = 0;
            uint32_t msg3AfterWake = 0;
            for (const auto& s : ulSignals)
            {
                if (s.at >= MilliSeconds(700))
                {
                    if (s.signalType == EmtcSignalType::UL_PRACH)
                    {
                        ++prachAfterWake;
                    }
                    if (s.hasMsg3RrcReq)
                    {
                        ++msg3AfterWake;
                    }
                }
            }

            bool sawDirectTeleport = false;
            bool sawConnectingToConnected = false;
            for (const auto& tr : transitions)
            {
                if (tr.at >= MilliSeconds(700))
                {
                    if ((tr.oldState == EmtcRrcState::RRC_PSM ||
                         tr.oldState == EmtcRrcState::RRC_IDLE) &&
                        tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        sawDirectTeleport = true;
                    }
                    if (tr.oldState == EmtcRrcState::RRC_CONNECTING &&
                        tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        sawConnectingToConnected = true;
                    }
                }
            }

            NS_TEST_EXPECT_MSG_EQ(firstState,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "1b: Initial AttachViaRach must connect UE");
            NS_TEST_EXPECT_MSG_NE(firstRnti, 0u, "1b: Initial RACH must allocate a C-RNTI");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAfterInitial,
                                  1u,
                                  "1b: Initial RACH must record 1 eNB RACH completion");
            NS_TEST_EXPECT_MSG_EQ(stateInIdle,
                                  EmtcRrcState::RRC_IDLE,
                                  "1b: UE must transition to RRC_IDLE after inactivity timer");
            NS_TEST_EXPECT_MSG_EQ(rrcRntiInIdle,
                                  0u,
                                  "1b: UE RRC must release C-RNTI on RRC_IDLE");
            NS_TEST_EXPECT_MSG_EQ(phyRntiInIdle,
                                  0u,
                                  "1b: UE PHY must clear C-RNTI on RRC_IDLE");
            NS_TEST_EXPECT_MSG_EQ(stateInPsm,
                                  EmtcRrcState::RRC_PSM,
                                  "1b: UE must enter RRC_PSM after T3324 expiry");
            NS_TEST_EXPECT_MSG_EQ(rrcRntiInPsm,
                                  0u,
                                  "1b: UE RRC must keep C-RNTI released (0) in RRC_PSM");
            NS_TEST_EXPECT_MSG_EQ(phyRntiInPsm,
                                  0u,
                                  "1b: UE PHY must keep C-RNTI cleared (0) in RRC_PSM");
            NS_TEST_EXPECT_MSG_EQ(isInPsmBeforeWake, true, "1b: Power model must be in PSM sleep");
            NS_TEST_EXPECT_MSG_EQ(isReachableInPsm,
                                  false,
                                  "1b: UE must be unreachable for DL in PSM sleep");
            NS_TEST_EXPECT_MSG_EQ(
                stateAtWake,
                EmtcRrcState::RRC_CONNECTING,
                "1b: MO SendUlData from RRC_PSM must enter RRC_CONNECTING, not teleport to CONNECTED");
            NS_TEST_EXPECT_MSG_EQ(rrcRntiAtWake,
                                  0u,
                                  "1b: C-RNTI must remain 0 immediately upon MO wake-up from PSM");
            NS_TEST_EXPECT_MSG_EQ(isInPsmAtWake,
                                  false,
                                  "1b: MO wake-up must exit PSM sleep so radio can run RACH");
            NS_TEST_EXPECT_MSG_EQ(isReachableAtWake,
                                  true,
                                  "1b: MO wake-up must enable DL RX to receive RAR and Msg4");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAtWake,
                                  rachSuccessBeforeWake,
                                  "1b: eNB RACH success count must not advance in 0 ms");
            NS_TEST_EXPECT_MSG_EQ(stateAfterWake,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "1b: UE must reach RRC_CONNECTED after 2nd OTA 4-step RACH");
            NS_TEST_EXPECT_MSG_NE(rrcRntiAfterWake,
                                  0u,
                                  "1b: 2nd RACH must assign a non-zero C-RNTI");
            NS_TEST_EXPECT_MSG_NE(rrcRntiAfterWake,
                                  firstRnti,
                                  "1b: 2nd RACH after PSM must allocate a new C-RNTI");
            NS_TEST_EXPECT_MSG_EQ(phyRntiAfterWake,
                                  rrcRntiAfterWake,
                                  "1b: UE PHY RNTI must match new RRC C-RNTI after PSM wake-up");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAfterWake,
                                  rachSuccessBeforeWake + 1,
                                  "1b: eNB must record 2nd OTA RACH completion after PSM wake-up");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(rachAttemptsAfterWake,
                                        rachAttemptsBeforeWake + 1,
                                        "1b: UE MAC must issue >= 1 new RACH attempt from PSM");
            NS_TEST_EXPECT_MSG_GT(lastRachDelayAfterWake,
                                  Seconds(0.0),
                                  "1b: PSM wake-up RACH delay must be strictly positive");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(prachAfterWake,
                                        1u,
                                        "1b: PSM wake-up must transmit Msg1 UL_PRACH over the air");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                msg3AfterWake,
                1u,
                "1b: PSM wake-up must transmit Msg3 RRC_CONN_REQUEST over the air");
            NS_TEST_EXPECT_MSG_EQ(sawDirectTeleport,
                                  false,
                                  "1b: Direct RRC_PSM/RRC_IDLE -> RRC_CONNECTED teleport forbidden");
            NS_TEST_EXPECT_MSG_EQ(sawConnectingToConnected,
                                  true,
                                  "1b: PSM wake-up must transition RRC_CONNECTING -> RRC_CONNECTED");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(enbUlRx.size(),
                                        1u,
                                        "1b: Queued MO UL packet must arrive at eNB after PSM RACH");
            if (!enbUlRx.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(enbUlRx[0].rnti,
                                      rrcRntiAfterWake,
                                      "1b: Delivered UL packet must match post-PSM C-RNTI");
            }
        }
    }

    /**
     * @brief Sub-test 2: Verify removal of the m_servingEnbMac 0 ms out-of-band UE->eNB pointer:
     *        (2a) blocked-UL MO wake-up from PSM neither teleports to RRC_CONNECTED nor flips
     *             eNB DL reachability/triggers spontaneous Paging out-of-band, and
     *        (2b) local eDRX sleep -> PTW wake-up does not invoke eNB SetUeDlReachability or
     *             trigger out-of-band Paging/teleport.
     */
    void VerifyNoOutOfBandEnbBackdoorUnderRadioBlockage()
    {
        // Part 2a: Blocked-UL MO wake-up from RRC_PSM.
        {
            std::vector<RrcTransition> transitions;
            std::vector<UlSignalRecord> ulSignals;
            std::vector<DlPagingRecord> dlPagings;

            EmtcRrcState stateAt400 = EmtcRrcState::RRC_PSM;
            EmtcRrcState finalState = EmtcRrcState::RRC_CONNECTED;
            uint16_t finalRnti = 999;
            uint64_t dlGrantsAt350 = 0;
            uint64_t dlGrantsAtEnd = 999;
            std::size_t pagingCountAt350 = 0;
            std::size_t pagingCountAtEnd = 999;
            uint64_t rachSuccessAtEnd = 999;
            uint32_t rachAttemptsAtEnd = 0;

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1040,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                EmtcHelper::EnablePsm(ueDev, MilliSeconds(150), Seconds(10.0), MilliSeconds(150));
                helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                uint16_t oldRnti = ueDev->GetRrc()->GetRnti();

                auto stateCb = MakeBoundCallback(&OnRrcStateChange, &transitions);
                auto ulCb = MakeBoundCallback(&OnUlChannelTx, &ulSignals);
                auto dlPagingCb = MakeBoundCallback(&OnDlChannelPagingTx, &dlPagings);
                ueDev->GetRrc()->TraceConnectWithoutContext("RrcStateChange", stateCb);
                helper->GetUlChannel()->TraceConnectWithoutContext("TxSigParams", ulCb);
                helper->GetDlChannel()->TraceConnectWithoutContext("TxSigParams", dlPagingCb);
                simGuard.cleanups.push_back([ueDev, helper, stateCb, ulCb, dlPagingCb]() {
                    ueDev->GetRrc()->TraceDisconnectWithoutContext("RrcStateChange", stateCb);
                    helper->GetUlChannel()->TraceDisconnectWithoutContext("TxSigParams", ulCb);
                    helper->GetDlChannel()->TraceDisconnectWithoutContext("TxSigParams", dlPagingCb);
                });

                Simulator::Schedule(MilliSeconds(350), [&, oldRnti]() {
                    // Mark UE unreachable on eNB, buffer DL data, and sever UL radio channel.
                    enbDev->GetMac()->SetUeDlReachability(oldRnti, false);
                    enbDev->GetRrc()->SendDlDataToRnti(oldRnti, Create<Packet>(64));
                    enbDev->GetPhy()->GetUlSpectrumPhy()->SetExtraRxLossDb(150.0);
                    dlGrantsAt350 = enbDev->GetMac()->GetTotalDlGrants();
                    pagingCountAt350 = dlPagings.size();
                });

                Simulator::Schedule(MilliSeconds(400), [&]() {
                    ueDev->GetRrc()->SendUlData(Create<Packet>(64));
                    stateAt400 = ueDev->GetRrc()->GetState();
                });

                Simulator::Schedule(MilliSeconds(3550), [&]() {
                    finalState = ueDev->GetRrc()->GetState();
                    finalRnti = ueDev->GetRrc()->GetRnti();
                    dlGrantsAtEnd = enbDev->GetMac()->GetTotalDlGrants();
                    pagingCountAtEnd = dlPagings.size();
                    rachSuccessAtEnd = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsAtEnd = ueDev->GetMac()->GetRachAttempts();
                });

                Simulator::Stop(MilliSeconds(3600));
                Simulator::Run();
            }

            bool everConnectedAfter400 = false;
            for (const auto& tr : transitions)
            {
                if (tr.at >= MilliSeconds(400) && tr.newState == EmtcRrcState::RRC_CONNECTED)
                {
                    everConnectedAfter400 = true;
                }
            }
            uint32_t ulPrachAfter400 = 0;
            for (const auto& s : ulSignals)
            {
                if (s.at >= MilliSeconds(400) && s.signalType == EmtcSignalType::UL_PRACH)
                {
                    ++ulPrachAfter400;
                }
            }

            NS_TEST_EXPECT_MSG_EQ(
                stateAt400,
                EmtcRrcState::RRC_CONNECTING,
                "2a: Blocked-UL MO wake-up must enter RRC_CONNECTING, not RRC_CONNECTED");
            NS_TEST_EXPECT_MSG_EQ(everConnectedAfter400,
                                  false,
                                  "2a: UE must never reach RRC_CONNECTED under 150 dB UL blockage");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(ulPrachAfter400,
                                        1u,
                                        "2a: UE must transmit OTA PRACH attempts during wake-up");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(rachAttemptsAtEnd,
                                        1u,
                                        "2a: UE MAC must log RACH attempts under blocked UL");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAtEnd,
                                  0u,
                                  "2a: eNB must record 0 RACH completions under 150 dB UL outage");
            NS_TEST_EXPECT_MSG_NE(finalState,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "2a: UE must not be RRC_CONNECTED after RACH exhaustion");
            NS_TEST_EXPECT_MSG_NE(finalState,
                                  EmtcRrcState::RRC_CONNECTING,
                                  "2a: UE must leave RRC_CONNECTING after RACH exhaustion");
            NS_TEST_EXPECT_MSG_EQ(finalRnti,
                                  0u,
                                  "2a: C-RNTI must remain 0 after failed MO RACH");
            NS_TEST_EXPECT_MSG_EQ(
                pagingCountAtEnd,
                pagingCountAt350,
                "2a: UE must not invoke m_servingEnbMac->SetUeDlReachability out-of-band to trigger Paging");
            NS_TEST_EXPECT_MSG_EQ(
                dlGrantsAtEnd,
                dlGrantsAt350,
                "2a: UE must not flip eNB DL reachability out-of-band in 0 ms under UL blockage");
        }

        // Part 2b: Local eDRX sleep -> PTW transition must not poke eNB MAC out-of-band.
        {
            std::vector<RrcTransition> transitions;
            std::vector<DlPagingRecord> dlPagings;

            bool inEdrxAt400 = false;
            bool reachableAt850 = false;
            EmtcRrcState stateAt850 = EmtcRrcState::RRC_CONNECTED;
            uint16_t rntiAt850 = 999;
            std::size_t pagingAt400 = 0;
            std::size_t pagingAt850 = 999;
            uint64_t dlGrantsAt400 = 0;
            uint64_t dlGrantsAt850 = 999;

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1060,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                EmtcHelper::EnableEdrx(ueDev,
                                       MilliSeconds(600),
                                       MilliSeconds(150),
                                       MilliSeconds(150));
                helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                uint16_t oldRnti = ueDev->GetRrc()->GetRnti();

                auto stateCb = MakeBoundCallback(&OnRrcStateChange, &transitions);
                auto dlPagingCb = MakeBoundCallback(&OnDlChannelPagingTx, &dlPagings);
                ueDev->GetRrc()->TraceConnectWithoutContext("RrcStateChange", stateCb);
                helper->GetDlChannel()->TraceConnectWithoutContext("TxSigParams", dlPagingCb);
                simGuard.cleanups.push_back([ueDev, helper, stateCb, dlPagingCb]() {
                    ueDev->GetRrc()->TraceDisconnectWithoutContext("RrcStateChange", stateCb);
                    helper->GetDlChannel()->TraceDisconnectWithoutContext("TxSigParams", dlPagingCb);
                });

                // t=150 ms: RRC_IDLE + PTW [150..300 ms]; t=300 ms: EDRX_SLEEP [300..750 ms];
                // t=750 ms: next PTW [750..900 ms].
                Simulator::Schedule(MilliSeconds(400), [&, oldRnti]() {
                    inEdrxAt400 = ueDev->GetRrc()->GetPowerSavingModel()->IsInEdrxSleep();
                    enbDev->GetMac()->SetUeDlReachability(oldRnti, false);
                    enbDev->GetRrc()->SendDlDataToRnti(oldRnti, Create<Packet>(64));
                    pagingAt400 = dlPagings.size();
                    dlGrantsAt400 = enbDev->GetMac()->GetTotalDlGrants();
                });

                Simulator::Schedule(MilliSeconds(850), [&]() {
                    reachableAt850 = ueDev->GetRrc()->GetPowerSavingModel()->IsReachableForDl();
                    stateAt850 = ueDev->GetRrc()->GetState();
                    rntiAt850 = ueDev->GetRrc()->GetRnti();
                    pagingAt850 = dlPagings.size();
                    dlGrantsAt850 = enbDev->GetMac()->GetTotalDlGrants();
                });

                Simulator::Stop(MilliSeconds(880));
                Simulator::Run();
            }

            bool everConnectedAfter400 = false;
            for (const auto& tr : transitions)
            {
                if (tr.at >= MilliSeconds(400) && tr.newState == EmtcRrcState::RRC_CONNECTED)
                {
                    everConnectedAfter400 = true;
                }
            }

            NS_TEST_EXPECT_MSG_EQ(inEdrxAt400, true, "2b: UE must be in eDRX sleep at t=400 ms");
            NS_TEST_EXPECT_MSG_EQ(reachableAt850,
                                  true,
                                  "2b: UE must enter next eDRX PTW (reachable) by t=850 ms");
            NS_TEST_EXPECT_MSG_EQ(
                pagingAt850,
                pagingAt400,
                "2b: Local eDRX PTW wake-up must not call m_servingEnbMac->SetUeDlReachability to emit 0 ms Paging");
            NS_TEST_EXPECT_MSG_EQ(
                dlGrantsAt850,
                dlGrantsAt400,
                "2b: Local eDRX PTW wake-up must not flip eNB DL reachability out-of-band");
            NS_TEST_EXPECT_MSG_EQ(stateAt850,
                                  EmtcRrcState::RRC_IDLE,
                                  "2b: UE must stay in RRC_IDLE without out-of-band teleport");
            NS_TEST_EXPECT_MSG_EQ(rntiAt850, 0u, "2b: C-RNTI must stay released (0) in RRC_IDLE");
            NS_TEST_EXPECT_MSG_EQ(everConnectedAfter400,
                                  false,
                                  "2b: UE must not teleport to RRC_CONNECTED during eDRX cycle");
        }
    }

    /**
     * @brief Sub-test 3: Verify MT Paging reception in RRC_IDLE (with m_rnti == 0) triggers
     *        4-step OTA RACH (TS 36.331 Sec. 5.3.2 & 5.3.3) instead of 0 ms RRC_CONNECTED
     *        teleport, and fails cleanly without connecting when UL is blocked.
     */
    void VerifyPagingWakeupFromIdleUsesRachNotTeleport()
    {
        // Part 3a: Healthy UL+DL channel, explicit SendPaging(imsi, 0) in RRC_IDLE.
        {
            std::vector<RrcTransition> transitions;
            std::vector<UlSignalRecord> ulSignals;

            uint16_t oldRnti = 0;
            EmtcRrcState stateAt250 = EmtcRrcState::RRC_CONNECTED;
            uint16_t rntiAt250 = 999;
            uint64_t rachSuccessBefore = 0;
            uint32_t rachAttemptsBefore = 0;

            EmtcRrcState stateAt292 = EmtcRrcState::RRC_IDLE;
            uint16_t rntiAt292 = 999;
            uint64_t rachSuccessAt292 = 999;

            EmtcRrcState stateAt390 = EmtcRrcState::RRC_IDLE;
            uint16_t rntiAt390 = 0;
            uint16_t phyRntiAt390 = 0;
            uint64_t rachSuccessAt390 = 0;
            uint32_t rachAttemptsAt390 = 0;
            Time lastRachDelayAt390 = Seconds(0.0);

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1080,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                EmtcHelper::EnablePsm(ueDev, Seconds(2.0), Seconds(10.0), MilliSeconds(150));
                helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                oldRnti = ueDev->GetRrc()->GetRnti();
                uint64_t imsi = ueDev->GetImsi();

                auto stateCb = MakeBoundCallback(&OnRrcStateChange, &transitions);
                auto ulCb = MakeBoundCallback(&OnUlChannelTx, &ulSignals);
                ueDev->GetRrc()->TraceConnectWithoutContext("RrcStateChange", stateCb);
                helper->GetUlChannel()->TraceConnectWithoutContext("TxSigParams", ulCb);
                simGuard.cleanups.push_back([ueDev, helper, stateCb, ulCb]() {
                    ueDev->GetRrc()->TraceDisconnectWithoutContext("RrcStateChange", stateCb);
                    helper->GetUlChannel()->TraceDisconnectWithoutContext("TxSigParams", ulCb);
                });

                Simulator::Schedule(MilliSeconds(250), [&]() {
                    stateAt250 = ueDev->GetRrc()->GetState();
                    rntiAt250 = ueDev->GetRrc()->GetRnti();
                    rachSuccessBefore = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsBefore = ueDev->GetMac()->GetRachAttempts();
                });

                // Transmit OTA Paging addressed by IMSI only (rnti=0) at t=290 ms -> decoded ~291 ms.
                Simulator::Schedule(MilliSeconds(290), [enbDev, imsi]() {
                    enbDev->GetMac()->SendPaging(imsi, 0);
                });

                // Sample 1 ms after Paging decode (before ~15-20 ms 4-step RACH can complete).
                Simulator::Schedule(MilliSeconds(292), [&]() {
                    stateAt292 = ueDev->GetRrc()->GetState();
                    rntiAt292 = ueDev->GetRrc()->GetRnti();
                    rachSuccessAt292 = enbDev->GetMac()->GetRachSuccessCount();
                });

                Simulator::Schedule(MilliSeconds(390), [&]() {
                    stateAt390 = ueDev->GetRrc()->GetState();
                    rntiAt390 = ueDev->GetRrc()->GetRnti();
                    phyRntiAt390 = ueDev->GetPhy()->GetRnti();
                    rachSuccessAt390 = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsAt390 = ueDev->GetMac()->GetRachAttempts();
                    lastRachDelayAt390 = ueDev->GetRrc()->GetLastRachDelay();
                });

                Simulator::Stop(MilliSeconds(410));
                Simulator::Run();
            }

            uint32_t prachAfterPaging = 0;
            uint32_t msg3AfterPaging = 0;
            for (const auto& s : ulSignals)
            {
                if (s.at >= MilliSeconds(290))
                {
                    if (s.signalType == EmtcSignalType::UL_PRACH)
                    {
                        ++prachAfterPaging;
                    }
                    if (s.hasMsg3RrcReq)
                    {
                        ++msg3AfterPaging;
                    }
                }
            }

            bool sawDirectIdleToConnected = false;
            bool sawConnectingToConnected = false;
            for (const auto& tr : transitions)
            {
                if (tr.at >= MilliSeconds(290))
                {
                    if (tr.oldState == EmtcRrcState::RRC_IDLE &&
                        tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        sawDirectIdleToConnected = true;
                    }
                    if (tr.oldState == EmtcRrcState::RRC_CONNECTING &&
                        tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        sawConnectingToConnected = true;
                    }
                }
            }

            NS_TEST_EXPECT_MSG_EQ(stateAt250,
                                  EmtcRrcState::RRC_IDLE,
                                  "3a: UE must be in RRC_IDLE before Paging");
            NS_TEST_EXPECT_MSG_EQ(rntiAt250,
                                  0u,
                                  "3a: UE must hold C-RNTI 0 in RRC_IDLE before Paging");
            NS_TEST_EXPECT_MSG_EQ(
                stateAt292,
                EmtcRrcState::RRC_CONNECTING,
                "3a: Paging RX in RRC_IDLE must enter RRC_CONNECTING, not teleport to CONNECTED");
            NS_TEST_EXPECT_MSG_EQ(rntiAt292,
                                  0u,
                                  "3a: C-RNTI must stay 0 before Paging-triggered RACH completes");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAt292,
                                  rachSuccessBefore,
                                  "3a: RACH cannot complete within 1 ms of Paging RX");
            NS_TEST_EXPECT_MSG_EQ(stateAt390,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "3a: UE must enter RRC_CONNECTED after Paging-triggered RACH");
            NS_TEST_EXPECT_MSG_NE(rntiAt390, 0u, "3a: Paging RACH must assign a non-zero C-RNTI");
            NS_TEST_EXPECT_MSG_NE(rntiAt390,
                                  oldRnti,
                                  "3a: Paging RACH must allocate a fresh C-RNTI");
            NS_TEST_EXPECT_MSG_EQ(phyRntiAt390,
                                  rntiAt390,
                                  "3a: UE PHY RNTI must match new C-RNTI after Paging RACH");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAt390,
                                  rachSuccessBefore + 1,
                                  "3a: eNB must record 1 RACH completion for Paging wake-up");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(rachAttemptsAt390,
                                        rachAttemptsBefore + 1,
                                        "3a: UE MAC must perform RACH attempt after Paging");
            NS_TEST_EXPECT_MSG_GT(lastRachDelayAt390,
                                  Seconds(0.0),
                                  "3a: Paging wake-up RACH delay must be strictly positive");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(prachAfterPaging,
                                        1u,
                                        "3a: Paging RX must trigger OTA UL_PRACH transmission");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(msg3AfterPaging,
                                        1u,
                                        "3a: Paging RX must trigger OTA Msg3 RRC_CONN_REQUEST");
            NS_TEST_EXPECT_MSG_EQ(sawDirectIdleToConnected,
                                  false,
                                  "3a: Direct RRC_IDLE -> RRC_CONNECTED on Paging is forbidden");
            NS_TEST_EXPECT_MSG_EQ(sawConnectingToConnected,
                                  true,
                                  "3a: Paging wake-up must transition RRC_CONNECTING -> RRC_CONNECTED");
        }

        // Part 3b: Blocked UL channel during explicit Paging RX -> attempts RACH, never connects.
        {
            std::vector<RrcTransition> transitions;
            std::vector<UlSignalRecord> ulSignals;

            EmtcRrcState finalState = EmtcRrcState::RRC_CONNECTED;
            uint16_t finalRnti = 999;
            uint64_t rachSuccessAtEnd = 999;
            uint32_t rachAttemptsAtEnd = 0;

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1100,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                EmtcHelper::EnablePsm(ueDev, Seconds(5.0), Seconds(10.0), MilliSeconds(150));
                helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                uint64_t imsi = ueDev->GetImsi();

                auto stateCb = MakeBoundCallback(&OnRrcStateChange, &transitions);
                auto ulCb = MakeBoundCallback(&OnUlChannelTx, &ulSignals);
                ueDev->GetRrc()->TraceConnectWithoutContext("RrcStateChange", stateCb);
                helper->GetUlChannel()->TraceConnectWithoutContext("TxSigParams", ulCb);
                simGuard.cleanups.push_back([ueDev, helper, stateCb, ulCb]() {
                    ueDev->GetRrc()->TraceDisconnectWithoutContext("RrcStateChange", stateCb);
                    helper->GetUlChannel()->TraceDisconnectWithoutContext("TxSigParams", ulCb);
                });

                Simulator::Schedule(MilliSeconds(250), [enbDev]() {
                    enbDev->GetPhy()->GetUlSpectrumPhy()->SetExtraRxLossDb(150.0);
                });
                Simulator::Schedule(MilliSeconds(290), [enbDev, imsi]() {
                    enbDev->GetMac()->SendPaging(imsi, 0);
                });
                Simulator::Schedule(MilliSeconds(3450), [&]() {
                    finalState = ueDev->GetRrc()->GetState();
                    finalRnti = ueDev->GetRrc()->GetRnti();
                    rachSuccessAtEnd = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsAtEnd = ueDev->GetMac()->GetRachAttempts();
                });

                Simulator::Stop(MilliSeconds(3500));
                Simulator::Run();
            }

            bool sawConnectingAfter290 = false;
            bool everConnectedAfter290 = false;
            for (const auto& tr : transitions)
            {
                if (tr.at >= MilliSeconds(290))
                {
                    if (tr.newState == EmtcRrcState::RRC_CONNECTING)
                    {
                        sawConnectingAfter290 = true;
                    }
                    if (tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        everConnectedAfter290 = true;
                    }
                }
            }
            uint32_t ulPrachAfter290 = 0;
            for (const auto& s : ulSignals)
            {
                if (s.at >= MilliSeconds(290) && s.signalType == EmtcSignalType::UL_PRACH)
                {
                    ++ulPrachAfter290;
                }
            }

            NS_TEST_EXPECT_MSG_EQ(sawConnectingAfter290,
                                  true,
                                  "3b: Paging RX under UL outage must enter RRC_CONNECTING");
            NS_TEST_EXPECT_MSG_EQ(everConnectedAfter290,
                                  false,
                                  "3b: Paging RX must never reach RRC_CONNECTED under UL blockage");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(ulPrachAfter290,
                                        1u,
                                        "3b: UE must transmit OTA PRACH attempts upon Paging RX");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(rachAttemptsAtEnd,
                                        1u,
                                        "3b: UE MAC must record RACH attempts upon Paging RX");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAtEnd,
                                  0u,
                                  "3b: eNB must record 0 RACH completions under UL outage");
            NS_TEST_EXPECT_MSG_NE(finalState,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "3b: UE must not be RRC_CONNECTED after failed Paging RACH");
            NS_TEST_EXPECT_MSG_NE(finalState,
                                  EmtcRrcState::RRC_CONNECTING,
                                  "3b: UE must exit RRC_CONNECTING after RACH exhaustion");
            NS_TEST_EXPECT_MSG_EQ(finalRnti,
                                  0u,
                                  "3b: C-RNTI must stay 0 after failed Paging RACH");
        }
    }

    /**
     * @brief Sub-test 4: Verify periodic TAU on T3412 expiry performs real over-the-air radio
     *        signaling (RACH/RRC establishment + UL TX) consuming real TX time and energy,
     *        returns to PSM with C-RNTI released afterward, and cannot connect when UL is blocked.
     */
    void VerifyPeriodicTauOtaSignalingAndEnergy()
    {
        // Part 4a: Healthy channel: Connected -> IDLE (150 ms) -> PSM (350 ms) -> T3412 TAU
        //          (950 ms) -> OTA RACH + TX energy -> return to PSM (by 1500 ms).
        {
            std::vector<RrcTransition> transitions;
            std::vector<UlSignalRecord> ulSignals;

            EmtcRrcState stateBeforeTau = EmtcRrcState::RRC_CONNECTED;
            uint16_t rntiBeforeTau = 999;
            bool isInPsmBeforeTau = false;
            double txTimeBeforeTau = 0.0;
            uint64_t rachSuccessBeforeTau = 0;
            uint32_t rachAttemptsBeforeTau = 0;

            double txTimeAfterTau = 0.0;
            uint64_t rachSuccessAfterTau = 0;
            uint32_t rachAttemptsAfterTau = 0;

            EmtcRrcState statePostTauPsm = EmtcRrcState::RRC_CONNECTED;
            uint16_t rntiPostTauPsm = 999;
            bool isInPsmPostTau = false;

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1120,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                // Inactivity=150 ms -> IDLE at 150 ms; T3324=200 ms -> PSM at 350 ms;
                // T3412=800 ms -> periodic TAU at 150 + 800 = 950 ms.
                EmtcHelper::EnablePsm(ueDev,
                                      MilliSeconds(200),
                                      MilliSeconds(800),
                                      MilliSeconds(150));
                helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

                auto stateCb = MakeBoundCallback(&OnRrcStateChange, &transitions);
                auto ulCb = MakeBoundCallback(&OnUlChannelTx, &ulSignals);
                ueDev->GetRrc()->TraceConnectWithoutContext("RrcStateChange", stateCb);
                helper->GetUlChannel()->TraceConnectWithoutContext("TxSigParams", ulCb);
                simGuard.cleanups.push_back([ueDev, helper, stateCb, ulCb]() {
                    ueDev->GetRrc()->TraceDisconnectWithoutContext("RrcStateChange", stateCb);
                    helper->GetUlChannel()->TraceDisconnectWithoutContext("TxSigParams", ulCb);
                });

                Simulator::Schedule(MilliSeconds(850), [&]() {
                    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
                    stateBeforeTau = ueDev->GetRrc()->GetState();
                    rntiBeforeTau = ueDev->GetRrc()->GetRnti();
                    isInPsmBeforeTau = ps->IsInPsm();
                    txTimeBeforeTau =
                        ps->GetEnergySummary()
                            .timeInStateSec[static_cast<std::size_t>(EmtcPowerState::TX)];
                    rachSuccessBeforeTau = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsBeforeTau = ueDev->GetMac()->GetRachAttempts();
                });

                Simulator::Schedule(MilliSeconds(1150), [&]() {
                    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
                    txTimeAfterTau =
                        ps->GetEnergySummary()
                            .timeInStateSec[static_cast<std::size_t>(EmtcPowerState::TX)];
                    rachSuccessAfterTau = enbDev->GetMac()->GetRachSuccessCount();
                    rachAttemptsAfterTau = ueDev->GetMac()->GetRachAttempts();
                });

                Simulator::Schedule(MilliSeconds(1500), [&]() {
                    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
                    statePostTauPsm = ueDev->GetRrc()->GetState();
                    rntiPostTauPsm = ueDev->GetRrc()->GetRnti();
                    isInPsmPostTau = ps->IsInPsm();
                });

                Simulator::Stop(MilliSeconds(1520));
                Simulator::Run();
            }

            uint32_t ulPrachInTau = 0;
            uint32_t ulPuschInTau = 0;
            for (const auto& s : ulSignals)
            {
                if (s.at >= MilliSeconds(949) && s.at <= MilliSeconds(1150))
                {
                    if (s.signalType == EmtcSignalType::UL_PRACH)
                    {
                        ++ulPrachInTau;
                    }
                    if (s.signalType == EmtcSignalType::UL_PUSCH)
                    {
                        ++ulPuschInTau;
                    }
                }
            }

            bool sawConnectingInTau = false;
            bool sawConnectedInTau = false;
            bool sawDirectTeleportInTau = false;
            for (const auto& tr : transitions)
            {
                if (tr.at >= MilliSeconds(949) && tr.at <= MilliSeconds(1150))
                {
                    if (tr.newState == EmtcRrcState::RRC_CONNECTING)
                    {
                        sawConnectingInTau = true;
                    }
                    if (tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        sawConnectedInTau = true;
                        if (tr.oldState == EmtcRrcState::RRC_PSM ||
                            tr.oldState == EmtcRrcState::RRC_IDLE)
                        {
                            sawDirectTeleportInTau = true;
                        }
                    }
                }
            }

            const double deltaTxTimeSec = txTimeAfterTau - txTimeBeforeTau;

            NS_TEST_EXPECT_MSG_EQ(stateBeforeTau,
                                  EmtcRrcState::RRC_PSM,
                                  "4a: UE must be in RRC_PSM before T3412 expiry");
            NS_TEST_EXPECT_MSG_EQ(rntiBeforeTau, 0u, "4a: C-RNTI must be 0 in RRC_PSM before TAU");
            NS_TEST_EXPECT_MSG_EQ(isInPsmBeforeTau,
                                  true,
                                  "4a: Power model must be in PSM_SLEEP before T3412 expiry");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                ulPrachInTau,
                1u,
                "4a: Periodic TAU on T3412 expiry must transmit OTA Msg1 UL_PRACH");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                ulPuschInTau,
                1u,
                "4a: Periodic TAU on T3412 expiry must transmit OTA UL_PUSCH (Msg3/TAU)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                rachSuccessAfterTau,
                rachSuccessBeforeTau + 1,
                "4a: Periodic TAU must complete OTA RACH/RRC establishment at eNB");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                rachAttemptsAfterTau,
                rachAttemptsBeforeTau + 1,
                "4a: Periodic TAU must execute UE MAC RACH attempt");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                deltaTxTimeSec,
                0.001,
                "4a: Periodic TAU must consume real UL TX radio time and TX energy (>= 1 ms)");
            NS_TEST_EXPECT_MSG_EQ(sawConnectingInTau,
                                  true,
                                  "4a: Periodic TAU must enter RRC_CONNECTING");
            NS_TEST_EXPECT_MSG_EQ(sawConnectedInTau,
                                  true,
                                  "4a: Periodic TAU must establish RRC_CONNECTED via RACH");
            NS_TEST_EXPECT_MSG_EQ(
                sawDirectTeleportInTau,
                false,
                "4a: Periodic TAU must not teleport directly from PSM/IDLE to RRC_CONNECTED");
            NS_TEST_EXPECT_MSG_EQ(statePostTauPsm,
                                  EmtcRrcState::RRC_PSM,
                                  "4a: UE must return to RRC_PSM after TAU + inactivity + T3324");
            NS_TEST_EXPECT_MSG_EQ(isInPsmPostTau,
                                  true,
                                  "4a: Power model must re-enter PSM_SLEEP after TAU cycle");
            NS_TEST_EXPECT_MSG_EQ(rntiPostTauPsm,
                                  0u,
                                  "4a: UE must release C-RNTI again upon returning to PSM after TAU");
        }

        // Part 4b: Blocked UL channel during T3412 TAU expiry -> attempts PRACH & consumes TX
        //          energy, but never teleports to RRC_CONNECTED.
        {
            std::vector<RrcTransition> transitions;
            std::vector<UlSignalRecord> ulSignals;

            double txTimeBeforeTau = 0.0;
            double txTimeAfterTau = 0.0;
            uint64_t rachSuccessBeforeTau = 0;
            uint64_t rachSuccessAfterTau = 999;
            uint16_t rntiAtEnd = 999;

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1140,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                EmtcHelper::EnablePsm(ueDev,
                                      MilliSeconds(200),
                                      MilliSeconds(800),
                                      MilliSeconds(150));
                helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

                auto stateCb = MakeBoundCallback(&OnRrcStateChange, &transitions);
                auto ulCb = MakeBoundCallback(&OnUlChannelTx, &ulSignals);
                ueDev->GetRrc()->TraceConnectWithoutContext("RrcStateChange", stateCb);
                helper->GetUlChannel()->TraceConnectWithoutContext("TxSigParams", ulCb);
                simGuard.cleanups.push_back([ueDev, helper, stateCb, ulCb]() {
                    ueDev->GetRrc()->TraceDisconnectWithoutContext("RrcStateChange", stateCb);
                    helper->GetUlChannel()->TraceDisconnectWithoutContext("TxSigParams", ulCb);
                });

                Simulator::Schedule(MilliSeconds(850), [&]() {
                    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
                    enbDev->GetPhy()->GetUlSpectrumPhy()->SetExtraRxLossDb(150.0);
                    txTimeBeforeTau =
                        ps->GetEnergySummary()
                            .timeInStateSec[static_cast<std::size_t>(EmtcPowerState::TX)];
                    rachSuccessBeforeTau = enbDev->GetMac()->GetRachSuccessCount();
                });

                Simulator::Schedule(MilliSeconds(1330), [&]() {
                    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
                    txTimeAfterTau =
                        ps->GetEnergySummary()
                            .timeInStateSec[static_cast<std::size_t>(EmtcPowerState::TX)];
                    rachSuccessAfterTau = enbDev->GetMac()->GetRachSuccessCount();
                    rntiAtEnd = ueDev->GetRrc()->GetRnti();
                });

                Simulator::Stop(MilliSeconds(1350));
                Simulator::Run();
            }

            uint32_t ulPrachAfterTau = 0;
            for (const auto& s : ulSignals)
            {
                if (s.at >= MilliSeconds(949) && s.signalType == EmtcSignalType::UL_PRACH)
                {
                    ++ulPrachAfterTau;
                }
            }
            bool sawConnectingAfterTau = false;
            bool everConnectedAfterTau = false;
            for (const auto& tr : transitions)
            {
                if (tr.at >= MilliSeconds(949))
                {
                    if (tr.newState == EmtcRrcState::RRC_CONNECTING)
                    {
                        sawConnectingAfterTau = true;
                    }
                    if (tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        everConnectedAfterTau = true;
                    }
                }
            }

            NS_TEST_EXPECT_MSG_GT_OR_EQ(ulPrachAfterTau,
                                        1u,
                                        "4b: Blocked-UL TAU must still transmit OTA PRACH attempts");
            NS_TEST_EXPECT_MSG_GT(txTimeAfterTau,
                                  txTimeBeforeTau,
                                  "4b: Blocked-UL TAU PRACH attempts must consume real TX energy");
            NS_TEST_EXPECT_MSG_EQ(sawConnectingAfterTau,
                                  true,
                                  "4b: Blocked-UL TAU must enter RRC_CONNECTING");
            NS_TEST_EXPECT_MSG_EQ(everConnectedAfterTau,
                                  false,
                                  "4b: Blocked-UL TAU must never teleport to RRC_CONNECTED");
            NS_TEST_EXPECT_MSG_EQ(rachSuccessAfterTau,
                                  rachSuccessBeforeTau,
                                  "4b: eNB must record 0 RACH completions under UL outage");
            NS_TEST_EXPECT_MSG_EQ(rntiAtEnd, 0u, "4b: C-RNTI must stay 0 during blocked-UL TAU");
        }
    }

    /**
     * @brief Sub-test 5: Verify 3GPP TS 24.301 T3412/T3324 concurrency: both timers start on
     *        entering RRC_IDLE so T3412 <= T3324 never waits an extra T3412 after T3324, and
     *        full-stack OTA TAU executes on T3412 expiry both when T3412 < T3324 and T3412 == T3324.
     */
    void VerifyT3412LessOrEqualT3324NoExtraWait()
    {
        // Part 5a: Standalone EmtcPowerSavingModel with T3412 == T3324.
        // Inactivity=100 ms -> IDLE at 100 ms; T3324=300 ms, T3412=300 ms -> TAU at 400 ms
        // (NOT 100 + 300 + 300 = 700 ms).
        {
            std::vector<Time> tauTimes;
            {
                Ptr<EmtcPowerSavingModel> psModel = CreateObject<EmtcPowerSavingModel>();
                SimGuard simGuard;
                simGuard.toDispose.push_back(psModel);

                psModel->SetPsmEnabled(true);
                psModel->SetInactivityTimer(MilliSeconds(100));
                psModel->SetT3324(MilliSeconds(300));
                psModel->SetT3412(MilliSeconds(300));
                psModel->SetTauWakeupCallback(MakeBoundCallback(
                    +[](std::vector<Time>* out) { out->push_back(Simulator::Now()); },
                    &tauTimes));
                psModel->EnterConnected();

                Simulator::Stop(MilliSeconds(900));
                Simulator::Run();
            }

            NS_TEST_ASSERT_MSG_GT_OR_EQ(tauTimes.size(),
                                        1u,
                                        "5a: T3412 == T3324 must fire periodic TAU callback");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                tauTimes[0].GetSeconds(),
                0.400,
                0.002,
                "5a: When T3412 == T3324 (300 ms), T3412 must expire at t_idle + T3412 (0.4 s), "
                "not wait an extra T3412 (0.7 s)");
        }

        // Part 5b: Standalone EmtcPowerSavingModel with T3412 < T3324.
        // Inactivity=100 ms -> IDLE at 100 ms; T3324=500 ms, T3412=250 ms -> TAU at 350 ms
        // (BEFORE T3324 at 600 ms, and NOT 850 ms), without entering PSM first.
        {
            std::vector<Time> tauTimes;
            bool enteredPsmBeforeFirstTau = false;
            {
                Ptr<EmtcPowerSavingModel> psModel = CreateObject<EmtcPowerSavingModel>();
                SimGuard simGuard;
                simGuard.toDispose.push_back(psModel);

                psModel->SetPsmEnabled(true);
                psModel->SetInactivityTimer(MilliSeconds(100));
                psModel->SetT3324(MilliSeconds(500));
                psModel->SetT3412(MilliSeconds(250));
                psModel->SetTauWakeupCallback(MakeBoundCallback(
                    +[](std::vector<Time>* out) { out->push_back(Simulator::Now()); },
                    &tauTimes));

                auto psStateCb = MakeBoundCallback(
                    +[](const std::vector<Time>* taus,
                        bool* psmBeforeTau,
                        uint8_t /*oldS*/,
                        uint8_t newS,
                        double /*energyJ*/) {
                        if (static_cast<EmtcPowerState>(newS) == EmtcPowerState::PSM_SLEEP &&
                            taus->empty())
                        {
                            *psmBeforeTau = true;
                        }
                    },
                    &tauTimes,
                    &enteredPsmBeforeFirstTau);
                psModel->TraceConnectWithoutContext("PowerStateChange", psStateCb);
                simGuard.cleanups.push_back([psModel, psStateCb]() {
                    psModel->TraceDisconnectWithoutContext("PowerStateChange", psStateCb);
                });

                psModel->EnterConnected();

                Simulator::Stop(MilliSeconds(1000));
                Simulator::Run();
            }

            NS_TEST_ASSERT_MSG_GT_OR_EQ(tauTimes.size(),
                                        1u,
                                        "5b: T3412 < T3324 must fire periodic TAU callback");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                tauTimes[0].GetSeconds(),
                0.350,
                0.002,
                "5b: When T3412 (250 ms) < T3324 (500 ms), T3412 must expire at t_idle + T3412 "
                "(0.35 s), not wait for T3324 or an extra T3412");
            NS_TEST_EXPECT_MSG_EQ(
                enteredPsmBeforeFirstTau,
                false,
                "5b: When T3412 < T3324, UE must trigger TAU before T3324 puts it into PSM");
        }

        // Part 5c: Standalone EmtcPowerSavingModel regression check for T3412 > T3324.
        // Inactivity=100 ms -> IDLE at 100 ms; T3324=200 ms -> PSM at 300 ms;
        // T3412=700 ms -> TAU at 800 ms.
        {
            std::vector<Time> tauTimes;
            bool inPsmAt500 = false;
            {
                Ptr<EmtcPowerSavingModel> psModel = CreateObject<EmtcPowerSavingModel>();
                SimGuard simGuard;
                simGuard.toDispose.push_back(psModel);

                psModel->SetPsmEnabled(true);
                psModel->SetInactivityTimer(MilliSeconds(100));
                psModel->SetT3324(MilliSeconds(200));
                psModel->SetT3412(MilliSeconds(700));
                psModel->SetTauWakeupCallback(MakeBoundCallback(
                    +[](std::vector<Time>* out) { out->push_back(Simulator::Now()); },
                    &tauTimes));
                psModel->EnterConnected();

                Simulator::Schedule(MilliSeconds(500), [&]() { inPsmAt500 = psModel->IsInPsm(); });

                Simulator::Stop(MilliSeconds(1000));
                Simulator::Run();
            }

            NS_TEST_EXPECT_MSG_EQ(inPsmAt500,
                                  true,
                                  "5c: When T3412 > T3324, UE must sleep in PSM between T3324 and T3412");
            NS_TEST_ASSERT_MSG_GT_OR_EQ(tauTimes.size(),
                                        1u,
                                        "5c: T3412 > T3324 must fire periodic TAU callback");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                tauTimes[0].GetSeconds(),
                0.800,
                0.002,
                "5c: When T3412 (700 ms) > T3324 (200 ms), T3412 must expire at t_idle + T3412 (0.8 s)");
        }

        // Part 5d: Full-stack UE+eNB with T3412 < T3324 (T3412=250 ms, T3324=500 ms, Inactivity=100 ms).
        // T3412 expires at t=350 ms while UE is in RRC_IDLE (before T3324 at 600 ms) and must
        // execute real OTA TAU RACH + TX energy within [349 ms, 480 ms].
        {
            std::vector<RrcTransition> transitions;
            std::vector<UlSignalRecord> ulSignals;

            EmtcRrcState stateAt300 = EmtcRrcState::RRC_CONNECTED;
            uint16_t rntiAt300 = 999;
            bool inPsmAt300 = true;
            double txTimeAt300 = 0.0;
            uint64_t rachSuccessAt300 = 0;

            double txTimeAt480 = 0.0;
            uint64_t rachSuccessAt480 = 0;

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1160,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                EmtcHelper::EnablePsm(ueDev,
                                      MilliSeconds(500),
                                      MilliSeconds(250),
                                      MilliSeconds(100));
                helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

                auto stateCb = MakeBoundCallback(&OnRrcStateChange, &transitions);
                auto ulCb = MakeBoundCallback(&OnUlChannelTx, &ulSignals);
                ueDev->GetRrc()->TraceConnectWithoutContext("RrcStateChange", stateCb);
                helper->GetUlChannel()->TraceConnectWithoutContext("TxSigParams", ulCb);
                simGuard.cleanups.push_back([ueDev, helper, stateCb, ulCb]() {
                    ueDev->GetRrc()->TraceDisconnectWithoutContext("RrcStateChange", stateCb);
                    helper->GetUlChannel()->TraceDisconnectWithoutContext("TxSigParams", ulCb);
                });

                Simulator::Schedule(MilliSeconds(300), [&]() {
                    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
                    stateAt300 = ueDev->GetRrc()->GetState();
                    rntiAt300 = ueDev->GetRrc()->GetRnti();
                    inPsmAt300 = ps->IsInPsm();
                    txTimeAt300 =
                        ps->GetEnergySummary()
                            .timeInStateSec[static_cast<std::size_t>(EmtcPowerState::TX)];
                    rachSuccessAt300 = enbDev->GetMac()->GetRachSuccessCount();
                });

                Simulator::Schedule(MilliSeconds(480), [&]() {
                    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
                    txTimeAt480 =
                        ps->GetEnergySummary()
                            .timeInStateSec[static_cast<std::size_t>(EmtcPowerState::TX)];
                    rachSuccessAt480 = enbDev->GetMac()->GetRachSuccessCount();
                });

                Simulator::Stop(MilliSeconds(500));
                Simulator::Run();
            }

            uint32_t ulPrachInWindow = 0;
            for (const auto& s : ulSignals)
            {
                if (s.at >= MilliSeconds(349) && s.at <= MilliSeconds(480) &&
                    s.signalType == EmtcSignalType::UL_PRACH)
                {
                    ++ulPrachInWindow;
                }
            }
            bool sawConnecting = false;
            bool sawConnected = false;
            for (const auto& tr : transitions)
            {
                if (tr.at >= MilliSeconds(349) && tr.at <= MilliSeconds(480))
                {
                    if (tr.newState == EmtcRrcState::RRC_CONNECTING)
                    {
                        sawConnecting = true;
                    }
                    if (tr.newState == EmtcRrcState::RRC_CONNECTED)
                    {
                        sawConnected = true;
                    }
                }
            }

            NS_TEST_EXPECT_MSG_EQ(stateAt300,
                                  EmtcRrcState::RRC_IDLE,
                                  "5d: UE must be in RRC_IDLE at t=300 ms before T3412=250 ms");
            NS_TEST_EXPECT_MSG_EQ(rntiAt300, 0u, "5d: C-RNTI must be 0 in RRC_IDLE");
            NS_TEST_EXPECT_MSG_EQ(inPsmAt300,
                                  false,
                                  "5d: UE must not be in PSM at t=300 ms (T3324=500 ms)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                ulPrachInWindow,
                1u,
                "5d: Full-stack T3412 < T3324 must transmit OTA UL_PRACH at t_idle + T3412 (350 ms)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                rachSuccessAt480,
                rachSuccessAt300 + 1,
                "5d: Full-stack T3412 < T3324 must complete OTA TAU RACH before T3324");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                txTimeAt480 - txTimeAt300,
                0.001,
                "5d: Full-stack T3412 < T3324 TAU must consume real UL TX time/energy");
            NS_TEST_EXPECT_MSG_EQ(sawConnecting,
                                  true,
                                  "5d: Full-stack T3412 < T3324 TAU must enter RRC_CONNECTING");
            NS_TEST_EXPECT_MSG_EQ(sawConnected,
                                  true,
                                  "5d: Full-stack T3412 < T3324 TAU must establish RRC_CONNECTED");
        }

        // Part 5e: Full-stack UE+eNB with T3412 == T3324 (T3412=300 ms, T3324=300 ms, Inactivity=100 ms).
        // T3412 expires at t=400 ms (NOT 700 ms) and executes real OTA TAU within [399 ms, 550 ms].
        {
            std::vector<UlSignalRecord> ulSignals;
            double txTimeAt350 = 0.0;
            uint64_t rachSuccessAt350 = 0;
            double txTimeAt550 = 0.0;
            uint64_t rachSuccessAt550 = 0;

            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<EmtcHelper> helper;
                Ptr<EmtcEnbNetDevice> enbDev;
                Ptr<EmtcUeNetDevice> ueDev;
                SimGuard simGuard;

                BuildSingleUeCell(1180,
                                  enbDev,
                                  ueDev,
                                  helper,
                                  enbNodes,
                                  ueNodes,
                                  enbDevs,
                                  ueDevs);

                EmtcHelper::EnablePsm(ueDev,
                                      MilliSeconds(300),
                                      MilliSeconds(300),
                                      MilliSeconds(100));
                helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);

                auto ulCb = MakeBoundCallback(&OnUlChannelTx, &ulSignals);
                helper->GetUlChannel()->TraceConnectWithoutContext("TxSigParams", ulCb);
                simGuard.cleanups.push_back([helper, ulCb]() {
                    helper->GetUlChannel()->TraceDisconnectWithoutContext("TxSigParams", ulCb);
                });

                Simulator::Schedule(MilliSeconds(350), [&]() {
                    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
                    txTimeAt350 =
                        ps->GetEnergySummary()
                            .timeInStateSec[static_cast<std::size_t>(EmtcPowerState::TX)];
                    rachSuccessAt350 = enbDev->GetMac()->GetRachSuccessCount();
                });

                Simulator::Schedule(MilliSeconds(550), [&]() {
                    auto ps = ueDev->GetRrc()->GetPowerSavingModel();
                    txTimeAt550 =
                        ps->GetEnergySummary()
                            .timeInStateSec[static_cast<std::size_t>(EmtcPowerState::TX)];
                    rachSuccessAt550 = enbDev->GetMac()->GetRachSuccessCount();
                });

                Simulator::Stop(MilliSeconds(570));
                Simulator::Run();
            }

            uint32_t ulPrachInWindow = 0;
            for (const auto& s : ulSignals)
            {
                if (s.at >= MilliSeconds(399) && s.at <= MilliSeconds(550) &&
                    s.signalType == EmtcSignalType::UL_PRACH)
                {
                    ++ulPrachInWindow;
                }
            }

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                ulPrachInWindow,
                1u,
                "5e: Full-stack T3412 == T3324 must transmit OTA UL_PRACH at 400 ms (not 700 ms)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                rachSuccessAt550,
                rachSuccessAt350 + 1,
                "5e: Full-stack T3412 == T3324 must complete OTA TAU RACH by 550 ms");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                txTimeAt550 - txTimeAt350,
                0.001,
                "5e: Full-stack T3412 == T3324 TAU must consume real UL TX time/energy");
        }
    }

    /**
     * @brief Verify TS 36.331 Sec. 5.3.8.3 RLC reset on RRC release so post-IDLE/RACH DL SDUs
     *        from a fresh eNB dlRlc (m_nextSduId=1) are not dropped as stale duplicates.
     */
    void VerifyPostIdleRachDlRlcReset()
    {
        uint64_t dlRxPreIdle = 0;
        EmtcRrcState stateIdle = EmtcRrcState::RRC_CONNECTED;
        EmtcRrcState statePostWakeup = EmtcRrcState::RRC_IDLE;
        uint16_t postWakeupRnti = 0;
        uint64_t dlRxPostWakeup = 0;
        uint64_t dupDropsPostWakeup = 999;

        {
            NodeContainer enbNodes;
            NodeContainer ueNodes;
            NetDeviceContainer enbDevs;
            NetDeviceContainer ueDevs;
            Ptr<EmtcHelper> helper;
            Ptr<EmtcEnbNetDevice> enbDev;
            Ptr<EmtcUeNetDevice> ueDev;
            SimGuard simGuard;

            BuildSingleUeCell(1190,
                              enbDev,
                              ueDev,
                              helper,
                              enbNodes,
                              ueNodes,
                              enbDevs,
                              ueDevs);

            EmtcHelper::EnablePsm(ueDev, Seconds(2.0), Seconds(10.0), MilliSeconds(150));
            helper->Attach(ueDevs, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
            const uint16_t initialRnti = ueDev->GetRrc()->GetRnti();
            const uint64_t imsi = ueDev->GetImsi();

            // Deliver 2 DL packets while RRC_CONNECTED (populates UE m_dlRlc sduIds 1 and 2).
            Simulator::Schedule(MilliSeconds(10), [enbDev, initialRnti]() {
                enbDev->GetRrc()->SendDlDataToRnti(initialRnti, Create<Packet>(32));
            });
            Simulator::Schedule(MilliSeconds(35), [enbDev, initialRnti]() {
                enbDev->GetRrc()->SendDlDataToRnti(initialRnti, Create<Packet>(32));
            });

            // Wait for both DL packets to arrive and inactivity timer (150 ms) to enter RRC_IDLE.
            Simulator::Schedule(MilliSeconds(350), [&]() {
                dlRxPreIdle = ueDev->GetRrc()->GetDlRlc()->GetRxSduCount();
                stateIdle = ueDev->GetRrc()->GetState();
            });

            // Wake UE from RRC_IDLE via OTA Paging + 4-step RACH (eNB creates fresh dlRlc sduId=1).
            Simulator::Schedule(MilliSeconds(380), [enbDev, imsi]() {
                enbDev->GetMac()->SendPaging(imsi, 0);
            });

            // Send 2 fresh DL packets after OTA RACH reconnect.
            Simulator::Schedule(MilliSeconds(500), [enbDev, ueDev]() {
                uint16_t rnti = ueDev->GetRrc()->GetRnti();
                if (rnti != 0)
                {
                    enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(32));
                }
            });
            Simulator::Schedule(MilliSeconds(530), [enbDev, ueDev]() {
                uint16_t rnti = ueDev->GetRrc()->GetRnti();
                if (rnti != 0)
                {
                    enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(32));
                }
            });

            Simulator::Schedule(MilliSeconds(620), [&]() {
                statePostWakeup = ueDev->GetRrc()->GetState();
                postWakeupRnti = ueDev->GetRrc()->GetRnti();
                dlRxPostWakeup = ueDev->GetRrc()->GetDlRlc()->GetRxSduCount();
                dupDropsPostWakeup = ueDev->GetRrc()->GetDlRlc()->GetDuplicateRxDropCount();
            });

            Simulator::Stop(MilliSeconds(640));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(dlRxPreIdle,
                              2u,
                              "6: Both pre-IDLE DL SDUs must be delivered before RRC release");
        NS_TEST_EXPECT_MSG_EQ(stateIdle,
                              EmtcRrcState::RRC_IDLE,
                              "6: UE must enter RRC_IDLE after inactivity timeout");
        NS_TEST_EXPECT_MSG_EQ(statePostWakeup,
                              EmtcRrcState::RRC_CONNECTED,
                              "6: UE must reconnect via OTA RACH after paging");
        NS_TEST_EXPECT_MSG_NE(postWakeupRnti,
                              0u,
                              "6: UE must hold a valid C-RNTI after OTA RACH wakeup");
        NS_TEST_EXPECT_MSG_EQ(
            dlRxPostWakeup,
            4u,
            "6: Both post-IDLE DL SDUs must be delivered (UE dlRlc reset on RRC release)");
        NS_TEST_EXPECT_MSG_EQ(
            dupDropsPostWakeup,
            0u,
            "6: Fresh post-wakeup DL SDUs must not be dropped as stale duplicates");
    }

    void DoRun() override
    {
        VerifyRntiReleaseOnIdleAndPsmAndMoRachWakeup();
        VerifyNoOutOfBandEnbBackdoorUnderRadioBlockage();
        VerifyPagingWakeupFromIdleUsesRachNotTeleport();
        VerifyPeriodicTauOtaSignalingAndEnergy();
        VerifyT3412LessOrEqualT3324NoExtraWait();
        VerifyPostIdleRachDlRlcReset();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.213 Sec. 7.1.7.1 / Table 7.1.7.1-1 / Table 7.1.7.2.1-1 and
 *        TS 36.306 Sec. 4.1 (Cat-M2) 1-narrowband DL PDSCH category tagging and BLER evaluation.
 *
 * Ensures that a Cat-M2 UE scheduled on 1 narrowband (<= 6 PRBs, e.g., in a 1.4 MHz / 6-PRB
 * carrier or a 1-NB allocation) is not mislabeled as Cat-M1 (which previously clamped DL MCS
 * 16..24 down to Cat-M1 max MCS 15 at 11.2 dB instead of up to 22.0 dB for MCS 24, creating up
 * to a 10.8 dB BLER threshold error).
 */
class EmtcCatM2SingleNarrowbandDlBlerTestCase : public TestCase
{
  public:
    EmtcCatM2SingleNarrowbandDlBlerTestCase()
        : TestCase("eMTC Cat-M2 1-narrowband DL PDSCH category propagation and 64QAM BLER accuracy")
    {
    }

  private:
    static constexpr double kDlFreqHz = 1.8e9;     ///< Downlink carrier frequency (Hz)
    static constexpr double kUlFreqHz = 1.71e9;    ///< Uplink carrier frequency (Hz)
    static constexpr double kEnbTxDbm = 43.0;      ///< eNB rated carrier TX power (dBm)
    static constexpr double kEnbNfDb = 5.0;        ///< eNB noise figure (dB)
    static constexpr double kUeTxDbm = 23.0;       ///< UE TX power (dBm)
    static constexpr double kUeNfDb = 7.0;         ///< UE receiver noise figure (dB)
    static constexpr uint16_t kCellId = 1;         ///< Serving cell ID
    static constexpr uint16_t kRnti = 7;           ///< UE C-RNTI

    /**
     * @brief Captured over-the-air DL PDSCH signal metadata from a passive DL SpectrumPhy probe.
     */
    struct CapturedDlPdschSignal
    {
        uint64_t logicalSubframe{0};                    ///< Scheduled eNB logical subframe
        uint16_t rnti{0};                               ///< Target UE RNTI
        uint8_t harqProcessId{0};                       ///< HARQ process ID
        bool ndi{true};                                 ///< New Data Indicator
        uint8_t mcs{0};                                 ///< Signaled MCS index
        uint16_t tbsBytes{0};                           ///< Transport block size in bytes
        std::size_t numPrbs{0};                         ///< Number of active PRBs
        EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1}; ///< Emitted signal UE category
    };

    /**
     * @brief Captured UE PHY DL PDSCH decoding result from DlDataRxCallback or DlPhyRx trace.
     */
    struct CapturedDlDecode
    {
        uint8_t harqProcessId{0};  ///< HARQ process ID (0 for trace-only records)
        uint8_t mcs{0};            ///< Decoded MCS index (0 for callback-only records)
        uint16_t repetitions{1};   ///< Repetition bundle size
        double combinedSinrDb{0.0}; ///< Combined SINR in dB
        double bler{0.0};          ///< Evaluated BLER
        bool decodedOk{false};     ///< True if CRC decode succeeded
    };

    /**
     * @brief Compute deterministic DL propagation loss (dB) producing an exact target SINR (dB).
     *
     * @param systemPrbs System carrier bandwidth in PRBs.
     * @param targetSinrDb Desired per-subframe DL SINR in dB at UE receiver.
     * @return Required channel pathloss in dB (assuming 0 dBi TX/RX antenna gains).
     */
    static double ComputeLossDbForTargetDlSinr(uint16_t systemPrbs, double targetSinrDb)
    {
        const double txPsdDbmPerHz =
            kEnbTxDbm -
            10.0 * std::log10(static_cast<double>(systemPrbs) * EMTC_PRB_BANDWIDTH_HZ);
        const double noisePsdDbmPerHz = EMTC_THERMAL_NOISE_DBM_PER_HZ + kUeNfDb;
        return txPsdDbmPerHz - noisePsdDbmPerHz - targetSinrDb;
    }

    /**
     * @brief Deterministic PHY-level eNB-UE rig with passive DL spectrum probe and RAII teardown.
     */
    struct CatM2DlPhyRig
    {
        uint16_t systemPrbs{6};                              ///< System carrier bandwidth in PRBs
        Ptr<Node> enbNode;                                   ///< eNB node
        Ptr<Node> ueNode;                                    ///< UE node
        Ptr<MultiModelSpectrumChannel> dlCh;                 ///< Downlink spectrum channel
        Ptr<MultiModelSpectrumChannel> ulCh;                 ///< Uplink spectrum channel
        Ptr<MatrixPropagationLossModel> dlLoss;              ///< Deterministic DL pathloss model
        Ptr<MatrixPropagationLossModel> ulLoss;              ///< Deterministic UL pathloss model
        Ptr<EmtcSpectrumPhy> enbDlSpec;                      ///< eNB DL SpectrumPhy
        Ptr<EmtcSpectrumPhy> enbUlSpec;                      ///< eNB UL SpectrumPhy
        Ptr<EmtcSpectrumPhy> ueDlSpec;                       ///< UE DL SpectrumPhy
        Ptr<EmtcSpectrumPhy> ueUlSpec;                       ///< UE UL SpectrumPhy
        Ptr<EmtcSpectrumPhy> dlProbeSpec;                    ///< Passive DL spectrum probe
        Ptr<EmtcEnbPhy> enbPhy;                              ///< eNB PHY
        Ptr<EmtcUePhy> uePhy;                                ///< UE PHY
        Ptr<EmtcHarqEntity> enbDlHarq;                       ///< eNB TX DL HARQ entity
        Ptr<EmtcHarqEntity> ueDlHarq;                        ///< UE RX DL HARQ entity
        Ptr<EmtcRrScheduler> scheduler;                      ///< eNB RR scheduler
        std::map<uint16_t, EmtcSchedulerUeInfo> schedUes;    ///< Scheduler UE context map
        Callback<void, uint16_t, uint16_t, uint8_t, uint16_t, double, double, bool>
            dlPhyTraceCb;                                    ///< Bound DlPhyRx trace callback
        bool traceConnected{false};                          ///< True while DlPhyRx is connected

        /**
         * @brief Construct and wire the deterministic DL PHY test rig.
         *
         * @param prbs System carrier bandwidth in PRBs (6 or 25).
         * @param ueCat UE category (CAT_M1 or CAT_M2).
         * @param initialSinrDb Initial deterministic DL SINR in dB.
         * @param pdschSignalsOut Capture vector for emitted DL_PDSCH spectrum signals.
         * @param dataRxOut Capture vector for UE DlDataRxCallback events.
         * @param traceRxOut Optional capture vector for UE DlPhyRx trace events.
         * @param rngStream Deterministic RNG stream seed for error models.
         */
        CatM2DlPhyRig(uint16_t prbs,
                      EmtcUeCategory ueCat,
                      double initialSinrDb,
                      std::vector<CapturedDlPdschSignal>* pdschSignalsOut,
                      std::vector<CapturedDlDecode>* dataRxOut,
                      std::vector<CapturedDlDecode>* traceRxOut,
                      int64_t rngStream)
            : systemPrbs(prbs)
        {
            enbNode = CreateObject<Node>();
            ueNode = CreateObject<Node>();

            MobilityHelper mob;
            Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
            pos->Add(Vector(0.0, 0.0, 25.0));
            pos->Add(Vector(100.0, 0.0, 1.5));
            mob.SetPositionAllocator(pos);
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(enbNode);
            mob.Install(ueNode);

            Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
            Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();

            const double lossDb = ComputeLossDbForTargetDlSinr(systemPrbs, initialSinrDb);
            dlCh = CreateObject<MultiModelSpectrumChannel>();
            dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(lossDb);
            dlLoss->SetLoss(enbMob, ueMob, lossDb, true);
            dlCh->AddPropagationLossModel(dlLoss);

            ulCh = CreateObject<MultiModelSpectrumChannel>();
            ulLoss = CreateObject<MatrixPropagationLossModel>();
            ulLoss->SetDefaultLoss(lossDb);
            ulLoss->SetLoss(enbMob, ueMob, lossDb, true);
            ulCh->AddPropagationLossModel(ulLoss);

            auto makeSpec = [](Ptr<MobilityModel> m, Ptr<MultiModelSpectrumChannel> ch) {
                auto spec = CreateObject<EmtcSpectrumPhy>();
                auto ant = CreateObject<IsotropicAntennaModel>();
                ant->SetAttribute("Gain", DoubleValue(0.0));
                spec->SetMobility(m);
                spec->SetChannel(ch);
                spec->SetAntenna(ant);
                return spec;
            };

            enbDlSpec = makeSpec(enbMob, dlCh);
            enbUlSpec = makeSpec(enbMob, ulCh);
            ueDlSpec = makeSpec(ueMob, dlCh);
            ueUlSpec = makeSpec(ueMob, ulCh);
            dlProbeSpec = makeSpec(ueMob, dlCh);

            enbPhy = CreateObject<EmtcEnbPhy>();
            enbPhy->SetSpectrumPhys(enbDlSpec, enbUlSpec);
            enbPhy->SetCellId(kCellId);
            enbPhy->SetTxPowerDbm(kEnbTxDbm);
            enbPhy->SetNoiseFigureDb(kEnbNfDb);
            enbPhy->SetSibBroadcastInterval(Seconds(100.0));
            enbPhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, systemPrbs);
            enbPhy->GetErrorModel()->AssignStreams(rngStream);

            dlProbeSpec->ConfigureSpectrum(kDlFreqHz, systemPrbs, kUeNfDb);
            if (pdschSignalsOut)
            {
                dlProbeSpec->SetRxEndCallback(MakeBoundCallback(
                    +[](std::vector<CapturedDlPdschSignal>* out,
                        Ptr<const EmtcSpectrumSignalParameters> params,
                        double rawSinrLinear,
                        double rxPowerDbm) {
                        (void)rawSinrLinear;
                        (void)rxPowerDbm;
                        if (out && params && params->signalType == EmtcSignalType::DL_PDSCH &&
                            !params->isRar)
                        {
                            out->push_back(CapturedDlPdschSignal{params->logicalSubframe,
                                                                 params->rnti,
                                                                 params->harqProcessId,
                                                                 params->ndi,
                                                                 params->mcs,
                                                                 params->tbsBytes,
                                                                 params->activePrbs.size(),
                                                                 params->ueCategory});
                        }
                    },
                    pdschSignalsOut));
            }

            enbDlHarq = CreateObject<EmtcHarqEntity>();
            enbDlHarq->Configure(8, 3, true);
            ueDlHarq = CreateObject<EmtcHarqEntity>();
            ueDlHarq->Configure(8, 3, true);

            uePhy = CreateObject<EmtcUePhy>();
            uePhy->SetSpectrumPhys(ueDlSpec, ueUlSpec);
            uePhy->SetCellId(kCellId);
            uePhy->SetImsi(1);
            uePhy->SetRnti(kRnti);
            uePhy->SetUeCategory(ueCat);
            uePhy->SetDuplexMode(EmtcDuplexMode::FD_FDD);
            uePhy->SetTxPowerDbm(kUeTxDbm);
            uePhy->SetNoiseFigureDb(kUeNfDb);
            uePhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, systemPrbs);
            uePhy->SetServingEnbMobility(enbMob);
            uePhy->SetDlHarqEntity(ueDlHarq);
            uePhy->GetErrorModel()->AssignStreams(rngStream + 10);

            if (dataRxOut)
            {
                uePhy->SetDlDataRxCallback(MakeBoundCallback(
                    +[](std::vector<CapturedDlDecode>* out,
                        uint8_t harqId,
                        bool decodedOk,
                        Ptr<PacketBurst> burst,
                        double combinedSinrDb,
                        double bler,
                        uint16_t reps) {
                        (void)burst;
                        if (out)
                        {
                            out->push_back(
                                CapturedDlDecode{harqId, 0, reps, combinedSinrDb, bler, decodedOk});
                        }
                    },
                    dataRxOut));
            }

            if (traceRxOut)
            {
                dlPhyTraceCb = MakeBoundCallback(
                    +[](std::vector<CapturedDlDecode>* out,
                        uint16_t cellId,
                        uint16_t rnti,
                        uint8_t mcs,
                        uint16_t reps,
                        double combinedSinrDb,
                        double bler,
                        bool decodedOk) {
                        (void)cellId;
                        (void)rnti;
                        if (out)
                        {
                            out->push_back(
                                CapturedDlDecode{0, mcs, reps, combinedSinrDb, bler, decodedOk});
                        }
                    },
                    traceRxOut);
                uePhy->TraceConnectWithoutContext("DlPhyRx", dlPhyTraceCb);
                traceConnected = true;
            }

            scheduler = CreateObject<EmtcRrScheduler>();
            scheduler->ConfigureCell(systemPrbs);

            EmtcSchedulerUeInfo ueInfo;
            ueInfo.rnti = kRnti;
            ueInfo.ueCategory = ueCat;
            ueInfo.duplexMode = EmtcDuplexMode::FD_FDD;
            ueInfo.ceMode = EmtcCeMode::CE_MODE_A;
            ueInfo.ceLevel = EmtcCeLevel::CE_LEVEL_0;
            ueInfo.dlBufferBytes = 2000;
            ueInfo.dlSinrDb = 25.0;
            ueInfo.dlHarq = enbDlHarq;
            ueInfo.freqHoppingEnabled = false;
            schedUes[kRnti] = ueInfo;

            ulCh->AddRx(enbUlSpec);
            dlCh->AddRx(ueDlSpec);
            dlCh->AddRx(dlProbeSpec);

            enbPhy->Initialize();
            uePhy->Initialize();
        }

        /**
         * @brief Update deterministic DL pathloss to produce @p targetSinrDb at the UE receiver.
         *
         * @param targetSinrDb Desired per-subframe DL SINR in dB.
         */
        void SetDlSinrDb(double targetSinrDb)
        {
            const double lossDb = ComputeLossDbForTargetDlSinr(systemPrbs, targetSinrDb);
            Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
            Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();
            dlLoss->SetDefaultLoss(lossDb);
            dlLoss->SetLoss(enbMob, ueMob, lossDb, true);
        }

        /**
         * @brief Unhook callbacks, dispose all ns-3 objects, and destroy Simulator state.
         */
        ~CatM2DlPhyRig()
        {
            if (uePhy && traceConnected)
            {
                uePhy->TraceDisconnectWithoutContext("DlPhyRx", dlPhyTraceCb);
                traceConnected = false;
            }
            if (dlProbeSpec)
            {
                dlProbeSpec->SetRxEndCallback(
                    MakeNullCallback<void, Ptr<const EmtcSpectrumSignalParameters>, double, double>());
            }
            if (uePhy)
            {
                uePhy->Dispose();
                uePhy = nullptr;
            }
            if (enbPhy)
            {
                enbPhy->Dispose();
                enbPhy = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            if (enbDlHarq)
            {
                enbDlHarq->Dispose();
                enbDlHarq = nullptr;
            }
            if (ueDlHarq)
            {
                ueDlHarq->Dispose();
                ueDlHarq = nullptr;
            }
            for (auto* obj : {static_cast<Object*>(PeekPointer(dlProbeSpec)),
                              static_cast<Object*>(PeekPointer(enbDlSpec)),
                              static_cast<Object*>(PeekPointer(enbUlSpec)),
                              static_cast<Object*>(PeekPointer(ueDlSpec)),
                              static_cast<Object*>(PeekPointer(ueUlSpec)),
                              static_cast<Object*>(PeekPointer(dlCh)),
                              static_cast<Object*>(PeekPointer(ulCh))})
            {
                if (obj)
                {
                    obj->Dispose();
                }
            }
            dlProbeSpec = nullptr;
            enbDlSpec = nullptr;
            enbUlSpec = nullptr;
            ueDlSpec = nullptr;
            ueUlSpec = nullptr;
            dlLoss = nullptr;
            ulLoss = nullptr;
            dlCh = nullptr;
            ulCh = nullptr;
            schedUes.clear();
            enbNode = nullptr;
            ueNode = nullptr;
            Simulator::Destroy();
        }

        CatM2DlPhyRig(const CatM2DlPhyRig&) = delete;
        CatM2DlPhyRig& operator=(const CatM2DlPhyRig&) = delete;
    };

    /**
     * @brief Sub-test 1: Verify Cat-M2 1-narrowband (6 PRB / 1.4 MHz) DL PDSCH preserves
     *        EmtcUeCategory::CAT_M2 from EmtcScheduler through EmtcEnbPhy::SendDlData to
     *        EmtcUePhy, eliminating the 10.8 dB BLER error at MCS 24 (22.0 dB vs 11.2 dB),
     *        while preserving CAT_M1 labeling and BLER for Cat-M1 UEs.
     */
    void VerifyCatM2SingleNb10p8DbBlerAndSignalCategory()
    {
        struct OperatingPoint
        {
            double sinrDb;         ///< Channel DL SINR (dB)
            uint64_t scheduleSf;   ///< Scheduling subframe
            double minExpectedBler; ///< Lower bound on expected Cat-M2 BLER
            double maxExpectedBler; ///< Upper bound on expected Cat-M2 BLER
            bool checkDecodedOk;   ///< Whether decodedOk is deterministic at this operating point
            bool expectedOk;       ///< Expected decodedOk when checkDecodedOk is true
            const char* label;     ///< Assertion label
        };

        const std::vector<OperatingPoint> points = {
            {11.2, 10, 0.9999, 1.0, true, false, "11.2 dB (Cat-M1 MCS 15 50% threshold)"},
            {16.0, 20, 0.999, 1.0, true, false, "16.0 dB (midpoint of 10.8 dB error window)"},
            {22.0, 30, 0.499, 0.501, false, false, "22.0 dB (Cat-M2 MCS 24 50% threshold)"},
            {24.5, 40, 0.0, 0.01, true, true, "24.5 dB (above Cat-M2 MCS 24 threshold)"},
        };

        std::vector<CapturedDlPdschSignal> pdschSignals;
        std::vector<CapturedDlDecode> dataRx;
        std::vector<CapturedDlDecode> traceRx;
        std::vector<EmtcSchedulingGrant> scheduledGrants;
        std::vector<double> expectedOracleBler;

        {
            CatM2DlPhyRig rig(6,
                              EmtcUeCategory::CAT_M2,
                              points[0].sinrDb,
                              &pdschSignals,
                              &dataRx,
                              &traceRx,
                              5100);
            Ptr<EmtcErrorModel> oracleEm = CreateObject<EmtcErrorModel>();
            for (const auto& pt : points)
            {
                expectedOracleBler.push_back(
                    oracleEm->ComputeDataBler(EmtcCommon::DbToLinear(pt.sinrDb),
                                              24,
                                              405,
                                              EmtcCeMode::CE_MODE_A,
                                              EmtcUeCategory::CAT_M2,
                                              EmtcDirection::DOWNLINK,
                                              6));
            }
            oracleEm->Dispose();

            auto dispatchScheduledGrant = [&](uint64_t sf,
                                              double sinrDb,
                                              std::optional<uint8_t> fixedMcs,
                                              double reportedDlSinrDb) {
                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(50), [&, sinrDb]() {
                    rig.SetDlSinrDb(sinrDb);
                });
                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(100),
                                    [&, sf, fixedMcs, reportedDlSinrDb]() {
                                        auto& ue = rig.schedUes[kRnti];
                                        ue.dlBufferBytes = 2000;
                                        ue.dlSinrDb = reportedDlSinrDb;
                                        ue.fixedMcs = fixedMcs;
                                        ue.fixedReps = uint16_t{1};

                                        std::vector<EmtcSchedulingGrant> dlGrants;
                                        std::vector<EmtcSchedulingGrant> ulGrants;
                                        rig.scheduler->ScheduleSubframe(sf,
                                                                        rig.schedUes,
                                                                        dlGrants,
                                                                        ulGrants);
                                        if (dlGrants.empty())
                                        {
                                            return;
                                        }

                                        EmtcSchedulingGrant grant = dlGrants[0];
                                        auto burst = CreateObject<PacketBurst>();
                                        burst->AddPacket(Create<Packet>(grant.tbsBytes));
                                        rig.enbDlHarq->StartNewTransmission(grant.harqProcessId,
                                                                            grant,
                                                                            burst);
                                        grant.ndi =
                                            rig.enbDlHarq->GetTxProcess(grant.harqProcessId).ndi;
                                        scheduledGrants.push_back(grant);

                                        auto dci =
                                            Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                                        dci->grant = grant;
                                        rig.enbPhy->SendMpdcchDci(dci);
                                        rig.enbPhy->SendDlData(grant, burst);
                                    });
            };

            // Points 0..3: Cat-M2 1-NB MCS 24 across the 10.8 dB error span.
            for (const auto& pt : points)
            {
                dispatchScheduledGrant(pt.scheduleSf, pt.sinrDb, uint8_t{24}, 25.0);
            }

            // Point 4 (sf=50): Low-MCS (MCS 10, tbsBytes=117) Cat-M2 1-NB grant proves category
            // is propagated explicitly from scheduler -> grant -> eNB PHY (not guessed from MCS/TBS).
            dispatchScheduledGrant(50, 12.0, uint8_t{10}, 12.0);

            // Point 5 (sf=60): Adaptive MCS selection (no fixedMcs) at dlSinrDb=25.0 picks MCS 24.
            dispatchScheduledGrant(60, 16.0, std::nullopt, 25.0);

            Simulator::Stop(MilliSeconds(70));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(scheduledGrants.size(),
                              6u,
                              "1: Expected 6 Cat-M2 1-NB DL grants to be scheduled");
        NS_TEST_ASSERT_MSG_EQ(pdschSignals.size(),
                              6u,
                              "1: Expected 6 emitted Cat-M2 1-NB DL_PDSCH signals");
        NS_TEST_ASSERT_MSG_EQ(dataRx.size(),
                              6u,
                              "1: Expected 6 decoded Cat-M2 1-NB DL_PDSCH callbacks");
        NS_TEST_ASSERT_MSG_EQ(traceRx.size(),
                              6u,
                              "1: Expected 6 DlPhyRx trace records");

        for (std::size_t i = 0; i < points.size(); ++i)
        {
            const auto& pt = points[i];
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(scheduledGrants[i].numNarrowbands),
                                  1u,
                                  "1[" << pt.label << "]: 6-PRB carrier allocates 1 narrowband");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(scheduledGrants[i].numPrbs),
                                  6u,
                                  "1[" << pt.label << "]: 1 narrowband allocates 6 PRBs");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(scheduledGrants[i].mcs),
                                  24u,
                                  "1[" << pt.label << "]: MCS must be 24");
            NS_TEST_EXPECT_MSG_EQ(scheduledGrants[i].tbsBytes,
                                  405u,
                                  "1[" << pt.label
                                       << "]: TS 36.213 Table 7.1.7.2.1-1 I_TBS=22 N_PRB=6 is 405 B");

            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(pdschSignals[i].ueCategory),
                                  static_cast<uint32_t>(EmtcUeCategory::CAT_M2),
                                  "1[" << pt.label
                                       << "]: EmtcEnbPhy::SendDlData must label 1-NB Cat-M2 DL_PDSCH as CAT_M2");
            NS_TEST_EXPECT_MSG_EQ(pdschSignals[i].numPrbs,
                                  6u,
                                  "1[" << pt.label << "]: Emitted DL_PDSCH must span 6 PRBs");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(pdschSignals[i].mcs),
                                  24u,
                                  "1[" << pt.label << "]: Emitted DL_PDSCH MCS must be 24");
            NS_TEST_EXPECT_MSG_EQ(pdschSignals[i].tbsBytes,
                                  405u,
                                  "1[" << pt.label << "]: Emitted DL_PDSCH TBS must be 405 bytes");

            NS_TEST_EXPECT_MSG_EQ_TOL(dataRx[i].combinedSinrDb,
                                      pt.sinrDb,
                                      1e-3,
                                      "1[" << pt.label << "]: Combined SINR mismatch");
            NS_TEST_EXPECT_MSG_EQ_TOL(dataRx[i].bler,
                                      expectedOracleBler[i],
                                      1e-5,
                                      "1[" << pt.label
                                           << "]: UE DL BLER must match Cat-M2 MCS 24 curve");
            NS_TEST_EXPECT_MSG_EQ_TOL(traceRx[i].bler,
                                      expectedOracleBler[i],
                                      1e-5,
                                      "1[" << pt.label
                                           << "]: DlPhyRx trace BLER must match Cat-M2 MCS 24 curve");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(dataRx[i].bler,
                                        pt.minExpectedBler,
                                        "1[" << pt.label << "]: BLER below Cat-M2 bound");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(dataRx[i].bler,
                                        pt.maxExpectedBler,
                                        "1[" << pt.label << "]: BLER above Cat-M2 bound");
            if (pt.checkDecodedOk)
            {
                NS_TEST_EXPECT_MSG_EQ(dataRx[i].decodedOk,
                                      pt.expectedOk,
                                      "1[" << pt.label << "]: Unexpected decodedOk result");
                NS_TEST_EXPECT_MSG_EQ(traceRx[i].decodedOk,
                                      pt.expectedOk,
                                      "1[" << pt.label << "]: Unexpected DlPhyRx decodedOk");
            }
        }

        // Point 4 (low MCS 10, TBS 117 B): emitted DL_PDSCH must still carry CAT_M2.
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(scheduledGrants[4].mcs),
                              10u,
                              "1[low-MCS]: Scheduled MCS 10");
        NS_TEST_EXPECT_MSG_EQ(scheduledGrants[4].tbsBytes,
                              117u,
                              "1[low-MCS]: MCS 10 on 6 PRBs has TBS 117 bytes (936 bits)");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(pdschSignals[4].ueCategory),
                              static_cast<uint32_t>(EmtcUeCategory::CAT_M2),
                              "1[low-MCS]: Cat-M2 1-NB grant at MCS 10 must still be labeled CAT_M2");

        // Point 5 (adaptive MCS at dlSinrDb=25.0, actual channel 16.0 dB): must select MCS 24 and
        // evaluate Cat-M2 MCS 24 BLER (> 0.999) with CAT_M2 signal labeling.
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(scheduledGrants[5].mcs),
                              24u,
                              "1[adaptive]: Adaptive LA at 25 dB must select Cat-M2 MCS 24");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(pdschSignals[5].ueCategory),
                              static_cast<uint32_t>(EmtcUeCategory::CAT_M2),
                              "1[adaptive]: Adaptive 1-NB Cat-M2 DL_PDSCH must be labeled CAT_M2");
        NS_TEST_EXPECT_MSG_GT(dataRx[5].bler,
                              0.999,
                              "1[adaptive]: Adaptive MCS 24 at 16 dB must fail with BLER > 0.999");
        NS_TEST_EXPECT_MSG_EQ(dataRx[5].decodedOk,
                              false,
                              "1[adaptive]: Adaptive MCS 24 at 16 dB must not decode");

        // Control check: Cat-M1 UE in a 6-PRB cell must remain labeled CAT_M1 and use Cat-M1
        // capped TBS (117 bytes / 936 bits, effective I_TBS=9) BLER.
        std::vector<CapturedDlPdschSignal> m1Signals;
        std::vector<CapturedDlDecode> m1Rx;
        {
            CatM2DlPhyRig m1Rig(6,
                                EmtcUeCategory::CAT_M1,
                                8.0,
                                &m1Signals,
                                &m1Rx,
                                nullptr,
                                5150);

            auto sendM1 = [&](uint64_t sf, double sinrDb) {
                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(50), [&, sinrDb]() {
                    m1Rig.SetDlSinrDb(sinrDb);
                });
                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(100), [&, sf]() {
                    auto& ue = m1Rig.schedUes[kRnti];
                    ue.dlBufferBytes = 500;
                    ue.fixedMcs = uint8_t{15};
                    ue.fixedReps = uint16_t{1};
                    std::vector<EmtcSchedulingGrant> dlGrants;
                    std::vector<EmtcSchedulingGrant> ulGrants;
                    m1Rig.scheduler->ScheduleSubframe(sf, m1Rig.schedUes, dlGrants, ulGrants);
                    if (dlGrants.empty())
                    {
                        return;
                    }
                    EmtcSchedulingGrant g = dlGrants[0];
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(g.tbsBytes));
                    m1Rig.enbDlHarq->StartNewTransmission(g.harqProcessId, g, burst);
                    g.ndi = m1Rig.enbDlHarq->GetTxProcess(g.harqProcessId).ndi;
                    auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                    dci->grant = g;
                    m1Rig.enbPhy->SendMpdcchDci(dci);
                    m1Rig.enbPhy->SendDlData(g, burst);
                });
            };

            sendM1(10, 8.0);
            sendM1(20, 2.0);

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(m1Signals.size(), 2u, "1[Cat-M1]: Expected 2 Cat-M1 DL_PDSCH signals");
        NS_TEST_ASSERT_MSG_EQ(m1Rx.size(), 2u, "1[Cat-M1]: Expected 2 Cat-M1 DL decodes");
        for (std::size_t i = 0; i < 2; ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(m1Signals[i].ueCategory),
                                  static_cast<uint32_t>(EmtcUeCategory::CAT_M1),
                                  "1[Cat-M1]: Cat-M1 UE DL_PDSCH must remain labeled CAT_M1");
            NS_TEST_EXPECT_MSG_EQ(m1Signals[i].tbsBytes,
                                  117u,
                                  "1[Cat-M1]: Cat-M1 MCS 15 on 6 PRBs must cap TBS at 117 bytes");
        }
        NS_TEST_EXPECT_MSG_LT(m1Rx[0].bler,
                              0.05,
                              "1[Cat-M1]: Cat-M1 capped TBS (I_TBS=9) must decode at 8.0 dB");
        NS_TEST_EXPECT_MSG_GT(m1Rx[1].bler,
                              0.90,
                              "1[Cat-M1]: Cat-M1 capped TBS (I_TBS=9) must fail at 2.0 dB");
    }

    /**
     * @brief Sub-test 2: Sweep all Cat-M2-only DL MCS indices (MCS 16..24 per TS 36.213 Table
     *        7.1.7.1-1) on 1 narrowband (6 PRBs) at each MCS's exact 50%-BLER threshold, and
     *        verify partial 1-narrowband (4-PRB) Cat-M2 MCS 24 BLER accuracy.
     */
    void VerifyCatM2SingleNbMcs16To24SweepAndPartialPrbs()
    {
        // TS 36.213 Table 7.1.7.1-1 & Table 7.1.7.2.1-1 (N_PRB = 6) for Cat-M2 DL MCS 16..24.
        constexpr std::array<uint8_t, 9> kMcsValues = {16, 17, 18, 19, 20, 21, 22, 23, 24};
        constexpr std::array<uint16_t, 9> kExpectedTbsBytes =
            {225, 225, 241, 269, 293, 325, 349, 373, 405};
        constexpr std::array<double, 9> kThresholdDb =
            {12.4, 13.2, 14.5, 15.8, 17.0, 18.2, 19.5, 20.8, 22.0};

        std::vector<CapturedDlPdschSignal> sweepSignals;
        std::vector<CapturedDlDecode> sweepRx;

        {
            CatM2DlPhyRig rig(6,
                              EmtcUeCategory::CAT_M2,
                              kThresholdDb[0],
                              &sweepSignals,
                              &sweepRx,
                              nullptr,
                              5200);

            for (std::size_t idx = 0; idx < kMcsValues.size(); ++idx)
            {
                const uint64_t sf = 10 + static_cast<uint64_t>(idx) * 10;
                const uint8_t mcs = kMcsValues[idx];
                const double threshDb = kThresholdDb[idx];

                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(50), [&, threshDb]() {
                    rig.SetDlSinrDb(threshDb);
                });
                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(100), [&, sf, mcs]() {
                    auto& ue = rig.schedUes[kRnti];
                    ue.dlBufferBytes = 2000;
                    ue.fixedMcs = mcs;
                    ue.fixedReps = uint16_t{1};

                    std::vector<EmtcSchedulingGrant> dlGrants;
                    std::vector<EmtcSchedulingGrant> ulGrants;
                    rig.scheduler->ScheduleSubframe(sf, rig.schedUes, dlGrants, ulGrants);
                    if (dlGrants.empty())
                    {
                        return;
                    }
                    EmtcSchedulingGrant g = dlGrants[0];
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(g.tbsBytes));
                    rig.enbDlHarq->StartNewTransmission(g.harqProcessId, g, burst);
                    g.ndi = rig.enbDlHarq->GetTxProcess(g.harqProcessId).ndi;

                    auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                    dci->grant = g;
                    rig.enbPhy->SendMpdcchDci(dci);
                    rig.enbPhy->SendDlData(g, burst);

                    // Release HARQ process before next sweep step so 9 distinct steps fit in 8 procs.
                    rig.enbDlHarq->ReceiveFeedback(g.harqProcessId, true);
                });
            }

            Simulator::Stop(MilliSeconds(110));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(sweepSignals.size(),
                              kMcsValues.size(),
                              "2: Expected 9 emitted Cat-M2 DL_PDSCH signals for MCS 16..24");
        NS_TEST_ASSERT_MSG_EQ(sweepRx.size(),
                              kMcsValues.size(),
                              "2: Expected 9 Cat-M2 DL decodes for MCS 16..24");

        for (std::size_t idx = 0; idx < kMcsValues.size(); ++idx)
        {
            const uint32_t mcsVal = kMcsValues[idx];
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(sweepSignals[idx].ueCategory),
                                  static_cast<uint32_t>(EmtcUeCategory::CAT_M2),
                                  "2[MCS " << mcsVal
                                           << "]: 1-NB Cat-M2 DL_PDSCH must be labeled CAT_M2");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(sweepSignals[idx].mcs),
                                  mcsVal,
                                  "2[MCS " << mcsVal << "]: Emitted MCS mismatch");
            NS_TEST_EXPECT_MSG_EQ(sweepSignals[idx].tbsBytes,
                                  kExpectedTbsBytes[idx],
                                  "2[MCS " << mcsVal
                                           << "]: TS 36.213 6-PRB TBS bytes mismatch");
            NS_TEST_EXPECT_MSG_EQ_TOL(sweepRx[idx].combinedSinrDb,
                                      kThresholdDb[idx],
                                      1e-3,
                                      "2[MCS " << mcsVal << "]: Combined SINR mismatch");
            NS_TEST_EXPECT_MSG_EQ_TOL(sweepRx[idx].bler,
                                      0.5,
                                      1e-3,
                                      "2[MCS " << mcsVal
                                               << "]: BLER at MCS threshold must be 0.50 (not clamped to MCS 15)");
        }

        // Partial 1-narrowband allocation (4 PRBs, MCS 24 -> I_TBS=22 -> 2152 bits = 269 bytes).
        std::vector<CapturedDlDecode> partialRx;
        {
            CatM2DlPhyRig rig(6, EmtcUeCategory::CAT_M2, 16.0, nullptr, &partialRx, nullptr, 5250);
            const uint16_t tbs4Prb = EmtcCommon::GetTbsBytes(24,
                                                             4,
                                                             EmtcUeCategory::CAT_M2,
                                                             EmtcCeMode::CE_MODE_A,
                                                             EmtcDirection::DOWNLINK);
            NS_TEST_EXPECT_MSG_EQ(tbs4Prb,
                                  269u,
                                  "2[4-PRB]: TS 36.213 Table 7.1.7.2.1-1 I_TBS=22 N_PRB=4 is 269 B");

            auto sendPartial4Prb = [&](uint64_t sf, uint8_t harqId, double sinrDb) {
                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(50), [&, sinrDb]() {
                    rig.SetDlSinrDb(sinrDb);
                });
                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(100),
                                    [&, sf, harqId, tbs4Prb]() {
                                        EmtcSchedulingGrant g;
                                        g.rnti = kRnti;
                                        g.direction = EmtcDirection::DOWNLINK;
                                        g.ceMode = EmtcCeMode::CE_MODE_A;
                                        g.harqProcessId = harqId;
                                        g.ndi = true;
                                        g.mcs = 24;
                                        g.tbsBytes = tbs4Prb;
                                        g.startNarrowband = 0;
                                        g.mpdcchStartNarrowband = 0;
                                        g.numNarrowbands = 1;
                                        g.numPrbs = 4;
                                        g.mpdcchRepetitions = 1;
                                        g.dataRepetitions = 1;
                                        g.mpdcchStartAbsSf = sf;
                                        g.mpdcchEndAbsSf = sf;
                                        g.dataStartAbsSf = sf + 2;
                                        g.dataEndAbsSf = sf + 2;

                                        auto dci =
                                            Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                                        dci->grant = g;
                                        auto burst = CreateObject<PacketBurst>();
                                        burst->AddPacket(Create<Packet>(tbs4Prb));
                                        rig.enbPhy->SendMpdcchDci(dci);
                                        rig.enbPhy->SendDlData(g, burst);
                                    });
            };

            sendPartial4Prb(10, 0, 16.0);
            sendPartial4Prb(20, 1, 22.0);

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(partialRx.size(), 2u, "2[4-PRB]: Expected 2 partial 1-NB decodes");
        NS_TEST_EXPECT_MSG_GT(partialRx[0].bler,
                              0.999,
                              "2[4-PRB]: Cat-M2 4-PRB MCS 24 at 16.0 dB must fail with BLER > 0.999");
        NS_TEST_EXPECT_MSG_EQ(partialRx[0].decodedOk,
                              false,
                              "2[4-PRB]: Cat-M2 4-PRB MCS 24 at 16.0 dB must not decode");
        NS_TEST_EXPECT_MSG_EQ_TOL(partialRx[1].bler,
                                  0.5,
                                  1e-3,
                                  "2[4-PRB]: Cat-M2 4-PRB MCS 24 at 22.0 dB must have BLER = 0.50");
    }

    /**
     * @brief Sub-test 3: Direct EmtcUePhy isolation check verifying that unicast DL PDSCH decoding
     *        uses the UE's own configured m_ueCategory (CAT_M2) even if an incoming 1-NB spectrum
     *        signal carries params->ueCategory == CAT_M1.
     */
    void VerifyUePhyUsesOwnCategoryForUnicastPdsch()
    {
        std::vector<CapturedDlDecode> directRx;
        {
            CatM2DlPhyRig rig(6, EmtcUeCategory::CAT_M2, 16.0, nullptr, &directRx, nullptr, 5300);
            const std::vector<uint16_t> prbs6 = EmtcCommon::GetAllocatedPrbs(0, 1, 6, 6);

            auto injectMislabeledSignal = [&](uint64_t sf, uint8_t harqId, double sinrDb) {
                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(50), [&, sinrDb]() {
                    rig.SetDlSinrDb(sinrDb);
                });
                Simulator::Schedule(MilliSeconds(sf) + MicroSeconds(100), [&, sf, harqId, prbs6]() {
                    auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                    dci->grant.rnti = kRnti;
                    dci->grant.direction = EmtcDirection::DOWNLINK;
                    dci->grant.ceMode = EmtcCeMode::CE_MODE_A;
                    dci->grant.harqProcessId = harqId;
                    dci->grant.ndi = true;
                    dci->grant.mcs = 24;
                    dci->grant.tbsBytes = 405;
                    dci->grant.startNarrowband = 0;
                    dci->grant.mpdcchStartNarrowband = 0;
                    dci->grant.numNarrowbands = 1;
                    dci->grant.numPrbs = 6;
                    dci->grant.mpdcchRepetitions = 1;
                    dci->grant.dataRepetitions = 1;
                    dci->grant.mpdcchStartAbsSf = sf;
                    dci->grant.mpdcchEndAbsSf = sf;
                    dci->grant.dataStartAbsSf = sf + 2;
                    dci->grant.dataEndAbsSf = sf + 2;
                    rig.enbPhy->SendMpdcchDci(dci);
                });
                Simulator::Schedule(MilliSeconds(sf + 2) + MicroSeconds(100),
                                    [&, sf, harqId, prbs6]() {
                                        auto sig = Create<EmtcSpectrumSignalParameters>();
                                        sig->signalType = EmtcSignalType::DL_PDSCH;
                                        sig->cellId = kCellId;
                                        sig->rnti = kRnti;
                                        sig->narrowbandIndex = 0;
                                        sig->activePrbs = prbs6;
                                        sig->harqProcessId = harqId;
                                        sig->ndi = true;
                                        sig->mcs = 24;
                                        sig->tbsBytes = 405;
                                        sig->repetitionIndex = 0;
                                        sig->totalRepetitions = 1;
                                        sig->isRar = false;
                                        sig->ceMode = EmtcCeMode::CE_MODE_A;
                                        // Explicitly inject CAT_M1 on the wire to verify EmtcUePhy
                                        // decodes unicast PDSCH using its own m_ueCategory (CAT_M2).
                                        sig->ueCategory = EmtcUeCategory::CAT_M1;
                                        sig->logicalSubframe = sf + 2;
                                        sig->duration = MilliSeconds(EMTC_TTI_MS);
                                        sig->psd =
                                            EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(
                                                kDlFreqHz,
                                                6,
                                                kEnbTxDbm,
                                                prbs6);
                                        auto burst = CreateObject<PacketBurst>();
                                        burst->AddPacket(Create<Packet>(405));
                                        sig->packetBurst = burst;
                                        rig.enbDlSpec->StartTx(sig);
                                    });
            };

            injectMislabeledSignal(10, 0, 16.0);
            injectMislabeledSignal(20, 1, 22.0);

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(directRx.size(), 2u, "3: Expected 2 directly injected unicast decodes");
        NS_TEST_EXPECT_MSG_GT(directRx[0].bler,
                              0.999,
                              "3: Cat-M2 EmtcUePhy must evaluate MCS 24 BLER (>0.999 at 16 dB) "
                              "using m_ueCategory even when signal carries CAT_M1");
        NS_TEST_EXPECT_MSG_EQ(directRx[0].decodedOk,
                              false,
                              "3: Cat-M2 EmtcUePhy must fail MCS 24 decode at 16.0 dB");
        NS_TEST_EXPECT_MSG_EQ_TOL(directRx[1].bler,
                                  0.5,
                                  1e-3,
                                  "3: Cat-M2 EmtcUePhy must hit BLER=0.50 at 22.0 dB using m_ueCategory");
    }

    /**
     * @brief Sub-test 4: Verify HARQ retransmission category preservation + Chase combining in a
     *        6-PRB cell, full EmtcHelper end-to-end 1.4 MHz Cat-M2 cell behavior, and 25-PRB
     *        (4-narrowband) Cat-M2 regression parity.
     */
    void VerifyCatM2SingleNbHarqRetxEndToEndAndMultiNb()
    {
        // 4a. HARQ initial TX + retransmission in 6-PRB cell preserves CAT_M2 and Chase-combines
        // properly along the Cat-M2 MCS 24 curve.
        std::vector<CapturedDlPdschSignal> harqSignals;
        std::vector<CapturedDlDecode> harqRx;
        {
            CatM2DlPhyRig rig(6,
                              EmtcUeCategory::CAT_M2,
                              16.0,
                              &harqSignals,
                              &harqRx,
                              nullptr,
                              5400);
            uint8_t activeHarqId = 0;

            // Attempt 1 (sf=10, 16.0 dB): initial TX -> BLER ~0.999998 (fails).
            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(100), [&]() {
                auto& ue = rig.schedUes[kRnti];
                ue.dlBufferBytes = 405;
                ue.fixedMcs = uint8_t{24};
                ue.fixedReps = uint16_t{1};
                std::vector<EmtcSchedulingGrant> dlGrants;
                std::vector<EmtcSchedulingGrant> ulGrants;
                rig.scheduler->ScheduleSubframe(10, rig.schedUes, dlGrants, ulGrants);
                if (dlGrants.empty())
                {
                    return;
                }
                EmtcSchedulingGrant g = dlGrants[0];
                activeHarqId = g.harqProcessId;
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                rig.enbDlHarq->StartNewTransmission(g.harqProcessId, g, burst);
                g.ndi = rig.enbDlHarq->GetTxProcess(g.harqProcessId).ndi;
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = g;
                rig.enbPhy->SendMpdcchDci(dci);
                rig.enbPhy->SendDlData(g, burst);
            });

            // Feed NACK at sf=18, schedule HARQ retx #1 at sf=20 (still 16.0 dB -> 19.01 dB combined).
            Simulator::Schedule(MilliSeconds(18), [&]() {
                rig.enbDlHarq->ReceiveFeedback(activeHarqId, false);
            });
            Simulator::Schedule(MilliSeconds(20) + MicroSeconds(100), [&]() {
                auto& ue = rig.schedUes[kRnti];
                ue.dlBufferBytes = 0; // Retx must be driven solely by RETX_REQUIRED HARQ state
                std::vector<EmtcSchedulingGrant> dlGrants;
                std::vector<EmtcSchedulingGrant> ulGrants;
                rig.scheduler->ScheduleSubframe(20, rig.schedUes, dlGrants, ulGrants);
                if (dlGrants.empty())
                {
                    return;
                }
                EmtcSchedulingGrant g = dlGrants[0];
                Ptr<PacketBurst> burst = rig.enbDlHarq->StartRetransmission(g.harqProcessId, g);
                g.ndi = rig.enbDlHarq->GetTxProcess(g.harqProcessId).ndi;
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = g;
                rig.enbPhy->SendMpdcchDci(dci);
                rig.enbPhy->SendDlData(g, burst);
            });

            // Feed NACK at sf=28, step channel to 23.5 dB, schedule HARQ retx #2 at sf=30
            // (Chase-combined ~24.82 dB -> BLER < 0.01, decodes cleanly).
            Simulator::Schedule(MilliSeconds(28), [&]() {
                rig.enbDlHarq->ReceiveFeedback(activeHarqId, false);
                rig.SetDlSinrDb(23.5);
            });
            Simulator::Schedule(MilliSeconds(30) + MicroSeconds(100), [&]() {
                std::vector<EmtcSchedulingGrant> dlGrants;
                std::vector<EmtcSchedulingGrant> ulGrants;
                rig.scheduler->ScheduleSubframe(30, rig.schedUes, dlGrants, ulGrants);
                if (dlGrants.empty())
                {
                    return;
                }
                EmtcSchedulingGrant g = dlGrants[0];
                Ptr<PacketBurst> burst = rig.enbDlHarq->StartRetransmission(g.harqProcessId, g);
                g.ndi = rig.enbDlHarq->GetTxProcess(g.harqProcessId).ndi;
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = g;
                rig.enbPhy->SendMpdcchDci(dci);
                rig.enbPhy->SendDlData(g, burst);
            });

            Simulator::Stop(MilliSeconds(40));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(harqSignals.size(), 3u, "4a: Expected 1 initial TX + 2 HARQ retx");
        NS_TEST_ASSERT_MSG_EQ(harqRx.size(), 3u, "4a: Expected 3 HARQ DL decode events");
        for (std::size_t i = 0; i < 3; ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(harqSignals[i].ueCategory),
                                  static_cast<uint32_t>(EmtcUeCategory::CAT_M2),
                                  "4a: HARQ attempt " << i
                                                      << " must preserve CAT_M2 on 1-NB DL_PDSCH");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(harqSignals[i].harqProcessId),
                                  static_cast<uint32_t>(harqSignals[0].harqProcessId),
                                  "4a: HARQ retx must reuse the same HARQ process ID");
            NS_TEST_EXPECT_MSG_EQ(harqSignals[i].ndi,
                                  harqSignals[0].ndi,
                                  "4a: HARQ retx must keep NDI unchanged");
        }
        NS_TEST_EXPECT_MSG_GT(harqRx[0].bler, 0.999, "4a: Attempt 1 at 16.0 dB fails (BLER > 0.999)");
        NS_TEST_EXPECT_MSG_EQ(harqRx[0].decodedOk, false, "4a: Attempt 1 must fail");
        NS_TEST_EXPECT_MSG_EQ_TOL(harqRx[1].combinedSinrDb,
                                  10.0 * std::log10(2.0 * EmtcCommon::DbToLinear(16.0)),
                                  1e-2,
                                  "4a: Attempt 2 must Chase-combine to ~19.01 dB");
        NS_TEST_EXPECT_MSG_GT(harqRx[1].bler,
                              0.99,
                              "4a: Attempt 2 at ~19.01 dB must still fail under Cat-M2 MCS 24");
        NS_TEST_EXPECT_MSG_EQ(harqRx[1].decodedOk, false, "4a: Attempt 2 must fail");
        NS_TEST_EXPECT_MSG_LT(harqRx[2].bler,
                              0.01,
                              "4a: Attempt 3 Chase-combined at ~24.82 dB must decode reliably");
        NS_TEST_EXPECT_MSG_EQ(harqRx[2].decodedOk, true, "4a: Attempt 3 must succeed");

        // 4b. End-to-end 1.4 MHz (6-PRB) Cat-M2 cell via EmtcHelper.
        std::vector<CapturedDlPdschSignal> e2eSignals;
        std::vector<CapturedDlDecode> e2eTraceRx;
        uint64_t rlcRxAfter16Db = 0;
        uint64_t rlcRxAfter24p5Db = 0;

        {
            /**
             * @brief RAII holder for an end-to-end EmtcHelper cell and DL spectrum probe.
             */
            struct E2eCellGuard
            {
                Ptr<EmtcHelper> helper;                ///< eMTC topology helper
                Ptr<MultiModelSpectrumChannel> dlCh;   ///< Downlink spectrum channel
                Ptr<MultiModelSpectrumChannel> ulCh;   ///< Uplink spectrum channel
                Ptr<MatrixPropagationLossModel> dlLoss; ///< Deterministic DL pathloss model
                Ptr<EmtcSpectrumPhy> dlProbeSpec;      ///< Passive DL spectrum probe
                NodeContainer enbNodes;                ///< eNB node container
                NodeContainer ueNodes;                 ///< UE node container
                NetDeviceContainer enbDevs;            ///< Installed eNB devices
                NetDeviceContainer ueDevs;             ///< Installed UE devices
                Ptr<EmtcUeNetDevice> ueDev;            ///< UE device under test
                Callback<void, uint16_t, uint16_t, uint8_t, uint16_t, double, double, bool>
                    traceCb;                           ///< Bound DlPhyRx trace callback
                bool traceConnected{false};            ///< True while DlPhyRx is connected

                /**
                 * @brief Disconnect traces, dispose objects, and destroy Simulator state.
                 */
                ~E2eCellGuard()
                {
                    if (ueDev && ueDev->GetPhy() && traceConnected)
                    {
                        ueDev->GetPhy()->TraceDisconnectWithoutContext("DlPhyRx", traceCb);
                        traceConnected = false;
                    }
                    if (dlProbeSpec)
                    {
                        dlProbeSpec->SetRxEndCallback(
                            MakeNullCallback<void,
                                             Ptr<const EmtcSpectrumSignalParameters>,
                                             double,
                                             double>());
                        dlProbeSpec->Dispose();
                        dlProbeSpec = nullptr;
                    }
                    if (helper)
                    {
                        helper->Dispose();
                        helper = nullptr;
                    }
                    if (dlCh)
                    {
                        dlCh->Dispose();
                        dlCh = nullptr;
                    }
                    if (ulCh)
                    {
                        ulCh->Dispose();
                        ulCh = nullptr;
                    }
                    dlLoss = nullptr;
                    ueDev = nullptr;
                    enbDevs = NetDeviceContainer();
                    ueDevs = NetDeviceContainer();
                    enbNodes = NodeContainer();
                    ueNodes = NodeContainer();
                    Simulator::Destroy();
                }
            } cell;

            cell.enbNodes.Create(1);
            cell.ueNodes.Create(1);

            MobilityHelper mob;
            Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
            pos->Add(Vector(0.0, 0.0, 25.0));
            pos->Add(Vector(100.0, 0.0, 1.5));
            mob.SetPositionAllocator(pos);
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(cell.enbNodes);
            mob.Install(cell.ueNodes);

            Ptr<MobilityModel> enbMob = cell.enbNodes.Get(0)->GetObject<MobilityModel>();
            Ptr<MobilityModel> ueMob = cell.ueNodes.Get(0)->GetObject<MobilityModel>();

            const double loss16Db = ComputeLossDbForTargetDlSinr(6, 16.0);
            cell.dlCh = CreateObject<MultiModelSpectrumChannel>();
            cell.dlLoss = CreateObject<MatrixPropagationLossModel>();
            cell.dlLoss->SetDefaultLoss(loss16Db);
            cell.dlLoss->SetLoss(enbMob, ueMob, loss16Db, true);
            cell.dlCh->AddPropagationLossModel(cell.dlLoss);

            cell.ulCh = CreateObject<MultiModelSpectrumChannel>();
            auto ulLoss = CreateObject<MatrixPropagationLossModel>();
            ulLoss->SetDefaultLoss(loss16Db);
            ulLoss->SetLoss(enbMob, ueMob, loss16Db, true);
            cell.ulCh->AddPropagationLossModel(ulLoss);

            cell.helper = CreateObject<EmtcHelper>();
            cell.helper->SetCarrierConfiguration(kDlFreqHz, kUlFreqHz, 6);
            cell.helper->SetSchedulerType("ns3::EmtcRrScheduler");
            cell.helper->SetChannels(cell.dlCh, cell.ulCh);
            cell.helper->SetEnbAntennaGainDbi(0.0);
            cell.helper->SetUeAntennaGainDbi(0.0);
            cell.helper->SetEnbRadioParameters(kEnbTxDbm, kEnbNfDb);
            cell.helper->SetUeRadioParameters(kUeTxDbm, kUeNfDb);
            cell.helper->SetUeCapabilities(EmtcUeCategory::CAT_M2, EmtcDuplexMode::FD_FDD);
            cell.helper->SetHarqConfiguration(8, 0, true);

            cell.enbDevs = cell.helper->InstallEnbDevice(cell.enbNodes);
            cell.ueDevs = cell.helper->InstallUeDevice(cell.ueNodes);
            cell.helper->AssignStreams(cell.enbDevs, 5450);
            cell.helper->AssignStreams(cell.ueDevs, 5460);

            auto enbDev = DynamicCast<EmtcEnbNetDevice>(cell.enbDevs.Get(0));
            cell.ueDev = DynamicCast<EmtcUeNetDevice>(cell.ueDevs.Get(0));
            enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(100.0));

            cell.dlProbeSpec = CreateObject<EmtcSpectrumPhy>();
            auto probeAnt = CreateObject<IsotropicAntennaModel>();
            probeAnt->SetAttribute("Gain", DoubleValue(0.0));
            cell.dlProbeSpec->SetMobility(ueMob);
            cell.dlProbeSpec->SetChannel(cell.dlCh);
            cell.dlProbeSpec->SetAntenna(probeAnt);
            cell.dlProbeSpec->ConfigureSpectrum(kDlFreqHz, 6, kUeNfDb);
            cell.dlProbeSpec->SetRxEndCallback(MakeBoundCallback(
                +[](std::vector<CapturedDlPdschSignal>* out,
                    Ptr<const EmtcSpectrumSignalParameters> params,
                    double rawSinrLinear,
                    double rxPowerDbm) {
                    (void)rawSinrLinear;
                    (void)rxPowerDbm;
                    if (out && params && params->signalType == EmtcSignalType::DL_PDSCH &&
                        !params->isRar)
                    {
                        out->push_back(CapturedDlPdschSignal{params->logicalSubframe,
                                                             params->rnti,
                                                             params->harqProcessId,
                                                             params->ndi,
                                                             params->mcs,
                                                             params->tbsBytes,
                                                             params->activePrbs.size(),
                                                             params->ueCategory});
                    }
                },
                &e2eSignals));
            cell.dlCh->AddRx(cell.dlProbeSpec);

            cell.traceCb = MakeBoundCallback(
                +[](std::vector<CapturedDlDecode>* out,
                    uint16_t cellId,
                    uint16_t rnti,
                    uint8_t mcs,
                    uint16_t reps,
                    double combinedSinrDb,
                    double bler,
                    bool decodedOk) {
                    (void)cellId;
                    (void)rnti;
                    if (out)
                    {
                        out->push_back(
                            CapturedDlDecode{0, mcs, reps, combinedSinrDb, bler, decodedOk});
                    }
                },
                &e2eTraceRx);
            cell.ueDev->GetPhy()->TraceConnectWithoutContext("DlPhyRx", cell.traceCb);
            cell.traceConnected = true;

            cell.helper->Attach(cell.ueDevs,
                                enbDev,
                                EmtcCeMode::CE_MODE_A,
                                EmtcCeLevel::CE_LEVEL_0);
            const uint16_t rnti = cell.ueDev->GetRrc()->GetRnti();
            enbDev->GetMac()->SetUeLinkAdaptationOverride(rnti, uint8_t{24}, uint16_t{1});

            // Stage A (t=5 ms, 16.0 dB): 300-byte DL packet fits in 405-byte MCS 24 TB, must fail.
            Simulator::Schedule(MilliSeconds(5), [enbDev, rnti]() {
                enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(300));
            });
            Simulator::Schedule(MilliSeconds(20), [&]() {
                rlcRxAfter16Db = cell.ueDev->GetRrc()->GetDlRlc()->GetRxSduCount();
            });

            // Stage B (t=25 ms, step DL SINR to 24.5 dB): second 300-byte DL packet must succeed.
            Simulator::Schedule(MilliSeconds(25), [&, enbMob, ueMob]() {
                const double loss24p5Db = ComputeLossDbForTargetDlSinr(6, 24.5);
                cell.dlLoss->SetDefaultLoss(loss24p5Db);
                cell.dlLoss->SetLoss(enbMob, ueMob, loss24p5Db, true);
            });
            Simulator::Schedule(MilliSeconds(30), [enbDev, rnti]() {
                enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(300));
            });
            Simulator::Schedule(MilliSeconds(45), [&]() {
                rlcRxAfter24p5Db = cell.ueDev->GetRrc()->GetDlRlc()->GetRxSduCount();
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(e2eSignals.size(),
                              2u,
                              "4b: Expected 2 end-to-end 1-NB Cat-M2 DL_PDSCH transmissions");
        NS_TEST_ASSERT_MSG_EQ(e2eTraceRx.size(),
                              2u,
                              "4b: Expected 2 end-to-end DlPhyRx decode traces");
        for (std::size_t i = 0; i < 2; ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(e2eSignals[i].ueCategory),
                                  static_cast<uint32_t>(EmtcUeCategory::CAT_M2),
                                  "4b: End-to-end 6-PRB Cat-M2 DL_PDSCH must carry CAT_M2");
            NS_TEST_EXPECT_MSG_EQ(e2eSignals[i].numPrbs,
                                  6u,
                                  "4b: End-to-end 6-PRB cell must allocate 6 PRBs");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(e2eSignals[i].mcs),
                                  24u,
                                  "4b: End-to-end MCS must be 24");
            NS_TEST_EXPECT_MSG_EQ(e2eSignals[i].tbsBytes,
                                  405u,
                                  "4b: End-to-end TBS must be 405 bytes");
        }
        NS_TEST_EXPECT_MSG_EQ_TOL(e2eTraceRx[0].combinedSinrDb,
                                  16.0,
                                  1e-3,
                                  "4b: Stage A SINR must be 16.0 dB");
        NS_TEST_EXPECT_MSG_GT(e2eTraceRx[0].bler,
                              0.999,
                              "4b: Stage A (16.0 dB, MCS 24) must have BLER > 0.999");
        NS_TEST_EXPECT_MSG_EQ(e2eTraceRx[0].decodedOk,
                              false,
                              "4b: Stage A (16.0 dB, MCS 24) must fail decode");
        NS_TEST_EXPECT_MSG_EQ(rlcRxAfter16Db,
                              0u,
                              "4b: Stage A must deliver 0 RLC SDUs at 16.0 dB");

        NS_TEST_EXPECT_MSG_EQ_TOL(e2eTraceRx[1].combinedSinrDb,
                                  24.5,
                                  1e-3,
                                  "4b: Stage B SINR must be 24.5 dB");
        NS_TEST_EXPECT_MSG_LT(e2eTraceRx[1].bler,
                              0.01,
                              "4b: Stage B (24.5 dB, MCS 24) must have BLER < 0.01");
        NS_TEST_EXPECT_MSG_EQ(e2eTraceRx[1].decodedOk,
                              true,
                              "4b: Stage B (24.5 dB, MCS 24) must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rlcRxAfter24p5Db,
                              1u,
                              "4b: Stage B must deliver the 300-byte RLC SDU at 24.5 dB");

        // 4c. Multi-narrowband (25-PRB / 5 MHz, 4 NBs) Cat-M2 regression parity: MCS 24 caps TBS
        // to 3752 bits (469 bytes, effective I_TBS=9) and decodes reliably at 10.0 dB.
        std::vector<CapturedDlPdschSignal> wbSignals;
        std::vector<CapturedDlDecode> wbRx;
        {
            CatM2DlPhyRig wbRig(25,
                                EmtcUeCategory::CAT_M2,
                                10.0,
                                &wbSignals,
                                &wbRx,
                                nullptr,
                                5500);
            Simulator::Schedule(MilliSeconds(10) + MicroSeconds(100), [&]() {
                auto& ue = wbRig.schedUes[kRnti];
                ue.dlBufferBytes = 2000;
                ue.fixedMcs = uint8_t{24};
                ue.fixedReps = uint16_t{1};
                std::vector<EmtcSchedulingGrant> dlGrants;
                std::vector<EmtcSchedulingGrant> ulGrants;
                wbRig.scheduler->ScheduleSubframe(10, wbRig.schedUes, dlGrants, ulGrants);
                if (dlGrants.empty())
                {
                    return;
                }
                EmtcSchedulingGrant g = dlGrants[0];
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(g.tbsBytes));
                wbRig.enbDlHarq->StartNewTransmission(g.harqProcessId, g, burst);
                g.ndi = wbRig.enbDlHarq->GetTxProcess(g.harqProcessId).ndi;
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant = g;
                wbRig.enbPhy->SendMpdcchDci(dci);
                wbRig.enbPhy->SendDlData(g, burst);
            });

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(wbSignals.size(), 1u, "4c: Expected 1 wideband Cat-M2 DL_PDSCH");
        NS_TEST_ASSERT_MSG_EQ(wbRx.size(), 1u, "4c: Expected 1 wideband Cat-M2 DL decode");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(wbSignals[0].ueCategory),
                              static_cast<uint32_t>(EmtcUeCategory::CAT_M2),
                              "4c: Wideband 4-NB Cat-M2 DL_PDSCH must carry CAT_M2");
        NS_TEST_EXPECT_MSG_EQ(wbSignals[0].numPrbs, 24u, "4c: Wideband Cat-M2 allocates 24 PRBs");
        NS_TEST_EXPECT_MSG_EQ(wbSignals[0].tbsBytes,
                              469u,
                              "4c: Wideband 24-PRB Cat-M2 MCS 24 caps TBS at 469 bytes (3752 bits)");
        NS_TEST_EXPECT_MSG_LT(wbRx[0].bler,
                              0.01,
                              "4c: Wideband 24-PRB capped TBS (effective I_TBS=9) decodes at 10 dB");
        NS_TEST_EXPECT_MSG_EQ(wbRx[0].decodedOk, true, "4c: Wideband 24-PRB Cat-M2 must succeed");
    }

    void DoRun() override
    {
        VerifyCatM2SingleNb10p8DbBlerAndSignalCategory();
        VerifyCatM2SingleNbMcs16To24SweepAndPartialPrbs();
        VerifyUePhyUsesOwnCategoryForUnicastPdsch();
        VerifyCatM2SingleNbHarqRetxEndToEndAndMultiNb();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.213 Sec. 4.3 (HD-FDD Type B), TS 36.321 Sec. 5.4.5 (BSR), and
 *        TS 36.331 Sec. 5.3.8.3 & Sec. 5.3.11 (RRC Release / RLF PHY reset) against leaked
 *        EmtcUePhy m_dlAccumulators entries permanently deadlocking HD-FDD UL BSR and CQI.
 */
class EmtcDlAccumulatorLeakAndHdFddBsrCqiTestCase : public TestCase
{
  public:
    EmtcDlAccumulatorLeakAndHdFddBsrCqiTestCase()
        : TestCase("eMTC UE PHY DL accumulator cleanup and HD-FDD UL BSR and CQI deadlock "
                   "prevention")
    {
    }

  private:
    static constexpr uint16_t kRnti = EmtcPhyLoopbackRig::kRnti; ///< Default connected UE C-RNTI

    /**
     * @brief Captured UL_PUCCH control message observed on the passive UL spectrum probe.
     */
    struct CapturedUlCtrl
    {
        Time rxEndTime;                                    ///< Probe EndRx timestamp
        EmtcControlMessage::MessageType msgType{
            EmtcControlMessage::MessageType::BSR};         ///< Decoded control message type
        uint16_t rnti{0};                                  ///< Source UE RNTI on UL_PUCCH
        uint32_t bufferBytes{0};                           ///< Reported BSR bytes (0 for CQI)
    };

    /**
     * @brief Attach passive UL_PUCCH control capture callback on an EmtcPhyLoopbackRig.
     *
     * @param rig PHY loopback rig owning ulProbeSpec.
     * @param out Destination vector (must outlive @p rig).
     */
    static void AttachUlControlProbe(EmtcPhyLoopbackRig& rig, std::vector<CapturedUlCtrl>* out)
    {
        rig.ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
            +[](std::vector<CapturedUlCtrl>* dst,
                Ptr<const EmtcSpectrumSignalParameters> params,
                double /*rawSinrLinear*/,
                double /*rxPowerDbm*/) {
                if (!dst || !params || params->signalType != EmtcSignalType::UL_PUCCH)
                {
                    return;
                }
                for (const auto& msg : params->ctrlMsgList)
                {
                    if (!msg)
                    {
                        continue;
                    }
                    uint32_t bufBytes = 0;
                    if (msg->GetMessageType() == EmtcControlMessage::MessageType::BSR)
                    {
                        auto bsr = DynamicCast<EmtcBsrMessage>(msg);
                        if (bsr)
                        {
                            bufBytes = bsr->bufferBytes;
                        }
                    }
                    dst->push_back(CapturedUlCtrl{Simulator::Now(),
                                                  msg->GetMessageType(),
                                                  params->rnti,
                                                  bufBytes});
                }
            },
            out));
    }

    /**
     * @brief Count captured UL_PUCCH messages matching a specific message type.
     *
     * @param captured Captured UL control trace.
     * @param type Target EmtcControlMessage::MessageType.
     * @param minTime Optional lower bound on rxEndTime (inclusive).
     * @return Number of matching UL_PUCCH control messages.
     */
    static std::size_t CountCapturedUlCtrl(const std::vector<CapturedUlCtrl>& captured,
                                           EmtcControlMessage::MessageType type,
                                           Time minTime = Seconds(0.0))
    {
        std::size_t count = 0;
        for (const auto& entry : captured)
        {
            if (entry.msgType == type && entry.rxEndTime >= minTime)
            {
                ++count;
            }
        }
        return count;
    }

    /**
     * @brief Create a BSR control message.
     *
     * @param rnti UE C-RNTI.
     * @param bytes Queued UL buffer size in bytes.
     * @return EmtcBsrMessage instance.
     */
    static Ptr<EmtcBsrMessage> MakeBsr(uint16_t rnti, uint32_t bytes = 128)
    {
        auto bsr = Create<EmtcBsrMessage>();
        bsr->rnti = rnti;
        bsr->bufferBytes = bytes;
        return bsr;
    }

    /**
     * @brief Create a CQI measurement report control message.
     *
     * @param rnti UE C-RNTI.
     * @return EmtcCqiReportMessage instance.
     */
    static Ptr<EmtcCqiReportMessage> MakeCqi(uint16_t rnti)
    {
        auto cqi = Create<EmtcCqiReportMessage>();
        cqi->rnti = rnti;
        cqi->rsrpDbm = -95.0;
        cqi->sinrDb = 15.0;
        cqi->recommendedMcs = 9;
        cqi->recommendedReps = 1;
        return cqi;
    }

    /**
     * @brief Build one repetition subframe of a multi-repetition DL signal across any DL channel.
     *
     * @param signalType DL_BROADCAST, DL_MPDCCH, DL_PDSCH, or DL_CONTROL.
     * @param targetRnti Unicast C-RNTI (or 0 for broadcast / RAR / IMSI paging).
     * @param logicalSf Logical bundle start subframe.
     * @param repIdx Zero-based repetition index (0..totalReps-1).
     * @param totalReps Total repetitions R in the bundle.
     * @param harqProcId HARQ process ID (for MPDCCH / PDSCH).
     * @param isRar True for non-HARQ Msg2 RAR (RA-RNTI, signal rnti=0).
     * @param pdschSfForDci Scheduled PDSCH subframe carried inside MPDCCH_DL_DCI.
     * @return Configured EmtcSpectrumSignalParameters for one 1 ms subframe.
     */
    static Ptr<EmtcSpectrumSignalParameters> MakeMultiRepDlSignal(EmtcSignalType signalType,
                                                                  uint16_t targetRnti,
                                                                  uint64_t logicalSf,
                                                                  uint16_t repIdx,
                                                                  uint16_t totalReps,
                                                                  uint8_t harqProcId = 0,
                                                                  bool isRar = false,
                                                                  uint64_t pdschSfForDci = 0)
    {
        std::vector<uint16_t> prbs =
            EmtcCommon::GetAllocatedPrbs(0,
                                         1,
                                         EMTC_PRBS_PER_NARROWBAND,
                                         EmtcPhyLoopbackRig::kSystemPrbs);
        auto sig = Create<EmtcSpectrumSignalParameters>();
        sig->signalType = signalType;
        sig->cellId = EmtcPhyLoopbackRig::kCellId;
        sig->rnti = (signalType == EmtcSignalType::DL_BROADCAST || isRar) ? 0 : targetRnti;
        sig->narrowbandIndex = 0;
        sig->activePrbs = prbs;
        sig->harqProcessId = (signalType == EmtcSignalType::DL_BROADCAST) ? 0 : harqProcId;
        sig->ndi = true;
        sig->mcs = 0;
        sig->tbsBytes = 19;
        sig->repetitionIndex = repIdx;
        sig->totalRepetitions = totalReps;
        sig->isRar = isRar;
        sig->ceMode = EmtcCeMode::CE_MODE_A;
        sig->ueCategory = EmtcUeCategory::CAT_M1;
        sig->logicalSubframe = logicalSf;
        sig->duration = MilliSeconds(EMTC_TTI_MS);
        sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(
            EmtcPhyLoopbackRig::kDlFreqHz,
            EmtcPhyLoopbackRig::kSystemPrbs,
            43.0,
            prbs);

        if (repIdx + 1 >= totalReps)
        {
            if (signalType == EmtcSignalType::DL_BROADCAST)
            {
                auto sib1 = Create<EmtcSib1BrMessage>();
                sib1->cellId = EmtcPhyLoopbackRig::kCellId;
                sib1->systemPrbs = EmtcPhyLoopbackRig::kSystemPrbs;
                sib1->carrierFreqHz = EmtcPhyLoopbackRig::kDlFreqHz;
                sib1->enbTxPowerDbm = 43.0;
                sig->ctrlMsgList.push_back(sib1);
            }
            else if (signalType == EmtcSignalType::DL_MPDCCH)
            {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant.rnti = targetRnti;
                dci->grant.direction = EmtcDirection::DOWNLINK;
                dci->grant.ceMode = EmtcCeMode::CE_MODE_A;
                dci->grant.harqProcessId = harqProcId;
                dci->grant.ndi = true;
                dci->grant.mcs = 0;
                dci->grant.tbsBytes = 19;
                dci->grant.startNarrowband = 0;
                dci->grant.mpdcchStartNarrowband = 0;
                dci->grant.numNarrowbands = 1;
                dci->grant.numPrbs = EMTC_PRBS_PER_NARROWBAND;
                dci->grant.mpdcchRepetitions = totalReps;
                dci->grant.dataRepetitions = totalReps;
                dci->grant.mpdcchStartAbsSf = logicalSf;
                dci->grant.mpdcchEndAbsSf = logicalSf + totalReps - 1;
                const uint64_t dataSf = (pdschSfForDci > 0) ? pdschSfForDci : (logicalSf + 2);
                dci->grant.dataStartAbsSf = dataSf;
                dci->grant.dataEndAbsSf = dataSf + totalReps - 1;
                dci->grant.isRar = isRar;
                sig->ctrlMsgList.push_back(dci);
            }
            else if (signalType == EmtcSignalType::DL_PDSCH)
            {
                if (isRar)
                {
                    auto rar = Create<EmtcRachRarMessage>();
                    rar->preambleId = 1;
                    rar->targetImsi = 1;
                    rar->tempCRnti = targetRnti;
                    sig->ctrlMsgList.push_back(rar);
                }
                else
                {
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(19));
                    sig->packetBurst = burst;
                }
            }
            else if (signalType == EmtcSignalType::DL_CONTROL)
            {
                if (targetRnti == 0)
                {
                    auto paging = Create<EmtcPagingMessage>();
                    paging->imsi = 1;
                    paging->rnti = 0;
                    sig->ctrlMsgList.push_back(paging);
                }
                else
                {
                    auto ta = Create<EmtcTaCommandMessage>();
                    ta->rnti = targetRnti;
                    ta->taAdjustmentUs = 0.0;
                    ta->activationAbsSf = logicalSf + 10;
                    sig->ctrlMsgList.push_back(ta);
                }
            }
        }
        return sig;
    }

    /**
     * @brief Schedule a subset [0, countToSend) of repetitions of a multi-rep DL bundle.
     *
     * @param rig PHY loopback rig owning enbDlSpec.
     * @param startTime Transmission start time of repetition 0.
     * @param signalType DL channel type.
     * @param targetRnti Target RNTI (or 0 for broadcast / RAR / paging).
     * @param logicalSf Logical bundle start subframe.
     * @param totalReps Total repetition factor R advertised in signal metadata.
     * @param countToSend Number of repetitions to actually transmit (1..totalReps).
     * @param harqProcId HARQ process ID.
     * @param isRar True for non-HARQ Msg2 RAR.
     * @param pdschSfForDci Scheduled PDSCH subframe for MPDCCH_DL_DCI.
     */
    static void ScheduleMultiRepDlBundle(EmtcPhyLoopbackRig& rig,
                                         Time startTime,
                                         EmtcSignalType signalType,
                                         uint16_t targetRnti,
                                         uint64_t logicalSf,
                                         uint16_t totalReps,
                                         uint16_t countToSend,
                                         uint8_t harqProcId = 0,
                                         bool isRar = false,
                                         uint64_t pdschSfForDci = 0)
    {
        for (uint16_t r = 0; r < countToSend; ++r)
        {
            Ptr<EmtcSpectrumSignalParameters> sig = MakeMultiRepDlSignal(signalType,
                                                                         targetRnti,
                                                                         logicalSf,
                                                                         r,
                                                                         totalReps,
                                                                         harqProcId,
                                                                         isRar,
                                                                         pdschSfForDci);
            Simulator::Schedule(startTime + MilliSeconds(r),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                sig);
        }
    }

    /**
     * @brief Verify active multi-rep DL bundle still blocks unscheduled HD-FDD BSR/CQI while
     *        in progress, then allows BSR/CQI cleanly once completed (plus FD-FDD control case).
     */
    void VerifyActiveBundleProtectionAndNormalCompletion()
    {
        // 1a. With 0 ms HdFddSwitchGuard, mid-bundle blocking at t=11.5 ms relies solely on the
        // active m_dlAccumulators entry (m_rxBusyUntil=11.0 ms already elapsed), then succeeds
        // after final repetition completes at t=14.0 ms.
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            uint32_t mpdcchDecoded = 0;
            bool bsrDuringActive = true;
            bool cqiDuringActive = true;
            bool bsrAfterComplete = false;
            bool cqiAfterComplete = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, Seconds(0));
            AttachUlControlProbe(rig, &ulCtrl);

            rig.uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                +[](uint32_t* count,
                    Ptr<EmtcControlMessage> msg,
                    double /*rsrp*/,
                    double /*sinr*/) {
                    if (count && msg &&
                        msg->GetMessageType() == EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
                    {
                        ++(*count);
                    }
                },
                &mpdcchDecoded));

            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     EmtcSignalType::DL_MPDCCH,
                                     kRnti,
                                     10,
                                     4,
                                     4,
                                     0,
                                     false,
                                     16);

            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(500), [&]() {
                bsrDuringActive =
                    rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                cqiDuringActive =
                    rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(14) + MicroSeconds(500), [&]() {
                bsrAfterComplete =
                    rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(21) + MicroSeconds(500), [&]() {
                cqiAfterComplete =
                    rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(26));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(mpdcchDecoded,
                                  1u,
                                  "1a: 4-rep DL_MPDCCH bundle must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(bsrDuringActive,
                                  false,
                                  "1a: Active HD-FDD DL bundle must defer unscheduled UL BSR");
            NS_TEST_EXPECT_MSG_EQ(cqiDuringActive,
                                  false,
                                  "1a: Active HD-FDD DL bundle must defer unscheduled UL CQI");
            NS_TEST_EXPECT_MSG_EQ(bsrAfterComplete,
                                  true,
                                  "1a: HD-FDD UL BSR must succeed once active DL bundle completes");
            NS_TEST_EXPECT_MSG_EQ(cqiAfterComplete,
                                  true,
                                  "1a: HD-FDD UL CQI must succeed once active DL bundle completes");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  "1a: Exactly 1 UL_PUCCH BSR transmitted after bundle completion");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                "1a: Exactly 1 UL_PUCCH CQI transmitted after bundle completion");
        }

        // 1b. With default 1 ms HdFddSwitchGuard after clean 4-rep DL_PDSCH [10, 14):
        // blocked during 1 ms RX->TX guard at t=14.5 ms, allowed at t=15.0 ms.
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            uint32_t dataDecoded = 0;
            bool bsrDuringGuard = true;
            bool bsrAfterGuard = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
            AttachUlControlProbe(rig, &ulCtrl);

            rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                +[](uint32_t* count,
                    uint8_t /*harqId*/,
                    bool ok,
                    Ptr<PacketBurst> /*burst*/,
                    double /*sinr*/,
                    double /*bler*/,
                    uint16_t /*reps*/) {
                    if (count && ok)
                    {
                        ++(*count);
                    }
                },
                &dataDecoded));

            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(5),
                                     EmtcSignalType::DL_MPDCCH,
                                     kRnti,
                                     5,
                                     1,
                                     1,
                                     0,
                                     false,
                                     10);
            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     EmtcSignalType::DL_PDSCH,
                                     kRnti,
                                     10,
                                     4,
                                     4,
                                     0,
                                     false);

            Simulator::Schedule(MilliSeconds(14) + MicroSeconds(500), [&]() {
                bsrDuringGuard =
                    rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(15), [&]() {
                bsrAfterGuard =
                    rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(dataDecoded, 1u, "1b: 4-rep DL_PDSCH must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(bsrDuringGuard,
                                  false,
                                  "1b: Unscheduled BSR inside 1 ms RX->TX guard must be deferred");
            NS_TEST_EXPECT_MSG_EQ(bsrAfterGuard,
                                  true,
                                  "1b: Unscheduled BSR at exact 1 ms RX->TX guard must succeed");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  "1b: Post-guard UL_PUCCH BSR transmitted");
        }

        // 1c. FD-FDD control case: unscheduled BSR is permitted mid-DL-bundle with zero drops.
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            uint32_t mpdcchDecoded = 0;
            bool bsrMidBundle = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::FD_FDD, MilliSeconds(1));
            AttachUlControlProbe(rig, &ulCtrl);

            rig.uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                +[](uint32_t* count,
                    Ptr<EmtcControlMessage> msg,
                    double /*rsrp*/,
                    double /*sinr*/) {
                    if (count && msg &&
                        msg->GetMessageType() == EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
                    {
                        ++(*count);
                    }
                },
                &mpdcchDecoded));

            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     EmtcSignalType::DL_MPDCCH,
                                     kRnti,
                                     10,
                                     4,
                                     4,
                                     0,
                                     false,
                                     16);
            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(500), [&]() {
                bsrMidBundle =
                    rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                bsrMidBundle,
                true,
                "1c: FD-FDD must allow UL BSR during active DL repetition bundle");
            NS_TEST_EXPECT_MSG_EQ(mpdcchDecoded,
                                  1u,
                                  "1c: FD-FDD DL bundle must still decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetHdFddConflictDropCount(),
                                  0u,
                                  "1c: FD-FDD must incur zero HD-FDD conflict drops");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  "1c: FD-FDD UL_PUCCH BSR transmitted");
        }
    }

    /**
     * @brief Verify mid-bundle HD-FDD UL->DL collision dropping final repetition(s) of
     *        DL_MPDCCH, DL_PDSCH, and DL_CONTROL does not leak m_dlAccumulators or deadlock
     *        subsequent HD-FDD UL BSR and CQI (3GPP TS 36.213 Sec. 4.3 / TS 36.321 Sec. 5.4.5).
     */
    void VerifyHdFddMidBundleCollisionClearsAccumulator()
    {
        // 2a. 4-rep unicast DL_MPDCCH [10, 14): UL PUSCH at [12, 13) drops reps 2 & 3.
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            uint32_t ctrlDecoded = 0;
            bool bsrOk = false;
            bool cqiOk = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
            AttachUlControlProbe(rig, &ulCtrl);

            rig.uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                +[](uint32_t* count,
                    Ptr<EmtcControlMessage> /*msg*/,
                    double /*rsrp*/,
                    double /*sinr*/) {
                    if (count)
                    {
                        ++(*count);
                    }
                },
                &ctrlDecoded));

            // Schedule UL grant at t=11.001 ms (after rep 1 StartTx at t=11.0 ms queued its
            // EndRx at t=12.0 ms) so HD-FDD RX->TX guard places UL TX at [12, 13) strictly after
            // rep 1 completes, dropping exactly reps 2 & 3 [12, 14).
            EmtcSchedulingGrant ulGrant = rig.MakeUlGrant(11, 1, 0);
            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(1), [phy = rig.uePhy, ulGrant]() {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(ulGrant.tbsBytes));
                phy->SendUlData(ulGrant, burst);
            });
            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     EmtcSignalType::DL_MPDCCH,
                                     kRnti,
                                     10,
                                     4,
                                     4,
                                     0,
                                     false,
                                     16);

            Simulator::Schedule(MilliSeconds(22), [&]() {
                bsrOk = rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(27), [&]() {
                cqiOk = rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(32));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetHdFddConflictDropCount(),
                                  2u,
                                  "2a: UL TX at [12,13) must drop reps 2 & 3 of 4-rep DL_MPDCCH");
            NS_TEST_EXPECT_MSG_EQ(ctrlDecoded,
                                  0u,
                                  "2a: Collided DL_MPDCCH without final rep must not decode");
            NS_TEST_EXPECT_MSG_EQ(
                bsrOk,
                true,
                "2a: HD-FDD UL BSR must not deadlock after mid-bundle MPDCCH drop");
            NS_TEST_EXPECT_MSG_EQ(
                cqiOk,
                true,
                "2a: HD-FDD UL CQI must not deadlock after mid-bundle MPDCCH drop");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  "2a: Post-collision UL_PUCCH BSR must be transmitted on air");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                "2a: Post-collision UL_PUCCH CQI must be transmitted on air");
        }

        // 2b. 4-rep authorized DL_PDSCH [10, 14): UL PUSCH at [13, 14) drops ONLY final rep 3.
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            uint32_t dataDecoded = 0;
            bool bsrOk = false;
            bool cqiOk = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
            AttachUlControlProbe(rig, &ulCtrl);

            rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                +[](uint32_t* count,
                    uint8_t /*harqId*/,
                    bool /*ok*/,
                    Ptr<PacketBurst> /*burst*/,
                    double /*sinr*/,
                    double /*bler*/,
                    uint16_t /*reps*/) {
                    if (count)
                    {
                        ++(*count);
                    }
                },
                &dataDecoded));

            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(2),
                                     EmtcSignalType::DL_MPDCCH,
                                     kRnti,
                                     2,
                                     1,
                                     1,
                                     1,
                                     false,
                                     10);
            // Schedule UL grant at t=12.001 ms (after rep 2 StartTx at t=12.0 ms queued its
            // EndRx at t=13.0 ms) so HD-FDD RX->TX guard places UL TX at [13, 14) strictly after
            // rep 2 completes, dropping only final rep 3 [13, 14).
            EmtcSchedulingGrant ulGrant = rig.MakeUlGrant(12, 1, 0);
            Simulator::Schedule(MilliSeconds(12) + MicroSeconds(1), [phy = rig.uePhy, ulGrant]() {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(ulGrant.tbsBytes));
                phy->SendUlData(ulGrant, burst);
            });
            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     EmtcSignalType::DL_PDSCH,
                                     kRnti,
                                     10,
                                     4,
                                     4,
                                     1,
                                     false);

            Simulator::Schedule(MilliSeconds(22), [&]() {
                bsrOk = rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(27), [&]() {
                cqiOk = rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(32));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetHdFddConflictDropCount(),
                                  1u,
                                  "2b: UL TX at [13,14) must drop final rep 3 of 4-rep DL_PDSCH");
            NS_TEST_EXPECT_MSG_EQ(dataDecoded,
                                  0u,
                                  "2b: Collided DL_PDSCH missing final rep must not deliver TB");
            NS_TEST_EXPECT_MSG_EQ(bsrOk,
                                  true,
                                  "2b: HD-FDD UL BSR must not deadlock after final-rep PDSCH drop");
            NS_TEST_EXPECT_MSG_EQ(cqiOk,
                                  true,
                                  "2b: HD-FDD UL CQI must not deadlock after final-rep PDSCH drop");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  "2b: Post-collision UL_PUCCH BSR transmitted");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                "2b: Post-collision UL_PUCCH CQI transmitted");
        }

        // 2c. 4-rep unicast DL_CONTROL collided at [12, 14), followed by a clean 4-rep DL_MPDCCH
        // at [30, 34): completing the later bundle must not mask a leaked earlier DL_CONTROL entry.
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            uint32_t taDecoded = 0;
            uint32_t mpdcchDecoded = 0;
            bool bsrOk = false;
            bool cqiOk = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
            AttachUlControlProbe(rig, &ulCtrl);

            rig.uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                +[](uint32_t* taCnt,
                    uint32_t* dciCnt,
                    Ptr<EmtcControlMessage> msg,
                    double /*rsrp*/,
                    double /*sinr*/) {
                    if (!msg)
                    {
                        return;
                    }
                    if (msg->GetMessageType() == EmtcControlMessage::MessageType::TA_COMMAND)
                    {
                        ++(*taCnt);
                    }
                    else if (msg->GetMessageType() ==
                             EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
                    {
                        ++(*dciCnt);
                    }
                },
                &taDecoded,
                &mpdcchDecoded));

            // Schedule UL grant at t=11.001 ms (after rep 1 StartTx at t=11.0 ms queued its
            // EndRx at t=12.0 ms) so HD-FDD RX->TX guard places UL TX at [12, 13) strictly after
            // rep 1 completes, dropping exactly reps 2 & 3 [12, 14).
            EmtcSchedulingGrant ulGrant = rig.MakeUlGrant(11, 1, 0);
            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(1), [phy = rig.uePhy, ulGrant]() {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(ulGrant.tbsBytes));
                phy->SendUlData(ulGrant, burst);
            });
            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     EmtcSignalType::DL_CONTROL,
                                     kRnti,
                                     10,
                                     4,
                                     4);
            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(30),
                                     EmtcSignalType::DL_MPDCCH,
                                     kRnti,
                                     30,
                                     4,
                                     4,
                                     2,
                                     false,
                                     36);

            Simulator::Schedule(MilliSeconds(42), [&]() {
                bsrOk = rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(46), [&]() {
                cqiOk = rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(52));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetHdFddConflictDropCount(),
                                  2u,
                                  "2c: UL TX at [12,13) must drop reps 2 & 3 of 4-rep DL_CONTROL");
            NS_TEST_EXPECT_MSG_EQ(taDecoded, 0u, "2c: Collided DL_CONTROL must not decode");
            NS_TEST_EXPECT_MSG_EQ(mpdcchDecoded,
                                  1u,
                                  "2c: Subsequent clean 4-rep DL_MPDCCH must decode");
            NS_TEST_EXPECT_MSG_EQ(bsrOk,
                                  true,
                                  "2c: HD-FDD UL BSR must succeed after collided DL_CONTROL");
            NS_TEST_EXPECT_MSG_EQ(cqiOk,
                                  true,
                                  "2c: HD-FDD UL CQI must succeed after collided DL_CONTROL");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  "2c: UL_PUCCH BSR transmitted");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                "2c: UL_PUCCH CQI transmitted");
        }
    }

    /**
     * @brief Verify truncated / incomplete multi-rep DL bundles whose final repetitions never
     *        arrive expire and unblock HD-FDD UL BSR/CQI across all DL signal types and R values.
     */
    void VerifyTruncatedIncompleteBundlesExpireAcrossAllChannelTypes()
    {
        struct TruncatedCase
        {
            const char* label;
            EmtcSignalType signalType;
            uint16_t targetRnti;
            bool isRar;
            bool needsMpdcchAuth;
            uint16_t totalReps;
            uint16_t repsSent;
            uint64_t bsrCheckMs;
            uint64_t cqiCheckMs;
        };

        const std::vector<TruncatedCase> cases = {
            {"E1 unicast DL_MPDCCH R=4",
             EmtcSignalType::DL_MPDCCH,
             kRnti,
             false,
             false,
             4,
             1,
             25,
             30},
            {"E2 authorized unicast DL_PDSCH R=4",
             EmtcSignalType::DL_PDSCH,
             kRnti,
             false,
             true,
             4,
             2,
             25,
             30},
            {"E3 unicast DL_CONTROL R=4",
             EmtcSignalType::DL_CONTROL,
             kRnti,
             false,
             false,
             4,
             1,
             25,
             30},
            {"E4 paging DL_CONTROL rnti=0 R=4",
             EmtcSignalType::DL_CONTROL,
             0,
             false,
             false,
             4,
             1,
             25,
             30},
            {"E5 multi-rep DL_BROADCAST rnti=0 R=4",
             EmtcSignalType::DL_BROADCAST,
             0,
             false,
             false,
             4,
             2,
             25,
             30},
            {"E6 RAR DL_MPDCCH rnti=0 R=4",
             EmtcSignalType::DL_MPDCCH,
             kRnti,
             true,
             false,
             4,
             1,
             25,
             30},
            {"E7 authorized RAR DL_PDSCH rnti=0 R=4",
             EmtcSignalType::DL_PDSCH,
             kRnti,
             true,
             true,
             4,
             1,
             25,
             30},
            {"E8 long CE Mode B unicast DL_MPDCCH R=32",
             EmtcSignalType::DL_MPDCCH,
             kRnti,
             false,
             false,
             32,
             1,
             55,
             60},
        };

        for (const auto& tc : cases)
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            bool bsrOk = false;
            bool cqiOk = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
            AttachUlControlProbe(rig, &ulCtrl);

            if (tc.needsMpdcchAuth)
            {
                ScheduleMultiRepDlBundle(rig,
                                         MilliSeconds(2),
                                         EmtcSignalType::DL_MPDCCH,
                                         tc.targetRnti,
                                         2,
                                         1,
                                         1,
                                         0,
                                         tc.isRar,
                                         10);
            }

            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     tc.signalType,
                                     tc.targetRnti,
                                     10,
                                     tc.totalReps,
                                     tc.repsSent,
                                     0,
                                     tc.isRar,
                                     16);

            Simulator::Schedule(MilliSeconds(tc.bsrCheckMs), [&]() {
                bsrOk = rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(tc.cqiCheckMs), [&]() {
                cqiOk = rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(tc.cqiCheckMs + 5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetHdFddConflictDropCount(),
                                  0u,
                                  tc.label << ": No HD-FDD UL->DL collision expected");
            NS_TEST_EXPECT_MSG_EQ(bsrOk,
                                  true,
                                  tc.label << ": Expired incomplete bundle must not block UL BSR");
            NS_TEST_EXPECT_MSG_EQ(cqiOk,
                                  true,
                                  tc.label << ": Expired incomplete bundle must not block UL CQI");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  tc.label << ": UL_PUCCH BSR must be transmitted after expiry");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                tc.label << ": UL_PUCCH CQI must be transmitted after expiry");
        }
    }

    /**
     * @brief Verify mid-bundle eDRX and PSM deep sleep drops (!IsReachableForDl()) do not leak
     *        rnti=0 or unicast DL accumulators across sleep and wake-up.
     */
    void VerifyMidBundleSleepEdrxAndPsmClearsAccumulator()
    {
        struct SleepCase
        {
            const char* label;
            bool usePsm;
            EmtcSignalType signalType;
            bool isRar;
        };

        const std::vector<SleepCase> cases = {
            {"4a eDRX sleep mid DL_BROADCAST R=4", false, EmtcSignalType::DL_BROADCAST, false},
            {"4b eDRX sleep mid DL_CONTROL paging R=4", false, EmtcSignalType::DL_CONTROL, false},
            {"4c PSM sleep mid RAR DL_MPDCCH R=4", true, EmtcSignalType::DL_MPDCCH, true},
        };

        for (const auto& sc : cases)
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            uint32_t ctrlDecoded = 0;
            bool asleepAt15 = false;
            bool bsrOk = false;
            bool cqiOk = false;

            // Declare powerModel holder after ulCtrl and before rig so RAII disposes pm first
            // (before Simulator::Destroy() in rig destructor).
            struct PowerHolder
            {
                Ptr<EmtcPowerSavingModel> pm;
                ~PowerHolder()
                {
                    if (pm)
                    {
                        pm->Dispose();
                        pm = nullptr;
                    }
                }
            };

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
            PowerHolder pmHolder{CreateObject<EmtcPowerSavingModel>()};
            if (sc.usePsm)
            {
                pmHolder.pm->SetPsmEnabled(true);
                pmHolder.pm->SetT3324(MilliSeconds(10));
                pmHolder.pm->SetT3412(MilliSeconds(100));
            }
            else
            {
                pmHolder.pm->SetEdrxEnabled(true);
                pmHolder.pm->SetPagingTimeWindow(MilliSeconds(10));
                pmHolder.pm->SetEdrxCycle(MilliSeconds(40));
            }

            rig.uePhy->SetPowerSavingModel(pmHolder.pm);
            rig.uePhy->SetRnti(0);
            AttachUlControlProbe(rig, &ulCtrl);

            rig.uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                +[](uint32_t* count,
                    Ptr<EmtcControlMessage> /*msg*/,
                    double /*rsrp*/,
                    double /*sinr*/) {
                    if (count)
                    {
                        ++(*count);
                    }
                },
                &ctrlDecoded));

            // Enter IDLE at t=1.5 ms so PTW/T3324 (10 ms) expires at t=11.5 ms, right after rep 0
            // finishes at t=11.0 ms and before reps 1..3 finish at t=12, 13, 14 ms.
            Simulator::Schedule(MilliSeconds(1) + MicroSeconds(500),
                                &EmtcPowerSavingModel::EnterIdle,
                                pmHolder.pm);

            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     sc.signalType,
                                     sc.isRar ? kRnti : 0,
                                     10,
                                     4,
                                     4,
                                     0,
                                     sc.isRar,
                                     16);

            Simulator::Schedule(MilliSeconds(15), [&]() {
                asleepAt15 = !pmHolder.pm->IsReachableForDl() &&
                             (sc.usePsm ? pmHolder.pm->IsInPsm() : pmHolder.pm->IsInEdrxSleep());
            });

            // Wake up and reconnect via SetRnti(kRnti) without an intervening SetRnti(0).
            Simulator::Schedule(MilliSeconds(25), [&]() {
                pmHolder.pm->WakeUpForMoData();
                pmHolder.pm->EnterConnected();
                rig.uePhy->SetRnti(kRnti);
            });
            Simulator::Schedule(MilliSeconds(26), [&]() {
                bsrOk = rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(30), [&]() {
                cqiOk = rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(35));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(asleepAt15,
                                  true,
                                  sc.label << ": UE must have entered deep sleep mid-bundle");
            NS_TEST_EXPECT_MSG_EQ(ctrlDecoded,
                                  0u,
                                  sc.label << ": Interrupted bundle must not decode during sleep");
            NS_TEST_EXPECT_MSG_EQ(bsrOk,
                                  true,
                                  sc.label << ": Post-wakeup HD-FDD UL BSR must not deadlock");
            NS_TEST_EXPECT_MSG_EQ(cqiOk,
                                  true,
                                  sc.label << ": Post-wakeup HD-FDD UL CQI must not deadlock");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  sc.label << ": Post-wakeup UL_PUCCH BSR transmitted");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                sc.label << ": Post-wakeup UL_PUCCH CQI transmitted");
        }
    }

    /**
     * @brief Verify RRC Release / RLF PHY reset via SetRnti(0) (3GPP TS 36.331 Sec. 5.3.8.3 &
     *        Sec. 5.3.11) immediately clears ALL m_dlAccumulators entries -- including rnti=0
     *        broadcast/RAR/paging entries and when m_rnti is already 0.
     */
    void VerifyRrcReleaseAndRlfPhyResetClearsAllAccumulators()
    {
        struct ResetCase
        {
            const char* label;
            uint16_t initialUeRnti;
            EmtcSignalType signalType;
            uint16_t targetRnti;
            bool isRar;
            bool needsMpdcchAuth;
        };

        const std::vector<ResetCase> cases = {
            {"5a connected SetRnti(0) clears DL_BROADCAST rnti=0",
             kRnti,
             EmtcSignalType::DL_BROADCAST,
             0,
             false,
             false},
            {"5b connected SetRnti(0) clears RAR DL_MPDCCH rnti=0",
             kRnti,
             EmtcSignalType::DL_MPDCCH,
             kRnti,
             true,
             false},
            {"5c connected SetRnti(0) clears RAR DL_PDSCH rnti=0",
             kRnti,
             EmtcSignalType::DL_PDSCH,
             kRnti,
             true,
             true},
            {"5d connected SetRnti(0) clears paging DL_CONTROL rnti=0",
             kRnti,
             EmtcSignalType::DL_CONTROL,
             0,
             false,
             false},
            {"5e idle m_rnti=0 SetRnti(0) clears RAR DL_MPDCCH rnti=0",
             0,
             EmtcSignalType::DL_MPDCCH,
             kRnti,
             true,
             false},
            {"5f idle m_rnti=0 SetRnti(0) clears DL_BROADCAST rnti=0",
             0,
             EmtcSignalType::DL_BROADCAST,
             0,
             false,
             false},
        };

        // Use 0 ms switch guard and check at t=11.2 ms (before SetRnti(0)) vs t=11.5 ms
        // (immediately after SetRnti(0) -> SetRnti(kRnti+1)), strictly before rep 1 [11, 12)
        // of the R=32 bundle would even complete so timeout-only cleanup cannot mask SetRnti(0).
        for (const auto& rc : cases)
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            bool bsrBeforeReset = true;
            bool bsrAfterReset = false;
            bool cqiAfterReset = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, Seconds(0));
            AttachUlControlProbe(rig, &ulCtrl);
            rig.uePhy->SetRnti(rc.initialUeRnti);

            if (rc.needsMpdcchAuth)
            {
                ScheduleMultiRepDlBundle(rig,
                                         MilliSeconds(2),
                                         EmtcSignalType::DL_MPDCCH,
                                         rc.targetRnti,
                                         2,
                                         1,
                                         1,
                                         0,
                                         rc.isRar,
                                         10);
            }

            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     rc.signalType,
                                     rc.targetRnti,
                                     10,
                                     32,
                                     1,
                                     0,
                                     rc.isRar,
                                     16);

            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(200), [&]() {
                bsrBeforeReset = rig.uePhy->SendUlControl(MakeBsr(rc.initialUeRnti),
                                                          0,
                                                          1,
                                                          EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(400), [&]() {
                rig.uePhy->SetRnti(0);
                rig.uePhy->SetRnti(kRnti + 1);
            });
            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(500), [&]() {
                bsrAfterReset =
                    rig.uePhy->SendUlControl(MakeBsr(kRnti + 1), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(13), [&]() {
                cqiAfterReset =
                    rig.uePhy->SendUlControl(MakeCqi(kRnti + 1), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(18));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                bsrBeforeReset,
                false,
                rc.label << ": Active R=32 accumulator must block BSR before SetRnti(0)");
            NS_TEST_EXPECT_MSG_EQ(
                bsrAfterReset,
                true,
                rc.label << ": SetRnti(0) PHY reset must immediately clear accumulator for BSR");
            NS_TEST_EXPECT_MSG_EQ(
                cqiAfterReset,
                true,
                rc.label << ": SetRnti(0) PHY reset must immediately clear accumulator for CQI");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  rc.label << ": Post-reset UL_PUCCH BSR transmitted");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                rc.label << ": Post-reset UL_PUCCH CQI transmitted");
        }

        // 5g. Same-RNTI reconnect (kRnti -> 0 -> kRnti) with default 1 ms HdFddSwitchGuard:
        // both unicast DL_MPDCCH (R=32) and DL_BROADCAST (R=32) entries cleared by SetRnti(0).
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            bool bsrOk = false;
            bool cqiOk = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
            AttachUlControlProbe(rig, &ulCtrl);

            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     EmtcSignalType::DL_MPDCCH,
                                     kRnti,
                                     10,
                                     32,
                                     1,
                                     0,
                                     false,
                                     50);
            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(11),
                                     EmtcSignalType::DL_BROADCAST,
                                     0,
                                     11,
                                     32,
                                     1);

            Simulator::Schedule(MilliSeconds(12) + MicroSeconds(500),
                                [&]() { rig.uePhy->SetRnti(0); });
            Simulator::Schedule(MilliSeconds(13) + MicroSeconds(100), [&]() {
                rig.uePhy->SetRnti(kRnti);
                bsrOk = rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(15), [&]() {
                cqiOk = rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                bsrOk,
                true,
                "5g: Same-RNTI reconnect after SetRnti(0) must allow HD-FDD UL BSR immediately "
                "after 1 ms guard");
            NS_TEST_EXPECT_MSG_EQ(
                cqiOk,
                true,
                "5g: Same-RNTI reconnect after SetRnti(0) must allow HD-FDD UL CQI");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  "5g: UL_PUCCH BSR transmitted");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                "5g: UL_PUCCH CQI transmitted");
        }
    }

    /**
     * @brief Verify mid-bundle NTN satellite visibility loss (!dlLink.isVisible) and NTN RLF
     *        recovery do not leak m_dlAccumulators entries or deadlock HD-FDD BSR/CQI once the
     *        satellite returns above minimum elevation (3GPP TS 36.331 Sec. 5.3.11).
     */
    void VerifyNtnVisibilityLossAndRlfRecovery()
    {
        // 6a. Mid-bundle NTN visibility loss without RNTI change (both unicast DL_MPDCCH and
        // rnti=0 DL_BROADCAST R=4 bundles).
        const std::vector<std::pair<const char*, EmtcSignalType>> ntnCases = {
            {"6a NTN visibility loss mid unicast DL_MPDCCH R=4", EmtcSignalType::DL_MPDCCH},
            {"6b NTN visibility loss mid DL_BROADCAST rnti=0 R=4", EmtcSignalType::DL_BROADCAST},
        };

        for (const auto& nc : ntnCases)
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            bool visibleDuringOutage = true;
            bool syncedAfterRecovery = false;
            bool bsrOk = false;
            bool cqiOk = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1), true);
            AttachUlControlProbe(rig, &ulCtrl);

            auto satMob =
                DynamicCast<GeocentricEcefMobilityModel>(rig.enbNode->GetObject<MobilityModel>());
            Ptr<MobilityModel> ueMob = rig.ueNode->GetObject<MobilityModel>();
            NS_TEST_ASSERT_MSG_NE(satMob, nullptr, "Expected GeocentricEcefMobilityModel on GEO");

            // Rep 0 finishes at t=11.0 ms while satellite is overhead; move below horizon at
            // t=11.2 ms so reps 1..3 finish at t=12, 13, 14 ms while !isVisible.
            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     nc.second,
                                     (nc.second == EmtcSignalType::DL_BROADCAST) ? 0 : kRnti,
                                     10,
                                     4,
                                     4,
                                     0,
                                     false,
                                     16);

            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(200), [&]() {
                satMob->SetGeographicPosition(Vector(0.0, 120.0, 35786000.0));
                visibleDuringOutage = rig.uePhy->GetCurrentNtnLinkState().isVisible;
            });

            Simulator::Schedule(MilliSeconds(30), [&]() {
                satMob->SetGeographicPosition(Vector(0.0, 0.0, 35786000.0));
                EmtcNtnSib31Config freshSib31 =
                    rig.ntnModel->BuildSib31Config(satMob,
                                                   EmtcNtnModel::GetEcefPosition(ueMob),
                                                   EmtcPhyLoopbackRig::kDlFreqHz);
                rig.uePhy->ApplySib31Config(freshSib31);
                syncedAfterRecovery = rig.uePhy->IsUlSynchronized();
            });

            Simulator::Schedule(MilliSeconds(35), [&]() {
                bsrOk = rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(40), [&]() {
                cqiOk = rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(45));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(visibleDuringOutage,
                                  false,
                                  nc.first << ": Satellite at 120 deg lon must be out of coverage");
            NS_TEST_EXPECT_MSG_EQ(syncedAfterRecovery,
                                  true,
                                  nc.first << ": UE must regain UL sync after fresh SIB31");
            NS_TEST_EXPECT_MSG_EQ(bsrOk,
                                  true,
                                  nc.first << ": Post-outage HD-FDD UL BSR must not deadlock");
            NS_TEST_EXPECT_MSG_EQ(cqiOk,
                                  true,
                                  nc.first << ": Post-outage HD-FDD UL CQI must not deadlock");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  nc.first << ": Post-outage UL_PUCCH BSR transmitted");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                nc.first << ": Post-outage UL_PUCCH CQI transmitted");
        }

        // 6c. NTN RLF callback -> SetRnti(0) during long R=32 RAR DL_MPDCCH (rnti=0), then fast
        // recovery at t=15 ms (well before t=42 ms bundle end).
        {
            std::vector<CapturedUlCtrl> ulCtrl;
            uint32_t rlfCallbacks = 0;
            bool bsrOk = false;
            bool cqiOk = false;

            EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1), true);
            AttachUlControlProbe(rig, &ulCtrl);

            auto satMob =
                DynamicCast<GeocentricEcefMobilityModel>(rig.enbNode->GetObject<MobilityModel>());
            Ptr<MobilityModel> ueMob = rig.ueNode->GetObject<MobilityModel>();
            NS_TEST_ASSERT_MSG_NE(satMob, nullptr, "Expected GeocentricEcefMobilityModel on GEO");

            rig.uePhy->SetNtnSyncStatusCallback(MakeBoundCallback(
                +[](EmtcUePhy* phy, uint32_t* rlfCnt, bool isVisible, bool /*isUlSynced*/) {
                    if (!isVisible && phy && rlfCnt)
                    {
                        ++(*rlfCnt);
                        phy->SetRnti(0);
                    }
                },
                PeekPointer(rig.uePhy),
                &rlfCallbacks));

            ScheduleMultiRepDlBundle(rig,
                                     MilliSeconds(10),
                                     EmtcSignalType::DL_MPDCCH,
                                     kRnti,
                                     10,
                                     32,
                                     2,
                                     0,
                                     true,
                                     50);

            Simulator::Schedule(MilliSeconds(11) + MicroSeconds(200), [&]() {
                satMob->SetGeographicPosition(Vector(0.0, 120.0, 35786000.0));
            });

            Simulator::Schedule(MilliSeconds(15), [&]() {
                satMob->SetGeographicPosition(Vector(0.0, 0.0, 35786000.0));
                EmtcNtnSib31Config freshSib31 =
                    rig.ntnModel->BuildSib31Config(satMob,
                                                   EmtcNtnModel::GetEcefPosition(ueMob),
                                                   EmtcPhyLoopbackRig::kDlFreqHz);
                rig.uePhy->ApplySib31Config(freshSib31);
                rig.uePhy->SetRnti(kRnti + 1);
            });

            Simulator::Schedule(MilliSeconds(16), [&]() {
                bsrOk = rig.uePhy->SendUlControl(MakeBsr(kRnti + 1), 0, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(20), [&]() {
                cqiOk = rig.uePhy->SendUlControl(MakeCqi(kRnti + 1), 0, 1, EmtcCeMode::CE_MODE_A);
            });

            Simulator::Stop(MilliSeconds(25));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rlfCallbacks,
                                  1u,
                                  "6c: Satellite visibility loss must fire NTN RLF callback");
            NS_TEST_EXPECT_MSG_EQ(
                bsrOk,
                true,
                "6c: Post-NTN-RLF reconnect must not deadlock HD-FDD UL BSR on rnti=0 RAR entry");
            NS_TEST_EXPECT_MSG_EQ(
                cqiOk,
                true,
                "6c: Post-NTN-RLF reconnect must not deadlock HD-FDD UL CQI on rnti=0 RAR entry");
            NS_TEST_EXPECT_MSG_EQ(CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR),
                                  1u,
                                  "6c: Post-NTN-RLF UL_PUCCH BSR transmitted");
            NS_TEST_EXPECT_MSG_EQ(
                CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::CQI_REPORT),
                1u,
                "6c: Post-NTN-RLF UL_PUCCH CQI transmitted");
        }
    }

    /**
     * @brief End-to-end HD-FDD cell verification: after a mid-bundle HD-FDD UL->DL collision drops
     *        reps 2 & 3 of a 4-rep DL_CONTROL bundle, EmtcUeMac event-triggered BSR, periodic CQI,
     *        UL grant scheduling, and UL RLC packet delivery must continue without deadlocking.
     */
    void VerifyEndToEndHdFddUlBsrCqiAndDataRecoveryAfterCollision()
    {
        std::vector<CapturedUlCtrl> ulCtrl;
        uint32_t ulRxTotal = 0;
        uint32_t ulRxAt50 = 0;
        uint64_t ulGrantsAt50 = 0;
        uint64_t ulGrantsTotal = 0;
        uint64_t dropsAt72 = 0;
        uint64_t taAppliedAt72 = 0;

        {
            struct E2eCellGuard
            {
                NodeContainer enbNodes;
                NodeContainer ueNodes;
                NetDeviceContainer enbDevs;
                NetDeviceContainer ueDevs;
                Ptr<MultiModelSpectrumChannel> dlCh;
                Ptr<MultiModelSpectrumChannel> ulCh;
                Ptr<EmtcSpectrumPhy> ulProbeSpec;
                Ptr<EmtcHelper> helper;

                ~E2eCellGuard()
                {
                    if (ulProbeSpec)
                    {
                        ulProbeSpec->SetRxEndCallback(
                            MakeNullCallback<void,
                                             Ptr<const EmtcSpectrumSignalParameters>,
                                             double,
                                             double>());
                        ulProbeSpec->Dispose();
                        ulProbeSpec = nullptr;
                    }
                    for (uint32_t i = 0; i < enbDevs.GetN(); ++i)
                    {
                        enbDevs.Get(i)->Dispose();
                    }
                    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
                    {
                        ueDevs.Get(i)->Dispose();
                    }
                    if (dlCh)
                    {
                        dlCh->Dispose();
                        dlCh = nullptr;
                    }
                    if (ulCh)
                    {
                        ulCh->Dispose();
                        ulCh = nullptr;
                    }
                    helper = nullptr;
                    enbDevs = NetDeviceContainer();
                    ueDevs = NetDeviceContainer();
                    enbNodes = NodeContainer();
                    ueNodes = NodeContainer();
                    Simulator::Destroy();
                }
            } cell;

            cell.enbNodes.Create(1);
            cell.ueNodes.Create(1);

            MobilityHelper mob;
            Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
            pos->Add(Vector(0.0, 0.0, 25.0));
            pos->Add(Vector(100.0, 0.0, 1.5));
            mob.SetPositionAllocator(pos);
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(cell.enbNodes);
            mob.Install(cell.ueNodes);

            Ptr<MobilityModel> enbMob = cell.enbNodes.Get(0)->GetObject<MobilityModel>();
            Ptr<MobilityModel> ueMob = cell.ueNodes.Get(0)->GetObject<MobilityModel>();

            cell.dlCh = CreateObject<MultiModelSpectrumChannel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(100.0);
            dlLoss->SetLoss(enbMob, ueMob, 100.0, true);
            cell.dlCh->AddPropagationLossModel(dlLoss);

            cell.ulCh = CreateObject<MultiModelSpectrumChannel>();
            auto ulLoss = CreateObject<MatrixPropagationLossModel>();
            ulLoss->SetDefaultLoss(100.0);
            ulLoss->SetLoss(enbMob, ueMob, 100.0, true);
            cell.ulCh->AddPropagationLossModel(ulLoss);

            cell.helper = CreateObject<EmtcHelper>();
            cell.helper->SetCarrierConfiguration(EmtcPhyLoopbackRig::kDlFreqHz,
                                                 EmtcPhyLoopbackRig::kUlFreqHz,
                                                 EmtcPhyLoopbackRig::kSystemPrbs);
            cell.helper->SetSchedulerType("ns3::EmtcRrScheduler");
            cell.helper->SetChannels(cell.dlCh, cell.ulCh);
            cell.helper->SetEnbAntennaGainDbi(0.0);
            cell.helper->SetUeAntennaGainDbi(0.0);
            cell.helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);
            cell.helper->SetHarqConfiguration(8, 3, true);

            cell.enbDevs = cell.helper->InstallEnbDevice(cell.enbNodes);
            cell.ueDevs = cell.helper->InstallUeDevice(cell.ueNodes);
            cell.helper->AssignStreams(cell.enbDevs, 6100);
            cell.helper->AssignStreams(cell.ueDevs, 6150);

            auto enbDev = DynamicCast<EmtcEnbNetDevice>(cell.enbDevs.Get(0));
            auto ueDev = DynamicCast<EmtcUeNetDevice>(cell.ueDevs.Get(0));
            enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(100.0));
            ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(20)));

            cell.ulProbeSpec = CreateObject<EmtcSpectrumPhy>();
            auto probeAnt = CreateObject<IsotropicAntennaModel>();
            probeAnt->SetAttribute("Gain", DoubleValue(0.0));
            cell.ulProbeSpec->SetMobility(enbMob);
            cell.ulProbeSpec->SetChannel(cell.ulCh);
            cell.ulProbeSpec->SetAntenna(probeAnt);
            cell.ulProbeSpec->ConfigureSpectrum(EmtcPhyLoopbackRig::kUlFreqHz,
                                                EmtcPhyLoopbackRig::kSystemPrbs,
                                                5.0);
            cell.ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
                +[](std::vector<CapturedUlCtrl>* dst,
                    Ptr<const EmtcSpectrumSignalParameters> params,
                    double /*rawSinr*/,
                    double /*rxPower*/) {
                    if (!dst || !params || params->signalType != EmtcSignalType::UL_PUCCH)
                    {
                        return;
                    }
                    for (const auto& msg : params->ctrlMsgList)
                    {
                        if (!msg)
                        {
                            continue;
                        }
                        uint32_t bufBytes = 0;
                        if (msg->GetMessageType() == EmtcControlMessage::MessageType::BSR)
                        {
                            auto bsr = DynamicCast<EmtcBsrMessage>(msg);
                            if (bsr)
                            {
                                bufBytes = bsr->bufferBytes;
                            }
                        }
                        dst->push_back(CapturedUlCtrl{Simulator::Now(),
                                                      msg->GetMessageType(),
                                                      params->rnti,
                                                      bufBytes});
                    }
                },
                &ulCtrl));
            cell.ulCh->AddRx(cell.ulProbeSpec);

            enbDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                +[](uint32_t* count, Ptr<Packet> /*pkt*/, uint16_t /*rnti*/) {
                    if (count)
                    {
                        ++(*count);
                    }
                },
                &ulRxTotal));

            cell.helper->Attach(cell.ueDevs,
                                enbDev,
                                EmtcCeMode::CE_MODE_A,
                                EmtcCeLevel::CE_LEVEL_0);
            const uint16_t rnti = ueDev->GetRrc()->GetRnti();

            // Phase 1: baseline UL packet before any collision.
            Simulator::Schedule(MilliSeconds(5), [ueDev]() {
                ueDev->GetRrc()->SendUlData(Create<Packet>(80));
            });
            Simulator::Schedule(MilliSeconds(50), [&]() {
                ulRxAt50 = ulRxTotal;
                ulGrantsAt50 = enbDev->GetMac()->GetTotalUlGrants();
            });

            // Phase 2: mid-bundle HD-FDD UL->DL collision on a 4-rep DL_CONTROL [65, 69).
            // Scheduled UL_PUCCH at [67, 68) drops reps 2 & 3 [67, 69).
            Simulator::Schedule(MilliSeconds(63), [ueDev, rnti]() {
                ueDev->GetPhy()->SendUlControl(MakeCqi(rnti), 67, 1, EmtcCeMode::CE_MODE_A);
            });
            Simulator::Schedule(MilliSeconds(65), [enbDev, rnti]() {
                auto ta = Create<EmtcTaCommandMessage>();
                ta->rnti = rnti;
                ta->taAdjustmentUs = 0.0;
                ta->activationAbsSf = 80;
                enbDev->GetPhy()->SendDlControl(rnti, ta, 4);
            });
            Simulator::Schedule(MilliSeconds(72), [&]() {
                dropsAt72 = ueDev->GetPhy()->GetHdFddConflictDropCount();
                taAppliedAt72 = ueDev->GetMac()->GetAppliedTaCommands();
            });

            // Phase 3: enqueue 3 post-collision UL packets; periodic CQI and BSR must recover.
            Simulator::Schedule(MilliSeconds(105), [ueDev]() {
                ueDev->GetRrc()->SendUlData(Create<Packet>(80));
            });
            Simulator::Schedule(MilliSeconds(135), [ueDev]() {
                ueDev->GetRrc()->SendUlData(Create<Packet>(80));
            });
            Simulator::Schedule(MilliSeconds(165), [ueDev]() {
                ueDev->GetRrc()->SendUlData(Create<Packet>(80));
            });
            Simulator::Schedule(MilliSeconds(255), [&]() {
                ulGrantsTotal = enbDev->GetMac()->GetTotalUlGrants();
            });

            Simulator::Stop(MilliSeconds(260));
            Simulator::Run();
        }

        const std::size_t postCollisionBsr =
            CountCapturedUlCtrl(ulCtrl, EmtcControlMessage::MessageType::BSR, MilliSeconds(100));
        const std::size_t postCollisionCqi =
            CountCapturedUlCtrl(ulCtrl,
                                EmtcControlMessage::MessageType::CQI_REPORT,
                                MilliSeconds(80));

        NS_TEST_EXPECT_MSG_EQ(ulRxAt50, 1u, "7: Baseline pre-collision UL packet must be received");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            dropsAt72,
            2u,
            "7: Mid-bundle collision must drop reps 2 & 3 of 4-rep DL_CONTROL");
        NS_TEST_EXPECT_MSG_EQ(taAppliedAt72,
                              0u,
                              "7: Collided 4-rep DL_CONTROL TA command must not decode");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            postCollisionBsr,
            3u,
            "7: HD-FDD UE must transmit BSR for all 3 post-collision UL packets");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            postCollisionCqi,
            1u,
            "7: HD-FDD UE must resume periodic CQI after mid-bundle collision");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ulGrantsTotal,
            ulGrantsAt50 + 3u,
            "7: eNB must schedule UL grants for all 3 post-collision UL packets");
        NS_TEST_EXPECT_MSG_EQ(ulRxTotal,
                              4u,
                              "7: All 3 post-collision UL packets must be delivered to eNB RRC");
    }

    void DoRun() override
    {
        VerifyActiveBundleProtectionAndNormalCompletion();
        VerifyHdFddMidBundleCollisionClearsAccumulator();
        VerifyTruncatedIncompleteBundlesExpireAcrossAllChannelTypes();
        VerifyMidBundleSleepEdrxAndPsmClearsAccumulator();
        VerifyRrcReleaseAndRlfPhyResetClearsAllAccumulators();
        VerifyNtnVisibilityLossAndRlfRecovery();
        VerifyEndToEndHdFddUlBsrCqiAndDataRecoveryAfterCollision();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.321 Sec. 5.1.4 (RAR reception and multiplexing) and TS 36.213
 *        Sec. 6.1.1 & Sec. 9.1.5 (eMTC RAR, Msg3, and Msg4 narrowband and repetition scheduling)
 *        for simultaneous non-colliding RACH, UE PHY RAR accumulator isolation, and conflict-free
 *        coexistence with pre-reserved and connected-UE narrowband allocations.
 */
class EmtcSimultaneousRachRarAndSchedulingTestCase : public TestCase
{
  public:
    EmtcSimultaneousRachRarAndSchedulingTestCase()
        : TestCase("eMTC simultaneous non-colliding RACH RAR accumulator isolation and "
                   "conflict-free Msg2 Msg3 Msg4 scheduling")
    {
    }

  private:
    static constexpr double kDlFreqHz = 1.8e9;  ///< Downlink carrier frequency (Hz)
    static constexpr double kUlFreqHz = 1.71e9; ///< Uplink carrier frequency (Hz)
    static constexpr uint16_t kCellId = 1;      ///< Serving cell ID

    /**
     * @brief Captured DL control callback event from EmtcUePhy.
     */
    struct CapturedDlCtrlEvent
    {
        Time rxTime;                                          ///< Decode timestamp
        EmtcControlMessage::MessageType msgType{
            EmtcControlMessage::MessageType::RACH_RAR};       ///< Decoded message type
        uint8_t rarPreambleId{255};                           ///< RAR preambleId (255 if N/A)
        uint16_t rarTempCRnti{0};                             ///< RAR tempCRnti (0 if N/A)
        uint8_t dciStartNb{255};                              ///< MPDCCH DCI startNarrowband
        uint64_t dciDataStartSf{0};                           ///< MPDCCH DCI dataStartAbsSf
        bool dciIsRar{false};                                 ///< MPDCCH DCI isRar flag
        double combinedSinrDb{-200.0};                        ///< Reported combined SINR (dB)
    };

    /**
     * @brief Captured physical-layer subframe transmission from a passive EmtcSpectrumPhy probe.
     */
    struct CapturedRfTx
    {
        Time startTime;                                       ///< Subframe RX start time
        Time endTime;                                         ///< Subframe RX end time
        EmtcSignalType signalType{EmtcSignalType::DL_PDSCH};  ///< Physical channel type
        uint16_t rnti{0};                                     ///< Signal RNTI (0 for broadcast/RAR)
        uint64_t imsi{0};                                     ///< Optional UE IMSI
        uint8_t narrowbandIndex{0};                           ///< Active narrowband index
        std::vector<uint16_t> activePrbs;                     ///< Occupied PRBs in this subframe
        uint16_t repetitionIndex{0};                          ///< 0-based repetition index
        uint16_t totalRepetitions{1};                         ///< Total repetitions in bundle
        uint64_t logicalSubframe{0};                          ///< Scheduled bundle start subframe
        bool isRar{false};                                    ///< True for RAR MPDCCH / PDSCH
        std::vector<EmtcRachRarMessage> rarMsgs;              ///< Decoded RAR entries (if any)
        std::vector<EmtcSchedulingGrant> dciGrants;           ///< Decoded DCI grants (if any)
        bool hasPrach{false};                                 ///< True if PRACH preamble present
        uint8_t prachPreambleId{255};                         ///< PRACH preamble ID
        uint64_t prachStartAbsSf{0};                          ///< PRACH start subframe
        bool hasMsg3{false};                                  ///< True if Msg3 RRC request present
        uint16_t msg3TempCRnti{0};                            ///< Msg3 TC-RNTI
        bool hasMsg4{false};                                  ///< True if Msg4 RRC setup present
        uint16_t msg4Rnti{0};                                 ///< Msg4 confirmed C-RNTI
    };

    /**
     * @brief RAII cell container ensuring all probes, helpers, and simulator state are disposed
     *        before stack callback destinations go out of scope.
     */
    struct RachCellRig
    {
        NodeContainer enbNodes;              ///< eNB or satellite node container
        NodeContainer ueNodes;               ///< UE node container
        NetDeviceContainer enbDevs;          ///< Installed eNB devices
        NetDeviceContainer ueDevs;           ///< Installed UE devices
        Ptr<MultiModelSpectrumChannel> dlCh; ///< Downlink spectrum channel
        Ptr<MultiModelSpectrumChannel> ulCh; ///< Uplink spectrum channel
        Ptr<EmtcSpectrumPhy> dlProbeSpec;    ///< Passive DL spectrum probe
        Ptr<EmtcSpectrumPhy> ulProbeSpec;    ///< Passive UL spectrum probe
        Ptr<EmtcHelper> helper;              ///< eMTC helper
        Ptr<EmtcNtnHelper> ntnHelper;        ///< Optional NTN helper
        Ptr<EmtcNtnModel> ntnModel;          ///< Optional NTN channel model

        ~RachCellRig()
        {
            if (dlProbeSpec)
            {
                dlProbeSpec->SetRxEndCallback(
                    MakeNullCallback<void, Ptr<const EmtcSpectrumSignalParameters>, double, double>());
                dlProbeSpec->Dispose();
                dlProbeSpec = nullptr;
            }
            if (ulProbeSpec)
            {
                ulProbeSpec->SetRxEndCallback(
                    MakeNullCallback<void, Ptr<const EmtcSpectrumSignalParameters>, double, double>());
                ulProbeSpec->Dispose();
                ulProbeSpec = nullptr;
            }
            if (helper)
            {
                helper->Dispose();
                helper = nullptr;
            }
            if (ntnHelper)
            {
                ntnHelper->Dispose();
                ntnHelper = nullptr;
            }
            if (ntnModel)
            {
                ntnModel->Dispose();
                ntnModel = nullptr;
            }
            dlCh = nullptr;
            ulCh = nullptr;
            Simulator::Destroy();
        }
    };

    /**
     * @brief Compute deterministic DL pathloss (dB) yielding an exact per-subframe raw SNR (dB)
     *        for a 43 dBm eNB and 7 dB NF UE with 0 dBi antennas.
     *
     * @param systemPrbs Carrier bandwidth in PRBs.
     * @param targetRawSnrDb Desired raw per-subframe SNR in dB.
     * @return Required propagation pathloss in dB.
     */
    static double ComputeDlLossForRawSnrDb(uint16_t systemPrbs, double targetRawSnrDb)
    {
        const double txPsdDbmPerHz =
            43.0 - 10.0 * std::log10(static_cast<double>(systemPrbs) * EMTC_PRB_BANDWIDTH_HZ);
        const double noiseDbmPerHz = EMTC_THERMAL_NOISE_DBM_PER_HZ + 7.0;
        return txPsdDbmPerHz - noiseDbmPerHz - targetRawSnrDb;
    }

    /**
     * @brief Record a spectrum signal observed on a passive DL or UL probe.
     *
     * @param dst Destination vector of captured RF subframe transmissions.
     * @param params Received spectrum signal parameters.
     * @param rawSinrLinear Unused raw SINR.
     * @param rxPowerDbm Unused RX power.
     */
    static void OnProbeSpectrumRxEnd(std::vector<CapturedRfTx>* dst,
                                     Ptr<const EmtcSpectrumSignalParameters> params,
                                     double /*rawSinrLinear*/,
                                     double /*rxPowerDbm*/)
    {
        if (!dst || !params)
        {
            return;
        }
        const Time endTime = Simulator::Now();
        const Time startTime =
            (endTime > params->duration) ? (endTime - params->duration) : Seconds(0.0);

        CapturedRfTx rec;
        rec.startTime = startTime;
        rec.endTime = endTime;
        rec.signalType = params->signalType;
        rec.rnti = params->rnti;
        rec.imsi = params->imsi;
        rec.narrowbandIndex = params->narrowbandIndex;
        rec.activePrbs = params->activePrbs;
        rec.repetitionIndex = params->repetitionIndex;
        rec.totalRepetitions = params->totalRepetitions;
        rec.logicalSubframe = params->logicalSubframe;
        rec.isRar = params->isRar;

        for (const auto& msg : params->ctrlMsgList)
        {
            if (!msg)
            {
                continue;
            }
            switch (msg->GetMessageType())
            {
            case EmtcControlMessage::MessageType::RACH_RAR: {
                auto rar = DynamicCast<EmtcRachRarMessage>(msg);
                if (rar)
                {
                    rec.rarMsgs.push_back(*rar);
                }
                break;
            }
            case EmtcControlMessage::MessageType::MPDCCH_DL_DCI:
            case EmtcControlMessage::MessageType::MPDCCH_UL_DCI: {
                auto dci = DynamicCast<EmtcMpdcchDciMessage>(msg);
                if (dci)
                {
                    rec.dciGrants.push_back(dci->grant);
                }
                break;
            }
            case EmtcControlMessage::MessageType::RACH_PREAMBLE: {
                auto prach = DynamicCast<EmtcRachPreambleMessage>(msg);
                if (prach)
                {
                    rec.hasPrach = true;
                    rec.prachPreambleId = prach->preambleId;
                    rec.prachStartAbsSf = prach->startAbsSf;
                }
                break;
            }
            case EmtcControlMessage::MessageType::RRC_CONN_REQUEST: {
                auto req = DynamicCast<EmtcRrcConnRequestMessage>(msg);
                if (req)
                {
                    rec.hasMsg3 = true;
                    rec.msg3TempCRnti = req->tempCRnti;
                }
                break;
            }
            case EmtcControlMessage::MessageType::RRC_CONN_SETUP: {
                auto setup = DynamicCast<EmtcRrcConnSetupMessage>(msg);
                if (setup)
                {
                    rec.hasMsg4 = true;
                    rec.msg4Rnti = setup->rnti;
                }
                break;
            }
            default:
                break;
            }
        }
        dst->push_back(std::move(rec));
    }

    /**
     * @brief Attach passive DL and UL spectrum probes co-located with the serving eNB/satellite.
     *
     * @param rig Cell harness owning channels and probes.
     * @param enbMob Mobility model of the serving eNB or satellite.
     * @param dlFreqHz DL carrier frequency (Hz).
     * @param ulFreqHz UL carrier frequency (Hz).
     * @param systemPrbs System bandwidth in PRBs.
     * @param dlOut Destination for captured DL transmissions (must outlive @p rig).
     * @param ulOut Destination for captured UL transmissions (must outlive @p rig).
     */
    static void AttachPassiveProbes(RachCellRig& rig,
                                    Ptr<MobilityModel> enbMob,
                                    double dlFreqHz,
                                    double ulFreqHz,
                                    uint16_t systemPrbs,
                                    std::vector<CapturedRfTx>* dlOut,
                                    std::vector<CapturedRfTx>* ulOut)
    {
        auto makeAnt = []() {
            auto ant = CreateObject<IsotropicAntennaModel>();
            ant->SetAttribute("Gain", DoubleValue(0.0));
            return ant;
        };

        rig.dlProbeSpec = CreateObject<EmtcSpectrumPhy>();
        rig.dlProbeSpec->SetMobility(enbMob);
        rig.dlProbeSpec->SetChannel(rig.dlCh);
        rig.dlProbeSpec->SetAntenna(makeAnt());
        rig.dlProbeSpec->ConfigureSpectrum(dlFreqHz, systemPrbs, 7.0);
        rig.dlProbeSpec->SetRxEndCallback(MakeBoundCallback(&OnProbeSpectrumRxEnd, dlOut));
        rig.dlCh->AddRx(rig.dlProbeSpec);

        rig.ulProbeSpec = CreateObject<EmtcSpectrumPhy>();
        rig.ulProbeSpec->SetMobility(enbMob);
        rig.ulProbeSpec->SetChannel(rig.ulCh);
        rig.ulProbeSpec->SetAntenna(makeAnt());
        rig.ulProbeSpec->ConfigureSpectrum(ulFreqHz, systemPrbs, 5.0);
        rig.ulProbeSpec->SetRxEndCallback(MakeBoundCallback(&OnProbeSpectrumRxEnd, ulOut));
        rig.ulCh->AddRx(rig.ulProbeSpec);
    }

    /**
     * @brief Check whether two PRB vectors share at least one PRB.
     *
     * @param a First PRB list.
     * @param b Second PRB list.
     * @return True if any PRB index appears in both vectors.
     */
    static bool SharesAnyPrb(const std::vector<uint16_t>& a, const std::vector<uint16_t>& b)
    {
        for (uint16_t pa : a)
        {
            if (std::find(b.begin(), b.end(), pa) != b.end())
            {
                return true;
            }
        }
        return false;
    }

    /**
     * @brief Count pairwise overlapping (PRB, time-window) collisions among filtered RF
     *        transmissions (DL_MPDCCH/DL_PDSCH on DL, or UL_PUSCH on UL).
     *
     * @param txs Captured RF subframe transmissions.
     * @param isDownlink True to check DL_MPDCCH and DL_PDSCH; false to check UL_PUSCH.
     * @return Number of conflicting transmission pairs.
     */
    static uint32_t CountScheduledPrbTimeOverlaps(const std::vector<CapturedRfTx>& txs,
                                                  bool isDownlink)
    {
        std::vector<const CapturedRfTx*> relevant;
        for (const auto& tx : txs)
        {
            if (isDownlink)
            {
                if (tx.signalType == EmtcSignalType::DL_MPDCCH ||
                    tx.signalType == EmtcSignalType::DL_PDSCH)
                {
                    relevant.push_back(&tx);
                }
            }
            else
            {
                if (tx.signalType == EmtcSignalType::UL_PUSCH)
                {
                    relevant.push_back(&tx);
                }
            }
        }

        uint32_t overlaps = 0;
        const Time eps = MicroSeconds(1);
        for (std::size_t i = 0; i < relevant.size(); ++i)
        {
            for (std::size_t j = i + 1; j < relevant.size(); ++j)
            {
                const auto* a = relevant[i];
                const auto* b = relevant[j];
                if (a->startTime + eps < b->endTime && b->startTime + eps < a->endTime &&
                    SharesAnyPrb(a->activePrbs, b->activePrbs))
                {
                    ++overlaps;
                }
            }
        }
        return overlaps;
    }

    /**
     * @brief Validate TS 36.213 Sec. 6.1.1 & Sec. 9.1.5 timing and narrowband bounds across all
     *        captured Msg2 RAR, Msg3 PUSCH, and Msg4 MPDCCH/PDSCH transmissions.
     *
     * @param label Sub-test label for assertion messages.
     * @param dlTxs Captured DL RF transmissions.
     * @param ulTxs Captured UL RF transmissions.
     * @param systemPrbs System bandwidth in PRBs.
     * @param expectedRarCount Minimum expected RAR entries delivered.
     * @param kOffsetMs Expected Rel-17 NTN K_offset (0 for TN).
     */
    void VerifyRachTimingAndNarrowbandBounds(const std::string& label,
                                             const std::vector<CapturedRfTx>& dlTxs,
                                             const std::vector<CapturedRfTx>& ulTxs,
                                             uint16_t systemPrbs,
                                             uint32_t expectedRarCount,
                                             uint16_t kOffsetMs = 0)
    {
        const uint8_t numNbs = EmtcCommon::GetNumNarrowbands(systemPrbs);

        std::map<uint16_t, uint64_t> msg3EndByRnti;
        for (const auto& tx : ulTxs)
        {
            if (tx.signalType == EmtcSignalType::UL_PUSCH)
            {
                NS_TEST_EXPECT_MSG_LT(static_cast<uint32_t>(tx.narrowbandIndex),
                                      static_cast<uint32_t>(numNbs),
                                      label << ": UL PUSCH narrowband out of range");
                if (tx.hasMsg3)
                {
                    const uint64_t endSf = tx.logicalSubframe + tx.totalRepetitions - 1;
                    msg3EndByRnti[tx.msg3TempCRnti] = endSf;
                }
            }
        }

        uint32_t totalRarEntries = 0;
        std::map<uint16_t, uint64_t> msg4MpdcchEndByRnti;
        uint32_t msg4DciCount = 0;
        uint32_t msg4PdschCount = 0;

        for (const auto& tx : dlTxs)
        {
            if (tx.signalType == EmtcSignalType::DL_MPDCCH ||
                tx.signalType == EmtcSignalType::DL_PDSCH)
            {
                NS_TEST_EXPECT_MSG_LT(static_cast<uint32_t>(tx.narrowbandIndex),
                                      static_cast<uint32_t>(numNbs),
                                      label << ": DL narrowband out of range");
            }

            if (tx.signalType == EmtcSignalType::DL_MPDCCH)
            {
                for (const auto& g : tx.dciGrants)
                {
                    if (g.isRar || g.isMsg4)
                    {
                        NS_TEST_EXPECT_MSG_GT_OR_EQ(
                            g.dataStartAbsSf,
                            g.mpdcchEndAbsSf + 2,
                            label << ": RAR/Msg4 PDSCH must start at >= mpdcchEnd + 2");
                    }
                    if (g.isMsg4)
                    {
                        ++msg4DciCount;
                        msg4MpdcchEndByRnti[g.rnti] = g.mpdcchEndAbsSf;
                        auto m3It = msg3EndByRnti.find(g.rnti);
                        if (m3It != msg3EndByRnti.end())
                        {
                            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                                g.mpdcchStartAbsSf,
                                m3It->second + 2,
                                label << ": Msg4 MPDCCH must preserve >= 1 HD-FDD guard sf after "
                                         "Msg3");
                        }
                    }
                }
            }

            if (tx.signalType == EmtcSignalType::DL_PDSCH && tx.isRar && !tx.rarMsgs.empty())
            {
                const uint64_t rarEndSf = tx.logicalSubframe + tx.totalRepetitions - 1;
                for (const auto& rar : tx.rarMsgs)
                {
                    ++totalRarEntries;
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(
                        rar.msg3Grant.dataStartAbsSf,
                        rarEndSf + 6 + kOffsetMs,
                        label << ": TS 36.213 Sec. 6.1.1 Msg3 start must be >= rarEnd + 6 + "
                                 "K_offset");
                    NS_TEST_EXPECT_MSG_LT(static_cast<uint32_t>(rar.msg3Grant.startNarrowband),
                                          static_cast<uint32_t>(numNbs),
                                          label << ": Msg3 grant narrowband out of range");
                }
            }

            if (tx.signalType == EmtcSignalType::DL_PDSCH && tx.hasMsg4)
            {
                ++msg4PdschCount;
                auto dciIt = msg4MpdcchEndByRnti.find(tx.msg4Rnti);
                if (dciIt != msg4MpdcchEndByRnti.end())
                {
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(
                        tx.logicalSubframe,
                        dciIt->second + 2,
                        label << ": Msg4 PDSCH must start at >= Msg4 mpdcchEnd + 2");
                }
            }
        }

        NS_TEST_EXPECT_MSG_GT_OR_EQ(totalRarEntries,
                                    expectedRarCount,
                                    label << ": Expected RAR entry for every non-colliding UE");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(msg4DciCount,
                                    expectedRarCount,
                                    label << ": Expected Msg4 MPDCCH DCI for every UE");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(msg4PdschCount,
                                    expectedRarCount,
                                    label << ": Expected Msg4 PDSCH for every UE");
    }

    /**
     * @brief Build a deterministic terrestrial multi-UE cell with explicit per-UE DL/UL pathloss
     *        and passive DL/UL spectrum probes.
     *
     * @param rig Output RAII cell container.
     * @param systemPrbs System bandwidth in PRBs (6 or 25).
     * @param dlLossesDb Per-UE DL pathloss values in dB (size determines UE count).
     * @param ulLossesDb Per-UE UL pathloss values in dB (must match @p dlLossesDb size).
     * @param streamSeed Base RNG stream seed.
     * @param dlOut Destination for DL probe capture.
     * @param ulOut Destination for UL probe capture.
     */
    static void BuildDeterministicTnCell(RachCellRig& rig,
                                         uint16_t systemPrbs,
                                         const std::vector<double>& dlLossesDb,
                                         const std::vector<double>& ulLossesDb,
                                         int64_t streamSeed,
                                         std::vector<CapturedRfTx>* dlOut,
                                         std::vector<CapturedRfTx>* ulOut)
    {
        const uint32_t numUes = static_cast<uint32_t>(dlLossesDb.size());
        rig.enbNodes.Create(1);
        rig.ueNodes.Create(numUes);

        MobilityHelper mob;
        Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
        pos->Add(Vector(0.0, 0.0, 25.0));
        for (uint32_t i = 0; i < numUes; ++i)
        {
            pos->Add(Vector(100.0 + 10.0 * static_cast<double>(i), 0.0, 1.5));
        }
        mob.SetPositionAllocator(pos);
        mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        mob.Install(rig.enbNodes);
        mob.Install(rig.ueNodes);

        Ptr<MobilityModel> enbMob = rig.enbNodes.Get(0)->GetObject<MobilityModel>();

        rig.dlCh = CreateObject<MultiModelSpectrumChannel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(100.0);

        rig.ulCh = CreateObject<MultiModelSpectrumChannel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        ulLoss->SetDefaultLoss(100.0);

        for (uint32_t i = 0; i < numUes; ++i)
        {
            Ptr<MobilityModel> ueMob = rig.ueNodes.Get(i)->GetObject<MobilityModel>();
            dlLoss->SetLoss(enbMob, ueMob, dlLossesDb[i], true);
            ulLoss->SetLoss(enbMob, ueMob, ulLossesDb[i], true);
        }
        rig.dlCh->AddPropagationLossModel(dlLoss);
        rig.ulCh->AddPropagationLossModel(ulLoss);

        rig.helper = CreateObject<EmtcHelper>();
        rig.helper->SetCarrierConfiguration(kDlFreqHz, kUlFreqHz, systemPrbs);
        rig.helper->SetSchedulerType("ns3::EmtcRrScheduler");
        rig.helper->SetChannels(rig.dlCh, rig.ulCh);
        rig.helper->SetEnbAntennaGainDbi(0.0);
        rig.helper->SetUeAntennaGainDbi(0.0);
        rig.helper->SetEnbRadioParameters(43.0, 5.0);
        rig.helper->SetUeRadioParameters(23.0, 7.0);
        rig.helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);
        rig.helper->SetHarqConfiguration(8, 3, true);

        rig.enbDevs = rig.helper->InstallEnbDevice(rig.enbNodes);
        rig.ueDevs = rig.helper->InstallUeDevice(rig.ueNodes);
        rig.helper->AssignStreams(rig.enbDevs, streamSeed);
        rig.helper->AssignStreams(rig.ueDevs, streamSeed + 50);

        AttachPassiveProbes(rig, enbMob, kDlFreqHz, kUlFreqHz, systemPrbs, dlOut, ulOut);
    }

    /**
     * @brief Sub-test 1: Verify EmtcUePhy isolates concurrent RA-RNTI (rnti=0) RAR MPDCCH and
     *        RAR PDSCH accumulators and MPDCCH-to-PDSCH RAR grant authorizations across
     *        narrowbands at identical logical subframes, and delivers multiplexed RAR PDUs
     *        per 3GPP TS 36.321 Sec. 5.1.4 and TS 36.213 Sec. 9.1.5.
     */
    void VerifyUePhyConcurrentRarAccumulatorIsolation()
    {
        struct PhyRarUnitRig
        {
            Ptr<Node> enbNode;
            Ptr<Node> ueNode;
            Ptr<MultiModelSpectrumChannel> dlCh;
            Ptr<MultiModelSpectrumChannel> ulCh;
            Ptr<EmtcSpectrumPhy> txSpec;
            Ptr<EmtcSpectrumPhy> ueDlSpec;
            Ptr<EmtcSpectrumPhy> ueUlSpec;
            Ptr<EmtcUePhy> uePhy;

            PhyRarUnitRig(double targetRawSnrDb, std::vector<CapturedDlCtrlEvent>* ctrlOut)
            {
                constexpr uint16_t kPrbs = 25;
                enbNode = CreateObject<Node>();
                ueNode = CreateObject<Node>();

                MobilityHelper mob;
                Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                pos->Add(Vector(0.0, 0.0, 25.0));
                pos->Add(Vector(100.0, 0.0, 1.5));
                mob.SetPositionAllocator(pos);
                mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                mob.Install(enbNode);
                mob.Install(ueNode);

                Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
                Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();

                dlCh = CreateObject<MultiModelSpectrumChannel>();
                auto dlLoss = CreateObject<MatrixPropagationLossModel>();
                const double lossDb = ComputeDlLossForRawSnrDb(kPrbs, targetRawSnrDb);
                dlLoss->SetDefaultLoss(lossDb);
                dlLoss->SetLoss(enbMob, ueMob, lossDb, true);
                dlCh->AddPropagationLossModel(dlLoss);

                ulCh = CreateObject<MultiModelSpectrumChannel>();
                auto ulLoss = CreateObject<MatrixPropagationLossModel>();
                ulLoss->SetDefaultLoss(100.0);
                ulCh->AddPropagationLossModel(ulLoss);

                auto makeAnt = []() {
                    auto ant = CreateObject<IsotropicAntennaModel>();
                    ant->SetAttribute("Gain", DoubleValue(0.0));
                    return ant;
                };

                txSpec = CreateObject<EmtcSpectrumPhy>();
                txSpec->SetMobility(enbMob);
                txSpec->SetChannel(dlCh);
                txSpec->SetAntenna(makeAnt());
                txSpec->ConfigureSpectrum(kDlFreqHz, kPrbs, 5.0);

                ueDlSpec = CreateObject<EmtcSpectrumPhy>();
                ueDlSpec->SetMobility(ueMob);
                ueDlSpec->SetChannel(dlCh);
                ueDlSpec->SetAntenna(makeAnt());

                ueUlSpec = CreateObject<EmtcSpectrumPhy>();
                ueUlSpec->SetMobility(ueMob);
                ueUlSpec->SetChannel(ulCh);
                ueUlSpec->SetAntenna(makeAnt());

                uePhy = CreateObject<EmtcUePhy>();
                uePhy->SetSpectrumPhys(ueDlSpec, ueUlSpec);
                uePhy->SetCellId(kCellId);
                uePhy->SetImsi(1);
                uePhy->SetRnti(0);
                uePhy->SetUeCategory(EmtcUeCategory::CAT_M1);
                uePhy->SetDuplexMode(EmtcDuplexMode::HD_FDD);
                uePhy->SetTxPowerDbm(23.0);
                uePhy->SetNoiseFigureDb(7.0);
                uePhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kPrbs);
                uePhy->SetServingEnbMobility(enbMob);
                uePhy->GetErrorModel()->AssignStreams(7100);
                uePhy->Initialize();
                dlCh->AddRx(ueDlSpec);

                uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                    +[](std::vector<CapturedDlCtrlEvent>* dst,
                        Ptr<EmtcControlMessage> msg,
                        double /*rsrpDbm*/,
                        double sinrDb) {
                        if (!dst || !msg)
                        {
                            return;
                        }
                        CapturedDlCtrlEvent ev;
                        ev.rxTime = Simulator::Now();
                        ev.msgType = msg->GetMessageType();
                        ev.combinedSinrDb = sinrDb;
                        if (ev.msgType == EmtcControlMessage::MessageType::RACH_RAR)
                        {
                            auto rar = DynamicCast<EmtcRachRarMessage>(msg);
                            if (rar)
                            {
                                ev.rarPreambleId = rar->preambleId;
                                ev.rarTempCRnti = rar->tempCRnti;
                            }
                        }
                        else if (ev.msgType == EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
                        {
                            auto dci = DynamicCast<EmtcMpdcchDciMessage>(msg);
                            if (dci)
                            {
                                ev.dciStartNb = dci->grant.startNarrowband;
                                ev.dciDataStartSf = dci->grant.dataStartAbsSf;
                                ev.dciIsRar = dci->grant.isRar;
                            }
                        }
                        dst->push_back(ev);
                    },
                    ctrlOut));
            }

            void ScheduleRarMpdcch(uint64_t startSf,
                                   uint8_t nb,
                                   uint16_t reps,
                                   uint64_t dataStartSf,
                                   uint16_t dataReps,
                                   EmtcCeMode ceMode,
                                   Time extraOffset = Seconds(0.0))
            {
                constexpr uint16_t kPrbs = 25;
                auto prbs = EmtcCommon::GetAllocatedPrbs(nb, 1, EMTC_PRBS_PER_NARROWBAND, kPrbs);
                for (uint16_t r = 0; r < reps; ++r)
                {
                    auto sig = Create<EmtcSpectrumSignalParameters>();
                    sig->signalType = EmtcSignalType::DL_MPDCCH;
                    sig->cellId = kCellId;
                    sig->rnti = 0;
                    sig->narrowbandIndex = nb;
                    sig->activePrbs = prbs;
                    sig->harqProcessId = 0;
                    sig->repetitionIndex = r;
                    sig->totalRepetitions = reps;
                    sig->isRar = true;
                    sig->ceMode = ceMode;
                    sig->ueCategory = EmtcUeCategory::CAT_M1;
                    sig->logicalSubframe = startSf;
                    sig->duration = MilliSeconds(EMTC_TTI_MS);
                    sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(kDlFreqHz,
                                                                                       kPrbs,
                                                                                       43.0,
                                                                                       prbs);
                    if (r + 1 == reps)
                    {
                        auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                        dci->grant.rnti = 0;
                        dci->grant.direction = EmtcDirection::DOWNLINK;
                        dci->grant.ceMode = ceMode;
                        dci->grant.isRar = true;
                        dci->grant.startNarrowband = nb;
                        dci->grant.mpdcchStartNarrowband = nb;
                        dci->grant.numNarrowbands = 1;
                        dci->grant.numPrbs = EMTC_PRBS_PER_NARROWBAND;
                        dci->grant.mpdcchRepetitions = reps;
                        dci->grant.dataRepetitions = dataReps;
                        dci->grant.mpdcchStartAbsSf = startSf;
                        dci->grant.mpdcchEndAbsSf = startSf + reps - 1;
                        dci->grant.dataStartAbsSf = dataStartSf;
                        dci->grant.dataEndAbsSf = dataStartSf + dataReps - 1;
                        sig->ctrlMsgList.push_back(dci);
                    }
                    Simulator::Schedule(MilliSeconds(startSf + r) + extraOffset,
                                        &EmtcSpectrumPhy::StartTx,
                                        txSpec,
                                        sig);
                }
            }

            void ScheduleRarPdsch(uint64_t dataStartSf,
                                  uint8_t nb,
                                  uint16_t reps,
                                  EmtcCeMode ceMode,
                                  const std::list<Ptr<EmtcControlMessage>>& rarCtrlMsgs,
                                  Time extraOffset = Seconds(0.0))
            {
                constexpr uint16_t kPrbs = 25;
                auto prbs = EmtcCommon::GetAllocatedPrbs(nb, 1, EMTC_PRBS_PER_NARROWBAND, kPrbs);
                for (uint16_t r = 0; r < reps; ++r)
                {
                    auto sig = Create<EmtcSpectrumSignalParameters>();
                    sig->signalType = EmtcSignalType::DL_PDSCH;
                    sig->cellId = kCellId;
                    sig->rnti = 0;
                    sig->narrowbandIndex = nb;
                    sig->activePrbs = prbs;
                    sig->harqProcessId = 0;
                    sig->ndi = true;
                    sig->mcs = 0;
                    sig->tbsBytes = 19;
                    sig->repetitionIndex = r;
                    sig->totalRepetitions = reps;
                    sig->isRar = true;
                    sig->ceMode = ceMode;
                    sig->ueCategory = EmtcUeCategory::CAT_M1;
                    sig->logicalSubframe = dataStartSf;
                    sig->duration = MilliSeconds(EMTC_TTI_MS);
                    sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(kDlFreqHz,
                                                                                       kPrbs,
                                                                                       43.0,
                                                                                       prbs);
                    if (r + 1 == reps)
                    {
                        sig->ctrlMsgList = rarCtrlMsgs;
                    }
                    Simulator::Schedule(MilliSeconds(dataStartSf + r) + extraOffset,
                                        &EmtcSpectrumPhy::StartTx,
                                        txSpec,
                                        sig);
                }
            }

            ~PhyRarUnitRig()
            {
                if (uePhy)
                {
                    uePhy->SetDlCtrlRxCallback(
                        MakeNullCallback<void, Ptr<EmtcControlMessage>, double, double>());
                    uePhy->Dispose();
                    uePhy = nullptr;
                }
                if (txSpec)
                {
                    txSpec->Dispose();
                    txSpec = nullptr;
                }
                if (ueDlSpec)
                {
                    ueDlSpec->Dispose();
                    ueDlSpec = nullptr;
                }
                if (ueUlSpec)
                {
                    ueUlSpec->Dispose();
                    ueUlSpec = nullptr;
                }
                dlCh = nullptr;
                ulCh = nullptr;
                Simulator::Destroy();
            }
        };

        auto makeRarMsg = [](uint8_t preambleId, uint16_t tempCRnti, uint64_t imsi) {
            auto rar = Create<EmtcRachRarMessage>();
            rar->preambleId = preambleId;
            rar->targetImsi = imsi;
            rar->tempCRnti = tempCRnti;
            rar->ceLevel = EmtcCeLevel::CE_LEVEL_2;
            return rar;
        };

        // 1a. Concurrent R=16 RAR MPDCCH and R=16 RAR PDSCH on NB0 and NB1 at identical
        //     logicalSubframe under -11.0 dB raw SNR (R=1 fails with >99.98% BLER, R=16 decodes).
        {
            std::vector<CapturedDlCtrlEvent> events;
            {
                PhyRarUnitRig rig(-11.0, &events);
                rig.ScheduleRarMpdcch(10, 0, 16, 27, 16, EmtcCeMode::CE_MODE_B);
                rig.ScheduleRarMpdcch(10, 1, 16, 27, 16, EmtcCeMode::CE_MODE_B);
                rig.ScheduleRarPdsch(27, 0, 16, EmtcCeMode::CE_MODE_B, {makeRarMsg(33, 101, 1)});
                rig.ScheduleRarPdsch(27, 1, 16, EmtcCeMode::CE_MODE_B, {makeRarMsg(34, 102, 2)});

                Simulator::Stop(MilliSeconds(50));
                Simulator::Run();
            }

            std::map<uint8_t, double> dciSinrByNb;
            std::map<uint8_t, double> rarSinrByPreamble;
            for (const auto& ev : events)
            {
                if (ev.msgType == EmtcControlMessage::MessageType::MPDCCH_DL_DCI && ev.dciIsRar)
                {
                    dciSinrByNb[ev.dciStartNb] = ev.combinedSinrDb;
                }
                else if (ev.msgType == EmtcControlMessage::MessageType::RACH_RAR)
                {
                    rarSinrByPreamble[ev.rarPreambleId] = ev.combinedSinrDb;
                }
            }

            NS_TEST_EXPECT_MSG_EQ(
                dciSinrByNb.size(),
                2u,
                "1a: Both concurrent R=16 RAR MPDCCH bundles (NB0 and NB1) must decode");
            NS_TEST_EXPECT_MSG_EQ(
                rarSinrByPreamble.size(),
                2u,
                "1a: Both concurrent R=16 RAR PDSCH bundles (preambles 33 and 34) must decode");
            for (uint8_t nb : {uint8_t{0}, uint8_t{1}})
            {
                auto it = dciSinrByNb.find(nb);
                NS_TEST_EXPECT_MSG_EQ(it != dciSinrByNb.end(),
                                      true,
                                      "1a: RAR MPDCCH on NB" << static_cast<uint32_t>(nb)
                                                             << " decoded");
                if (it != dciSinrByNb.end())
                {
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(it->second,
                                                -1.2,
                                                "1a: RAR MPDCCH NB"
                                                    << static_cast<uint32_t>(nb)
                                                    << " must retain full R=16 combining gain");
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        it->second,
                        0.6,
                        "1a: RAR MPDCCH NB" << static_cast<uint32_t>(nb)
                                            << " must not steal SINR from concurrent RAR bundle");
                }
            }
            for (uint8_t pid : {uint8_t{33}, uint8_t{34}})
            {
                auto it = rarSinrByPreamble.find(pid);
                NS_TEST_EXPECT_MSG_EQ(it != rarSinrByPreamble.end(),
                                      true,
                                      "1a: RAR PDSCH preamble " << static_cast<uint32_t>(pid)
                                                                << " decoded");
                if (it != rarSinrByPreamble.end())
                {
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(it->second,
                                                -1.2,
                                                "1a: RAR PDSCH preamble "
                                                    << static_cast<uint32_t>(pid)
                                                    << " must retain full R=16 combining gain");
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        it->second,
                        0.6,
                        "1a: RAR PDSCH preamble "
                            << static_cast<uint32_t>(pid)
                            << " must not steal SINR from concurrent RAR bundle");
                }
            }
        }

        // 1b. Mixed repetition counts at identical logicalSubframe: NB1 (R=4) arrives before NB0
        //     (R=1) at rep 0 under +20.0 dB raw SNR. NB0's R=1 completion must not steal NB1's
        //     rep 0 SINR or erase NB1's accumulator.
        {
            std::vector<CapturedDlCtrlEvent> events;
            {
                PhyRarUnitRig rig(20.0, &events);
                rig.ScheduleRarMpdcch(10, 1, 4, 15, 4, EmtcCeMode::CE_MODE_A);
                rig.ScheduleRarMpdcch(10, 0, 1, 15, 1, EmtcCeMode::CE_MODE_A);
                rig.ScheduleRarPdsch(15, 1, 4, EmtcCeMode::CE_MODE_A, {makeRarMsg(20, 201, 1)});
                rig.ScheduleRarPdsch(15, 0, 1, EmtcCeMode::CE_MODE_A, {makeRarMsg(2, 202, 2)});

                Simulator::Stop(MilliSeconds(25));
                Simulator::Run();
            }

            std::map<uint8_t, double> dciSinrByNb;
            std::map<uint8_t, double> rarSinrByPreamble;
            for (const auto& ev : events)
            {
                if (ev.msgType == EmtcControlMessage::MessageType::MPDCCH_DL_DCI && ev.dciIsRar)
                {
                    dciSinrByNb[ev.dciStartNb] = ev.combinedSinrDb;
                }
                else if (ev.msgType == EmtcControlMessage::MessageType::RACH_RAR)
                {
                    rarSinrByPreamble[ev.rarPreambleId] = ev.combinedSinrDb;
                }
            }

            NS_TEST_EXPECT_MSG_EQ(dciSinrByNb.size(), 2u, "1b: Both mixed-R RAR MPDCCHs decoded");
            NS_TEST_EXPECT_MSG_EQ(rarSinrByPreamble.size(),
                                  2u,
                                  "1b: Both mixed-R RAR PDSCHs decoded");
            if (dciSinrByNb.count(0))
            {
                NS_TEST_EXPECT_MSG_LT_OR_EQ(dciSinrByNb[0],
                                            20.5,
                                            "1b: R=1 RAR MPDCCH must not absorb NB1 rep 0 SINR");
            }
            if (dciSinrByNb.count(1))
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    dciSinrByNb[1],
                    25.5,
                    "1b: R=4 RAR MPDCCH must retain all 4 reps after NB0 R=1 completes");
            }
            if (rarSinrByPreamble.count(2))
            {
                NS_TEST_EXPECT_MSG_LT_OR_EQ(rarSinrByPreamble[2],
                                            20.5,
                                            "1b: R=1 RAR PDSCH must not absorb NB1 rep 0 SINR");
            }
            if (rarSinrByPreamble.count(20))
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    rarSinrByPreamble[20],
                    25.5,
                    "1b: R=4 RAR PDSCH must retain all 4 reps after NB0 R=1 completes");
            }
        }

        // 1c. RAR MPDCCH-to-PDSCH authorization narrowband isolation at identical dataStartAbsSf:
        //     authorize ONLY NB0, transmit unauthorized NB1 RAR PDSCH first then authorized NB0
        //     RAR PDSCH second. Unauthorized NB1 must be rejected without stealing NB0's grant.
        {
            std::vector<CapturedDlCtrlEvent> events;
            {
                PhyRarUnitRig rig(20.0, &events);
                rig.ScheduleRarMpdcch(10, 0, 1, 12, 1, EmtcCeMode::CE_MODE_A);
                rig.ScheduleRarPdsch(12, 1, 1, EmtcCeMode::CE_MODE_A, {makeRarMsg(55, 301, 1)});
                rig.ScheduleRarPdsch(12, 0, 1, EmtcCeMode::CE_MODE_A, {makeRarMsg(5, 302, 2)});

                Simulator::Stop(MilliSeconds(20));
                Simulator::Run();
            }

            std::set<uint8_t> decodedPreambles;
            for (const auto& ev : events)
            {
                if (ev.msgType == EmtcControlMessage::MessageType::RACH_RAR)
                {
                    decodedPreambles.insert(ev.rarPreambleId);
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                decodedPreambles.count(55),
                0u,
                "1c: Unauthorized NB1 RAR PDSCH must not decode via NB0 RAR MPDCCH grant");
            NS_TEST_EXPECT_MSG_EQ(
                decodedPreambles.count(5),
                1u,
                "1c: Authorized NB0 RAR PDSCH must decode cleanly without grant theft by NB1");
        }

        // 1d. TS 36.321 Sec. 5.1.4 multiplexed RAR PDU carrying multiple EmtcRachRarMessage
        //     subPDUs in a single R=16 RAR PDSCH at -11.0 dB raw SNR.
        {
            std::vector<CapturedDlCtrlEvent> events;
            {
                PhyRarUnitRig rig(-11.0, &events);
                rig.ScheduleRarMpdcch(10, 0, 16, 27, 16, EmtcCeMode::CE_MODE_B);
                rig.ScheduleRarPdsch(
                    27,
                    0,
                    16,
                    EmtcCeMode::CE_MODE_B,
                    {makeRarMsg(3, 401, 1), makeRarMsg(7, 402, 2)});

                Simulator::Stop(MilliSeconds(50));
                Simulator::Run();
            }

            std::map<uint8_t, double> rarSinrByPreamble;
            for (const auto& ev : events)
            {
                if (ev.msgType == EmtcControlMessage::MessageType::RACH_RAR)
                {
                    rarSinrByPreamble[ev.rarPreambleId] = ev.combinedSinrDb;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                rarSinrByPreamble.size(),
                2u,
                "1d: Multiplexed RAR PDSCH must deliver all constituent RAR subPDUs");
            for (uint8_t pid : {uint8_t{3}, uint8_t{7}})
            {
                NS_TEST_EXPECT_MSG_EQ(rarSinrByPreamble.count(pid),
                                      1u,
                                      "1d: Multiplexed RAR preamble " << static_cast<uint32_t>(pid)
                                                                      << " delivered");
                if (rarSinrByPreamble.count(pid))
                {
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(rarSinrByPreamble[pid],
                                                -1.2,
                                                "1d: Multiplexed RAR retains R=16 combining gain");
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(rarSinrByPreamble[pid],
                                                0.6,
                                                "1d: Multiplexed RAR SINR within R=16 bounds");
                }
            }
        }
    }

    /**
     * @brief Sub-test 2: Verify simultaneous non-colliding RACH in a 5 MHz (25 PRB, 4 NB) cell
     *        across CE1 (3 UEs, R=4), low-SNR CE2 (2 UEs, R=16 where clobbering causes RAR BLER
     *        failure), >4 UEs exceeding carrier narrowband count (5 CE0 UEs), and mixed CE2+CE0
     *        simultaneous PRACH finalization.
     */
    void VerifySimultaneousNonCollidingRachMultiNbAndLowSinr()
    {
        auto runSimultaneousCase = [&](const std::string& label,
                                       const std::vector<double>& dlLossesDb,
                                       const std::vector<double>& ulLossesDb,
                                       const std::vector<EmtcCeLevel>& ceLevels,
                                       const std::vector<Time>& startTimes,
                                       int64_t seed,
                                       Time stopTime) {
            const uint32_t numUes = static_cast<uint32_t>(dlLossesDb.size());
            std::vector<CapturedRfTx> dlTxs;
            std::vector<CapturedRfTx> ulTxs;
            std::vector<EmtcRrcState> states(numUes, EmtcRrcState::RRC_IDLE);
            std::vector<uint16_t> rntis(numUes, 0);
            std::vector<uint32_t> attempts(numUes, 0);
            std::vector<uint64_t> hdDrops(numUes, 0);
            uint64_t rachSuccess = 0;
            uint64_t prachCollisions = 0;

            {
                RachCellRig rig;
                BuildDeterministicTnCell(rig, 25, dlLossesDb, ulLossesDb, seed, &dlTxs, &ulTxs);
                auto enbDev = DynamicCast<EmtcEnbNetDevice>(rig.enbDevs.Get(0));
                enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));

                for (uint32_t i = 0; i < numUes; ++i)
                {
                    auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(i));
                    ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                    ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));
                    NetDeviceContainer single;
                    single.Add(ueDev);
                    rig.helper->AttachViaRach(single,
                                              enbDev,
                                              startTimes[i],
                                              Seconds(0.0),
                                              ceLevels[i]);
                }

                Simulator::Stop(stopTime);
                Simulator::Run();

                for (uint32_t i = 0; i < numUes; ++i)
                {
                    auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(i));
                    states[i] = ueDev->GetRrc()->GetState();
                    rntis[i] = ueDev->GetRrc()->GetRnti();
                    attempts[i] = ueDev->GetMac()->GetRachAttempts();
                    hdDrops[i] = ueDev->GetPhy()->GetHdFddConflictDropCount();
                }
                rachSuccess = enbDev->GetMac()->GetRachSuccessCount();
                prachCollisions = enbDev->GetPhy()->GetPrachCollisionCount();
            }

            std::set<std::pair<uint64_t, uint8_t>> prachKeys;
            for (const auto& tx : ulTxs)
            {
                if (tx.signalType == EmtcSignalType::UL_PRACH && tx.hasPrach &&
                    tx.repetitionIndex == 0)
                {
                    prachKeys.insert({tx.prachStartAbsSf, tx.prachPreambleId});
                }
            }

            NS_TEST_EXPECT_MSG_EQ(prachCollisions,
                                  0u,
                                  label << ": Simultaneous UEs must pick non-colliding preambles");
            NS_TEST_EXPECT_MSG_EQ(prachKeys.size(),
                                  static_cast<std::size_t>(numUes),
                                  label << ": Expected distinct (occasion, preambleId) per UE");
            NS_TEST_EXPECT_MSG_EQ(rachSuccess,
                                  numUes,
                                  label << ": eNB must complete RACH for all UEs");

            std::set<uint16_t> uniqueRntis;
            for (uint32_t i = 0; i < numUes; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(states[i],
                                      EmtcRrcState::RRC_CONNECTED,
                                      label << ": UE " << i << " must reach RRC_CONNECTED");
                NS_TEST_EXPECT_MSG_NE(rntis[i], 0u, label << ": UE " << i << " non-zero C-RNTI");
                NS_TEST_EXPECT_MSG_EQ(
                    attempts[i],
                    1u,
                    label << ": UE " << i
                          << " must succeed on first attempt without RAR/Msg3/Msg4 failure");
                NS_TEST_EXPECT_MSG_EQ(hdDrops[i],
                                      0u,
                                      label << ": UE " << i << " zero HD-FDD conflict drops");
                uniqueRntis.insert(rntis[i]);
            }
            NS_TEST_EXPECT_MSG_EQ(uniqueRntis.size(),
                                  static_cast<std::size_t>(numUes),
                                  label << ": All UEs must receive distinct C-RNTIs");

            NS_TEST_EXPECT_MSG_EQ(
                CountScheduledPrbTimeOverlaps(dlTxs, true),
                0u,
                label << ": Zero overlapping DL (NB/PRB, subframe) RAR or Msg4 transmissions");
            NS_TEST_EXPECT_MSG_EQ(
                CountScheduledPrbTimeOverlaps(ulTxs, false),
                0u,
                label << ": Zero overlapping UL (NB/PRB, subframe) Msg3 PUSCH transmissions");

            VerifyRachTimingAndNarrowbandBounds(label, dlTxs, ulTxs, 25, numUes, 0);
        };

        // 2a. 3 simultaneous non-colliding CE1 UEs (R=4) in 25 PRB (4 NBs).
        runSimultaneousCase("2a 3x CE1 R=4 in 25-PRB",
                            {100.0, 100.0, 100.0},
                            {100.0, 100.0, 100.0},
                            {EmtcCeLevel::CE_LEVEL_1,
                             EmtcCeLevel::CE_LEVEL_1,
                             EmtcCeLevel::CE_LEVEL_1},
                            {MilliSeconds(100), MilliSeconds(100), MilliSeconds(100)},
                            7200,
                            MilliSeconds(400));

        // 2b. 2 simultaneous non-colliding CE2 UEs (R=16) at -10.5 dB DL raw SNR where clobbered
        //     1-rep RAR fails BLER (>99.9%).
        const double ce2DlLoss = ComputeDlLossForRawSnrDb(25, -10.5);
        runSimultaneousCase("2b 2x CE2 R=16 low-SNR (-10.5 dB) in 25-PRB",
                            {ce2DlLoss, ce2DlLoss},
                            {100.0, 100.0},
                            {EmtcCeLevel::CE_LEVEL_2, EmtcCeLevel::CE_LEVEL_2},
                            {MilliSeconds(100), MilliSeconds(100)},
                            7250,
                            MilliSeconds(600));

        // 2c. 5 simultaneous non-colliding CE0 UEs in 25 PRB (4 NBs) -> exceeds carrier NB count,
        //     forcing clean time-domain or multiplexed overflow without NB overlap.
        {
            const std::string label = "2c 5x CE0 (>4 NBs) in 25-PRB";
            constexpr uint32_t kNumUes = 5;
            std::vector<CapturedRfTx> dlTxs;
            std::vector<CapturedRfTx> ulTxs;
            std::vector<EmtcRrcState> states(kNumUes, EmtcRrcState::RRC_IDLE);
            std::vector<uint16_t> rntis(kNumUes, 0);
            std::vector<uint32_t> attempts(kNumUes, 0);
            std::vector<uint64_t> hdDrops(kNumUes, 0);
            uint64_t rachSuccess = 0;
            uint64_t prachCollisions = 0;

            {
                RachCellRig rig;
                BuildDeterministicTnCell(rig,
                                         25,
                                         std::vector<double>(kNumUes, 100.0),
                                         std::vector<double>(kNumUes, 100.0),
                                         7320,
                                         &dlTxs,
                                         &ulTxs);
                auto enbDev = DynamicCast<EmtcEnbNetDevice>(rig.enbDevs.Get(0));
                enbDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(50));

                // Use full 64-preamble LTE CE0 pool so all 5 simultaneous UEs pick distinct IDs.
                auto cfgs = EmtcCommon::GetDefaultRachCeConfigs(false);
                cfgs[0].firstPreambleId = 0;
                cfgs[0].numPreambles = 64;
                enbDev->GetMac()->SetRachCeConfigs(cfgs);

                for (uint32_t i = 0; i < kNumUes; ++i)
                {
                    auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(i));
                    ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                    ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));
                }
                rig.helper->AttachViaRach(rig.ueDevs,
                                          enbDev,
                                          MilliSeconds(100),
                                          Seconds(0.0),
                                          EmtcCeLevel::CE_LEVEL_0);

                Simulator::Stop(MilliSeconds(400));
                Simulator::Run();

                for (uint32_t i = 0; i < kNumUes; ++i)
                {
                    auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(i));
                    states[i] = ueDev->GetRrc()->GetState();
                    rntis[i] = ueDev->GetRrc()->GetRnti();
                    attempts[i] = ueDev->GetMac()->GetRachAttempts();
                    hdDrops[i] = ueDev->GetPhy()->GetHdFddConflictDropCount();
                }
                rachSuccess = enbDev->GetMac()->GetRachSuccessCount();
                prachCollisions = enbDev->GetPhy()->GetPrachCollisionCount();
            }

            std::set<std::pair<uint64_t, uint8_t>> prachKeys;
            for (const auto& tx : ulTxs)
            {
                if (tx.signalType == EmtcSignalType::UL_PRACH && tx.hasPrach &&
                    tx.repetitionIndex == 0)
                {
                    prachKeys.insert({tx.prachStartAbsSf, tx.prachPreambleId});
                }
            }

            NS_TEST_EXPECT_MSG_EQ(prachCollisions,
                                  0u,
                                  label << ": Simultaneous UEs must pick non-colliding preambles");
            NS_TEST_EXPECT_MSG_EQ(prachKeys.size(),
                                  static_cast<std::size_t>(kNumUes),
                                  label << ": Expected 5 distinct preambles in same PRACH occasion");
            NS_TEST_EXPECT_MSG_EQ(rachSuccess, kNumUes, label << ": All 5 UEs complete RACH");
            std::set<uint16_t> uniqueRntis;
            for (uint32_t i = 0; i < kNumUes; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(states[i],
                                      EmtcRrcState::RRC_CONNECTED,
                                      label << ": UE " << i << " must reach RRC_CONNECTED");
                NS_TEST_EXPECT_MSG_NE(rntis[i], 0u, label << ": UE " << i << " non-zero C-RNTI");
                NS_TEST_EXPECT_MSG_EQ(attempts[i],
                                      1u,
                                      label << ": UE " << i << " must succeed on attempt 1");
                NS_TEST_EXPECT_MSG_EQ(hdDrops[i],
                                      0u,
                                      label << ": UE " << i << " zero HD-FDD conflict drops");
                uniqueRntis.insert(rntis[i]);
            }
            NS_TEST_EXPECT_MSG_EQ(uniqueRntis.size(),
                                  static_cast<std::size_t>(kNumUes),
                                  label << ": All 5 UEs must receive distinct C-RNTIs");
            NS_TEST_EXPECT_MSG_EQ(
                CountScheduledPrbTimeOverlaps(dlTxs, true),
                0u,
                label << ": Zero overlapping DL (NB/PRB, subframe) RAR or Msg4 transmissions");
            NS_TEST_EXPECT_MSG_EQ(
                CountScheduledPrbTimeOverlaps(ulTxs, false),
                0u,
                label << ": Zero overlapping UL (NB/PRB, subframe) Msg3 PUSCH transmissions");
            VerifyRachTimingAndNarrowbandBounds(label, dlTxs, ulTxs, 25, kNumUes, 0);
        }

        // 2d. Mixed CE2 (R=16, starts t=100 ms, low DL SNR -10.5 dB) and CE0 (R=1, starts t=115 ms,
        //     high DL SNR) finalizing PRACH in the exact same subframe t=118 ms.
        runSimultaneousCase("2d mixed CE2(R=16)+CE0(R=1) simultaneous PRACH finalize",
                            {ce2DlLoss, 100.0},
                            {100.0, 100.0},
                            {EmtcCeLevel::CE_LEVEL_2, EmtcCeLevel::CE_LEVEL_0},
                            {MilliSeconds(100), MilliSeconds(115)},
                            7350,
                            MilliSeconds(600));
    }

    /**
     * @brief Sub-test 3: Verify simultaneous non-colliding RACH in a 1.4 MHz (6 PRB, single NB0)
     *        cell where Msg3 PUSCH and Msg4 MPDCCH/PDSCH (and any unmultiplexed RARs) must be
     *        separated strictly in time on NB0.
     */
    void VerifySimultaneousNonCollidingRachSingleNarrowband1p4Mhz()
    {
        auto run1p4Case = [&](const std::string& label,
                              uint32_t numUes,
                              EmtcCeLevel ceLevel,
                              int64_t seed,
                              Time stopTime) {
            std::vector<double> losses(numUes, 100.0);
            std::vector<CapturedRfTx> dlTxs;
            std::vector<CapturedRfTx> ulTxs;
            std::vector<EmtcRrcState> states(numUes, EmtcRrcState::RRC_IDLE);
            std::vector<uint16_t> rntis(numUes, 0);
            std::vector<uint32_t> attempts(numUes, 0);
            std::vector<uint64_t> hdDrops(numUes, 0);
            uint64_t rachSuccess = 0;
            uint64_t prachCollisions = 0;

            {
                RachCellRig rig;
                BuildDeterministicTnCell(rig, 6, losses, losses, seed, &dlTxs, &ulTxs);
                auto enbDev = DynamicCast<EmtcEnbNetDevice>(rig.enbDevs.Get(0));
                enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));

                for (uint32_t i = 0; i < numUes; ++i)
                {
                    auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(i));
                    ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                    ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));
                }
                rig.helper->AttachViaRach(rig.ueDevs,
                                          enbDev,
                                          MilliSeconds(100),
                                          Seconds(0.0),
                                          ceLevel);

                Simulator::Stop(stopTime);
                Simulator::Run();

                for (uint32_t i = 0; i < numUes; ++i)
                {
                    auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(i));
                    states[i] = ueDev->GetRrc()->GetState();
                    rntis[i] = ueDev->GetRrc()->GetRnti();
                    attempts[i] = ueDev->GetMac()->GetRachAttempts();
                    hdDrops[i] = ueDev->GetPhy()->GetHdFddConflictDropCount();
                }
                rachSuccess = enbDev->GetMac()->GetRachSuccessCount();
                prachCollisions = enbDev->GetPhy()->GetPrachCollisionCount();
            }

            NS_TEST_EXPECT_MSG_EQ(prachCollisions, 0u, label << ": Zero PRACH preamble collisions");
            NS_TEST_EXPECT_MSG_EQ(rachSuccess, numUes, label << ": All UEs complete RACH");

            std::set<uint16_t> uniqueRntis;
            for (uint32_t i = 0; i < numUes; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(states[i],
                                      EmtcRrcState::RRC_CONNECTED,
                                      label << ": UE " << i << " connected in 1.4 MHz cell");
                NS_TEST_EXPECT_MSG_NE(rntis[i], 0u, label << ": UE " << i << " non-zero RNTI");
                NS_TEST_EXPECT_MSG_EQ(attempts[i],
                                      1u,
                                      label << ": UE " << i
                                            << " succeeds on attempt 1 in 1.4 MHz cell");
                NS_TEST_EXPECT_MSG_EQ(hdDrops[i],
                                      0u,
                                      label << ": UE " << i << " zero HD-FDD conflict drops");
                uniqueRntis.insert(rntis[i]);
            }
            NS_TEST_EXPECT_MSG_EQ(uniqueRntis.size(),
                                  static_cast<std::size_t>(numUes),
                                  label << ": Distinct RNTIs assigned");

            NS_TEST_EXPECT_MSG_EQ(
                CountScheduledPrbTimeOverlaps(dlTxs, true),
                0u,
                label << ": Zero overlapping DL NB0 RAR/Msg4 transmissions in 6-PRB cell");
            NS_TEST_EXPECT_MSG_EQ(
                CountScheduledPrbTimeOverlaps(ulTxs, false),
                0u,
                label << ": Zero overlapping UL NB0 Msg3 PUSCH transmissions in 6-PRB cell");

            VerifyRachTimingAndNarrowbandBounds(label, dlTxs, ulTxs, 6, numUes, 0);
        };

        // 3a. 3 simultaneous non-colliding CE0 UEs (R=1) on single narrowband NB0.
        run1p4Case("3a 3x CE0 R=1 in 6-PRB (1 NB)", 3, EmtcCeLevel::CE_LEVEL_0, 7400, MilliSeconds(350));

        // 3b. 2 simultaneous non-colliding CE1 UEs (R=4) on single narrowband NB0.
        run1p4Case("3b 2x CE1 R=4 in 6-PRB (1 NB)", 2, EmtcCeLevel::CE_LEVEL_1, 7450, MilliSeconds(400));
    }

    /**
     * @brief Sub-test 4: Verify RACH Msg2/Msg3/Msg4 scheduling respects pre-reserved scheduler
     *        narrowbands (both 25-PRB frequency avoidance and 6-PRB time shifting) and coexists
     *        conflict-free in both directions with live connected UEs (including 20 dB UL near-far
     *        interference avoidance on Msg3).
     */
    void VerifyRachAvoidsPreReservedAndConnectedUeNb0BothDirections()
    {
        auto overlapsReservedNb0 = [](const std::vector<CapturedRfTx>& txs,
                                      bool isDownlink,
                                      uint64_t resStartSf,
                                      uint64_t resEndSf) -> uint32_t {
            uint32_t hits = 0;
            for (const auto& tx : txs)
            {
                const bool matchType = isDownlink ? (tx.signalType == EmtcSignalType::DL_MPDCCH ||
                                                     tx.signalType == EmtcSignalType::DL_PDSCH)
                                                  : (tx.signalType == EmtcSignalType::UL_PUSCH);
                if (!matchType || tx.narrowbandIndex != 0)
                {
                    continue;
                }
                const uint64_t sf = tx.logicalSubframe + tx.repetitionIndex;
                if (sf >= resStartSf && sf <= resEndSf)
                {
                    ++hits;
                }
            }
            return hits;
        };

        // 4a-i. 25-PRB cell with DL NB0 [103..140] and UL NB0 [108..140] pre-reserved.
        {
            std::vector<CapturedRfTx> dlTxs;
            std::vector<CapturedRfTx> ulTxs;
            EmtcRrcState ueState = EmtcRrcState::RRC_IDLE;
            uint32_t attempts = 0;

            {
                RachCellRig rig;
                BuildDeterministicTnCell(rig, 25, {100.0}, {100.0}, 7500, &dlTxs, &ulTxs);
                auto enbDev = DynamicCast<EmtcEnbNetDevice>(rig.enbDevs.Get(0));
                auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(0));
                enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
                ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));

                Simulator::Schedule(MilliSeconds(50), [enbDev]() {
                    auto sched = enbDev->GetMac()->GetScheduler();
                    sched->ReserveNarrowbands(EmtcDirection::DOWNLINK, 0, 1, 103, 140);
                    sched->ReserveNarrowbands(EmtcDirection::UPLINK, 0, 1, 108, 140);
                });
                rig.helper->AttachViaRach(rig.ueDevs,
                                          enbDev,
                                          MilliSeconds(100),
                                          Seconds(0.0),
                                          EmtcCeLevel::CE_LEVEL_0);

                Simulator::Stop(MilliSeconds(300));
                Simulator::Run();

                ueState = ueDev->GetRrc()->GetState();
                attempts = ueDev->GetMac()->GetRachAttempts();
            }

            NS_TEST_EXPECT_MSG_EQ(ueState,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "4a-i: RACH succeeds when NB0 is pre-reserved in 25-PRB cell");
            NS_TEST_EXPECT_MSG_EQ(attempts, 1u, "4a-i: RACH succeeds on first attempt");
            NS_TEST_EXPECT_MSG_EQ(overlapsReservedNb0(dlTxs, true, 103, 140),
                                  0u,
                                  "4a-i: RAR and Msg4 must avoid pre-reserved DL NB0 [103..140]");
            NS_TEST_EXPECT_MSG_EQ(overlapsReservedNb0(ulTxs, false, 108, 140),
                                  0u,
                                  "4a-i: Msg3 must avoid pre-reserved UL NB0 [108..140]");
            VerifyRachTimingAndNarrowbandBounds("4a-i 25-PRB pre-reserved NB0",
                                                dlTxs,
                                                ulTxs,
                                                25,
                                                1,
                                                0);
        }

        // 4a-ii. 6-PRB (1 NB) cell with DL NB0 [103..108], [114..117], [123..127] and UL NB0
        //        [111..120] pre-reserved -> forces time-shifting of Msg2 RAR, Msg3, and Msg4.
        {
            std::vector<CapturedRfTx> dlTxs;
            std::vector<CapturedRfTx> ulTxs;
            EmtcRrcState ueState = EmtcRrcState::RRC_IDLE;
            uint32_t attempts = 0;

            {
                RachCellRig rig;
                BuildDeterministicTnCell(rig, 6, {100.0}, {100.0}, 7550, &dlTxs, &ulTxs);
                auto enbDev = DynamicCast<EmtcEnbNetDevice>(rig.enbDevs.Get(0));
                auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(0));
                enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
                ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));

                Simulator::Schedule(MilliSeconds(50), [enbDev]() {
                    auto sched = enbDev->GetMac()->GetScheduler();
                    sched->ReserveNarrowbands(EmtcDirection::DOWNLINK, 0, 1, 103, 108);
                    sched->ReserveNarrowbands(EmtcDirection::UPLINK, 0, 1, 111, 120);
                    sched->ReserveNarrowbands(EmtcDirection::DOWNLINK, 0, 1, 114, 117);
                    sched->ReserveNarrowbands(EmtcDirection::DOWNLINK, 0, 1, 123, 127);
                });
                rig.helper->AttachViaRach(rig.ueDevs,
                                          enbDev,
                                          MilliSeconds(100),
                                          Seconds(0.0),
                                          EmtcCeLevel::CE_LEVEL_0);

                Simulator::Stop(MilliSeconds(300));
                Simulator::Run();

                ueState = ueDev->GetRrc()->GetState();
                attempts = ueDev->GetMac()->GetRachAttempts();
            }

            NS_TEST_EXPECT_MSG_EQ(
                ueState,
                EmtcRrcState::RRC_CONNECTED,
                "4a-ii: RACH succeeds by time-shifting past busy NB0 windows in 6-PRB cell");
            NS_TEST_EXPECT_MSG_EQ(attempts, 1u, "4a-ii: RACH succeeds on first attempt");
            NS_TEST_EXPECT_MSG_EQ(overlapsReservedNb0(dlTxs, true, 103, 108),
                                  0u,
                                  "4a-ii: RAR must time-shift past busy DL NB0 [103..108]");
            NS_TEST_EXPECT_MSG_EQ(overlapsReservedNb0(ulTxs, false, 111, 120),
                                  0u,
                                  "4a-ii: Msg3 must time-shift past busy UL NB0 [111..120]");
            NS_TEST_EXPECT_MSG_EQ(overlapsReservedNb0(dlTxs, true, 114, 117),
                                  0u,
                                  "4a-ii: Msg4/RAR must avoid busy DL NB0 [114..117]");
            NS_TEST_EXPECT_MSG_EQ(overlapsReservedNb0(dlTxs, true, 123, 127),
                                  0u,
                                  "4a-ii: Msg4 must time-shift past busy DL NB0 [123..127]");
            VerifyRachTimingAndNarrowbandBounds("4a-ii 6-PRB time-shifted NB0",
                                                dlTxs,
                                                ulTxs,
                                                6,
                                                1,
                                                0);
        }

        // 4b. Live connected near-UE (95 dB, 16-rep UL PUSCH on NB0 [113..128]) + connected UE 2
        //     (100 dB, DL+UL traffic during RACH window) + far RACH UE 1 (115 dB, 20 dB weaker on
        //     UL). Overlapping Msg3 on UL NB0 would suffer -20 dB near-far interference and fail;
        //     also verifies scheduler respects non-NB0 RACH reservations when scheduling UE 2.
        {
            std::vector<CapturedRfTx> dlTxs;
            std::vector<CapturedRfTx> ulTxs;
            EmtcRrcState rachUeState = EmtcRrcState::RRC_IDLE;
            uint32_t rachUeAttempts = 0;
            uint32_t ue0UlRx = 0;
            uint32_t ue2DlRx = 0;
            uint32_t ue2UlRx = 0;
            uint16_t ue0Rnti = 0;
            uint16_t ue2Rnti = 0;

            {
                RachCellRig rig;
                BuildDeterministicTnCell(rig,
                                         25,
                                         {95.0, 115.0, 100.0},
                                         {95.0, 115.0, 100.0},
                                         7600,
                                         &dlTxs,
                                         &ulTxs);
                auto enbDev = DynamicCast<EmtcEnbNetDevice>(rig.enbDevs.Get(0));
                auto ue0Dev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(0));
                auto ue1Dev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(1));
                auto ue2Dev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(2));
                enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));

                for (auto ue : {ue0Dev, ue1Dev, ue2Dev})
                {
                    ue->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                    ue->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));
                }

                // Attach UE 0 (near, 95 dB) and UE 2 (100 dB) directly before UE 1 runs RACH.
                rig.helper->Attach(ue0Dev, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                rig.helper->Attach(ue2Dev, enbDev, EmtcCeMode::CE_MODE_A, EmtcCeLevel::CE_LEVEL_0);
                ue0Rnti = ue0Dev->GetRrc()->GetRnti();
                ue2Rnti = ue2Dev->GetRrc()->GetRnti();

                // Pin UE 0 to non-hopping 16-rep MCS 9 so its UL grant at sf=102 occupies DL NB0
                // [102..109] and UL NB0 [113..128], directly colliding with naive NB0 RACH.
                enbDev->GetMac()->SetUeLinkAdaptationOverride(ue0Rnti, 9, 16);
                enbDev->GetMac()->SetUeFrequencyHopping(ue0Rnti, false, 1, 1);
                enbDev->GetMac()->SetUeLinkAdaptationOverride(ue2Rnti, 5, 4);
                enbDev->GetMac()->SetUeFrequencyHopping(ue2Rnti, false, 1, 1);

                enbDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](uint16_t r0,
                        uint16_t r2,
                        uint32_t* c0,
                        uint32_t* c2,
                        Ptr<Packet> /*pkt*/,
                        uint16_t rnti) {
                        if (rnti == r0)
                        {
                            ++(*c0);
                        }
                        else if (rnti == r2)
                        {
                            ++(*c2);
                        }
                    },
                    ue0Rnti,
                    ue2Rnti,
                    &ue0UlRx,
                    &ue2UlRx));

                ue2Dev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* c2, Ptr<Packet> /*pkt*/) { ++(*c2); },
                    &ue2DlRx));

                // t=98 ms: UE 0 queues UL data -> BSR arrives at t=99 ms (before sf=100), so
                // scheduler allocates DL NB0 [100..107] (UL DCI) and UL NB0 [111..126] (PUSCH),
                // directly colliding with naive NB0 RAR [105, 107] and Msg3 [113] from UE 1.
                Simulator::Schedule(MilliSeconds(98), [ue0Dev]() {
                    ue0Dev->GetRrc()->SendUlData(Create<Packet>(64));
                });

                // t=101 ms: UE 1 sends Msg1 PRACH cleanly on UL NB0 (finalizes at t=104 ms).
                NetDeviceContainer rachOnly;
                rachOnly.Add(ue1Dev);
                rig.helper->AttachViaRach(rachOnly,
                                          enbDev,
                                          MilliSeconds(101),
                                          Seconds(0.0),
                                          EmtcCeLevel::CE_LEVEL_0);

                // t=105 ms: UE 2 receives DL data while UE 1 RACH is in flight, and sends UL data
                // at t=120 ms (after its DL finishes cleanly), verifying EmtcScheduler respects
                // UE 1's reserved non-NB0 RAR/Msg3/Msg4 windows.
                Simulator::Schedule(MilliSeconds(105), [enbDev, ue2Rnti]() {
                    enbDev->GetRrc()->SendDlDataToRnti(ue2Rnti, Create<Packet>(64));
                });
                Simulator::Schedule(MilliSeconds(120), [ue2Dev]() {
                    ue2Dev->GetRrc()->SendUlData(Create<Packet>(64));
                });

                Simulator::Stop(MilliSeconds(350));
                Simulator::Run();

                rachUeState = ue1Dev->GetRrc()->GetState();
                rachUeAttempts = ue1Dev->GetMac()->GetRachAttempts();
            }

            NS_TEST_EXPECT_MSG_EQ(
                rachUeState,
                EmtcRrcState::RRC_CONNECTED,
                "4b: Far RACH UE (20 dB weaker) must connect without near-far Msg3 interference");
            NS_TEST_EXPECT_MSG_EQ(
                rachUeAttempts,
                1u,
                "4b: Far RACH UE must complete on attempt 1 without UL NB0 collision");
            NS_TEST_EXPECT_MSG_EQ(ue0UlRx,
                                  1u,
                                  "4b: Connected near UE UL packet on NB0 must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(ue2DlRx,
                                  1u,
                                  "4b: Concurrent connected UE 2 DL packet must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(ue2UlRx,
                                  1u,
                                  "4b: Concurrent connected UE 2 UL packet must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(
                CountScheduledPrbTimeOverlaps(dlTxs, true),
                0u,
                "4b: Zero DL (PRB, subframe) overlaps across connected UEs and RACH UE");
            NS_TEST_EXPECT_MSG_EQ(
                CountScheduledPrbTimeOverlaps(ulTxs, false),
                0u,
                "4b: Zero UL (PRB, subframe) overlaps across connected UEs and RACH Msg3");
        }
    }

    /**
     * @brief Sub-test 5: Verify simultaneous non-colliding Rel-17 LEO-600 NTN RACH in both
     *        25-PRB (4 NB) and 6-PRB (1 NB) cells preserves K_offset causality, zero non-causal UL
     *        drops, and conflict-free Msg2/Msg3/Msg4 scheduling.
     */
    void VerifySimultaneousNonCollidingRachNtnLeo()
    {
        auto runNtnCase = [&](const std::string& label, uint16_t systemPrbs, int64_t seed) {
            constexpr uint32_t kNumUes = 2;
            std::vector<CapturedRfTx> dlTxs;
            std::vector<CapturedRfTx> ulTxs;
            std::vector<EmtcRrcState> states(kNumUes, EmtcRrcState::RRC_IDLE);
            std::vector<uint16_t> rntis(kNumUes, 0);
            std::vector<uint32_t> attempts(kNumUes, 0);
            std::vector<uint64_t> nonCausalDrops(kNumUes, 0);
            std::vector<uint64_t> hdDrops(kNumUes, 0);
            uint64_t rachSuccess = 0;
            uint64_t prachCollisions = 0;
            uint16_t kCellOffsetMs = 0;

            {
                RachCellRig rig;
                rig.enbNodes.Create(1);
                rig.ueNodes.Create(kNumUes);

                EmtcNtnHelper::InstallLeoSatelliteMobility(rig.enbNodes.Get(0),
                                                           600.0,
                                                           53.0,
                                                           0.0,
                                                           0.0,
                                                           false);
                EmtcNtnHelper::InstallGroundUeMobility(rig.ueNodes, 0.0, 0.0, 0.0);

                rig.helper = CreateObject<EmtcHelper>();
                rig.ntnHelper = CreateObject<EmtcNtnHelper>();
                rig.ntnModel = rig.ntnHelper->ConfigureNtnSystem(rig.helper,
                                                                 EmtcNtnScenario::NTN_RURAL,
                                                                 EmtcNtnOrbitType::LEO_600,
                                                                 EmtcNtnPayloadType::TRANSPARENT,
                                                                 2.0e9,
                                                                 1.98e9,
                                                                 systemPrbs,
                                                                 false);
                rig.dlCh = DynamicCast<MultiModelSpectrumChannel>(rig.helper->GetDlChannel());
                rig.ulCh = DynamicCast<MultiModelSpectrumChannel>(rig.helper->GetUlChannel());

                rig.enbDevs = rig.helper->InstallEnbDevice(rig.enbNodes);
                rig.ueDevs = rig.helper->InstallUeDevice(rig.ueNodes);
                rig.helper->AssignStreams(rig.enbDevs, seed);
                rig.helper->AssignStreams(rig.ueDevs, seed + 50);

                auto satDev = DynamicCast<EmtcEnbNetDevice>(rig.enbDevs.Get(0));
                satDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(80));
                kCellOffsetMs = satDev->GetPhy()->GetSib31Config().kCellOffsetMs;

                Ptr<MobilityModel> satMob = rig.enbNodes.Get(0)->GetObject<MobilityModel>();
                AttachPassiveProbes(rig, satMob, 2.0e9, 1.98e9, systemPrbs, &dlTxs, &ulTxs);

                for (uint32_t i = 0; i < kNumUes; ++i)
                {
                    auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(i));
                    ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                    ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));
                }

                // Start simultaneous CE1 (R=4) RACH at t=100 ms after OTA SIB31 from t=0 arrives.
                rig.helper->AttachViaRach(rig.ueDevs,
                                          satDev,
                                          MilliSeconds(100),
                                          Seconds(0.0),
                                          EmtcCeLevel::CE_LEVEL_1);

                Simulator::Stop(MilliSeconds(600));
                Simulator::Run();

                for (uint32_t i = 0; i < kNumUes; ++i)
                {
                    auto ueDev = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(i));
                    states[i] = ueDev->GetRrc()->GetState();
                    rntis[i] = ueDev->GetRrc()->GetRnti();
                    attempts[i] = ueDev->GetMac()->GetRachAttempts();
                    nonCausalDrops[i] = ueDev->GetPhy()->GetNonCausalDropCount();
                    hdDrops[i] = ueDev->GetPhy()->GetHdFddConflictDropCount();
                }
                rachSuccess = satDev->GetMac()->GetRachSuccessCount();
                prachCollisions = satDev->GetPhy()->GetPrachCollisionCount();
            }

            NS_TEST_EXPECT_MSG_GT(kCellOffsetMs, 0u, label << ": LEO-600 NTN K_cell,offset > 0");
            NS_TEST_EXPECT_MSG_EQ(prachCollisions, 0u, label << ": Zero PRACH preamble collisions");
            NS_TEST_EXPECT_MSG_EQ(rachSuccess, kNumUes, label << ": Both NTN UEs complete RACH");
            for (uint32_t i = 0; i < kNumUes; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(states[i],
                                      EmtcRrcState::RRC_CONNECTED,
                                      label << ": NTN UE " << i << " must reach RRC_CONNECTED");
                NS_TEST_EXPECT_MSG_NE(rntis[i], 0u, label << ": NTN UE " << i << " non-zero RNTI");
                NS_TEST_EXPECT_MSG_EQ(attempts[i],
                                      1u,
                                      label << ": NTN UE " << i << " succeeds on first attempt");
                NS_TEST_EXPECT_MSG_EQ(nonCausalDrops[i],
                                      0u,
                                      label << ": NTN UE " << i << " zero non-causal UL drops");
                NS_TEST_EXPECT_MSG_EQ(hdDrops[i],
                                      0u,
                                      label << ": NTN UE " << i << " zero HD-FDD conflict drops");
            }
            NS_TEST_EXPECT_MSG_NE(rntis[0], rntis[1], label << ": Distinct NTN C-RNTIs assigned");
            NS_TEST_EXPECT_MSG_EQ(CountScheduledPrbTimeOverlaps(dlTxs, true),
                                  0u,
                                  label << ": Zero overlapping NTN DL RAR/Msg4 transmissions");
            NS_TEST_EXPECT_MSG_EQ(CountScheduledPrbTimeOverlaps(ulTxs, false),
                                  0u,
                                  label << ": Zero overlapping NTN UL Msg3 transmissions");

            VerifyRachTimingAndNarrowbandBounds(label, dlTxs, ulTxs, systemPrbs, kNumUes, kCellOffsetMs);
        };

        runNtnCase("5a LEO-600 NTN 2x CE1 in 25-PRB", 25, 7700);
        runNtnCase("5b LEO-600 NTN 2x CE1 in 6-PRB (1 NB)", 6, 7750);
    }

    /**
     * @brief Sub-test 6: Verify true same-preamble PRACH collision detection is preserved while
     *        post-backoff retries complete cleanly without DL/UL narrowband overlaps.
     */
    void VerifyTruePrachSamePreambleCollisionPreserved()
    {
        std::vector<CapturedRfTx> dlTxs;
        std::vector<CapturedRfTx> ulTxs;
        EmtcRrcState s0 = EmtcRrcState::RRC_IDLE;
        EmtcRrcState s1 = EmtcRrcState::RRC_IDLE;
        uint16_t rnti0 = 0;
        uint16_t rnti1 = 0;
        uint32_t att0 = 0;
        uint32_t att1 = 0;
        uint64_t rachSuccess = 0;
        uint64_t prachCollisions = 0;

        {
            RachCellRig rig;
            BuildDeterministicTnCell(rig, 25, {100.0, 100.0}, {100.0, 100.0}, 7800, &dlTxs, &ulTxs);
            auto enbDev = DynamicCast<EmtcEnbNetDevice>(rig.enbDevs.Get(0));
            auto ue0 = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(0));
            auto ue1 = DynamicCast<EmtcUeNetDevice>(rig.ueDevs.Get(1));
            enbDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(25));

            // Restrict CE0 pool to 1 preamble for the initial t=100 ms occasion so both UEs
            // deterministically collide on preambleId=0, then restore the 16-preamble pool via
            // SIB1-BR (at t=125 ms) before the RAR timeout at t=130 ms so retries pick distinct IDs.
            auto cfgs = EmtcCommon::GetDefaultRachCeConfigs(false);
            cfgs[0].numPreambles = 1;
            cfgs[0].firstPreambleId = 0;
            enbDev->GetMac()->SetRachCeConfigs(cfgs);

            Simulator::Schedule(MilliSeconds(105), [enbDev]() {
                auto restored = EmtcCommon::GetDefaultRachCeConfigs(false);
                restored[0].firstPreambleId = 1;
                restored[0].numPreambles = 63;
                enbDev->GetMac()->SetRachCeConfigs(restored);
            });

            for (auto ue : {ue0, ue1})
            {
                ue->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));
                ue->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));
            }
            rig.helper->AttachViaRach(rig.ueDevs,
                                      enbDev,
                                      MilliSeconds(100),
                                      Seconds(0.0),
                                      EmtcCeLevel::CE_LEVEL_0);

            Simulator::Stop(MilliSeconds(400));
            Simulator::Run();

            s0 = ue0->GetRrc()->GetState();
            s1 = ue1->GetRrc()->GetState();
            rnti0 = ue0->GetRrc()->GetRnti();
            rnti1 = ue1->GetRrc()->GetRnti();
            att0 = ue0->GetMac()->GetRachAttempts();
            att1 = ue1->GetMac()->GetRachAttempts();
            rachSuccess = enbDev->GetMac()->GetRachSuccessCount();
            prachCollisions = enbDev->GetPhy()->GetPrachCollisionCount();
        }

        // No RAR should be emitted before the collided t=100 ms RAR window expires (t=130 ms).
        uint32_t earlyRarCount = 0;
        for (const auto& tx : dlTxs)
        {
            if (tx.signalType == EmtcSignalType::DL_PDSCH && tx.isRar && !tx.rarMsgs.empty() &&
                tx.startTime < MilliSeconds(125))
            {
                ++earlyRarCount;
            }
        }

        NS_TEST_EXPECT_MSG_GT_OR_EQ(prachCollisions,
                                    1u,
                                    "6: Identical preamble in same PRACH occasion must collide");
        NS_TEST_EXPECT_MSG_EQ(earlyRarCount,
                              0u,
                              "6: Collided PRACH occasion at t=100 ms must not produce a RAR");
        NS_TEST_EXPECT_MSG_EQ(s0, EmtcRrcState::RRC_CONNECTED, "6: UE 0 recovers after backoff");
        NS_TEST_EXPECT_MSG_EQ(s1, EmtcRrcState::RRC_CONNECTED, "6: UE 1 recovers after backoff");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(att0, 2u, "6: UE 0 required retry after PRACH collision");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(att1, 2u, "6: UE 1 required retry after PRACH collision");
        NS_TEST_EXPECT_MSG_NE(rnti0, 0u, "6: UE 0 got valid RNTI");
        NS_TEST_EXPECT_MSG_NE(rnti1, 0u, "6: UE 1 got valid RNTI");
        NS_TEST_EXPECT_MSG_NE(rnti0, rnti1, "6: Distinct RNTIs assigned after backoff recovery");
        NS_TEST_EXPECT_MSG_EQ(rachSuccess, 2u, "6: Both UEs complete RACH after collision backoff");
        NS_TEST_EXPECT_MSG_EQ(CountScheduledPrbTimeOverlaps(dlTxs, true),
                              0u,
                              "6: Zero DL overlaps during post-collision backoff retries");
        NS_TEST_EXPECT_MSG_EQ(CountScheduledPrbTimeOverlaps(ulTxs, false),
                              0u,
                              "6: Zero UL overlaps during post-collision backoff retries");
    }

    void DoRun() override
    {
        VerifyUePhyConcurrentRarAccumulatorIsolation();
        VerifySimultaneousNonCollidingRachMultiNbAndLowSinr();
        VerifySimultaneousNonCollidingRachSingleNarrowband1p4Mhz();
        VerifyRachAvoidsPreReservedAndConnectedUeNb0BothDirections();
        VerifySimultaneousNonCollidingRachNtnLeo();
        VerifyTruePrachSamePreambleCollisionPreserved();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.213 Sec. 7.2 (per-subframe DL SINR reporting and link adaptation
 *        seeded from Msg3 and periodic CQI) and TS 36.213 Sec. 10.1.2.2.1 / TS 36.331 Sec. 6.3.2
 *        (CE Mode B PUCCH repetition count >= 4 in {4, 8, 16, 32} for CQI_REPORT, and non-starved
 *        periodic CQI when UL RLC buffer > 0).
 */
class EmtcMsg3SinrAndModeBCqiPucchTestCase : public TestCase
{
  public:
    EmtcMsg3SinrAndModeBCqiPucchTestCase()
        : TestCase("eMTC Msg3 per-subframe DL SINR seeding and CE Mode B CQI PUCCH repetitions")
    {
    }

  private:
    static constexpr double kDlFreqHz = 1.8e9;          ///< DL carrier frequency (Hz)
    static constexpr double kUlFreqHz = 1.71e9;         ///< UL carrier frequency (Hz)
    static constexpr uint16_t kSystemPrbs = 25;         ///< 5 MHz carrier bandwidth (25 PRBs)
    static constexpr double kEnbTxPowerDbm = 43.0;      ///< eNB rated TX power (dBm)
    static constexpr double kUeTxPowerDbm = 23.0;       ///< UE Power Class 3 TX power (dBm)
    static constexpr double kEnbNoiseFigureDb = 5.0;    ///< eNB receiver noise figure (dB)
    static constexpr double kUeNoiseFigureDb = 7.0;     ///< UE receiver noise figure (dB)

    /**
     * @brief Captured over-the-air Msg3 RRCConnectionRequest transmitted on UL PUSCH.
     */
    struct CapturedMsg3
    {
        Time txTime;                                          ///< Final-rep TX start timestamp
        uint64_t imsi{0};                                     ///< UE IMSI
        uint16_t tempCRnti{0};                                ///< Temporary C-RNTI
        EmtcCeLevel ceLevel{EmtcCeLevel::CE_LEVEL_0};         ///< RACH CE level
        double measuredRsrpDbm{-200.0};                       ///< Reported DL RSRP (dBm)
        double measuredSinrDb{-200.0};                        ///< Reported DL SINR (dB)
        uint16_t puschReps{1};                                ///< Msg3 PUSCH repetitions
    };

    /**
     * @brief Captured over-the-air UL_PUCCH subframe (all repetitions 0..R-1).
     */
    struct CapturedUlPucchSf
    {
        Time txTime;                                          ///< Subframe TX start timestamp
        uint16_t rnti{0};                                     ///< UE C-RNTI
        uint64_t imsi{0};                                     ///< UE IMSI
        EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A};             ///< Active CE mode on PUCCH
        uint64_t logicalSubframe{0};                          ///< Bundle logical subframe
        uint16_t repetitionIndex{0};                          ///< Zero-based repetition index
        uint16_t totalRepetitions{1};                         ///< Total repetitions R
        bool hasBsr{false};                                   ///< Carries BSR on final rep
        uint32_t bsrBytes{0};                                 ///< Reported BSR bytes
        bool hasCqi{false};                                   ///< Carries CQI_REPORT on final rep
        double cqiSinrDb{-200.0};                             ///< Reported CQI SINR (dB)
        uint8_t cqiRecMcs{0};                                 ///< Recommended MCS in CQI
        uint16_t cqiRecReps{1};                               ///< Recommended repetitions in CQI
        bool hasHarqFb{false};                                ///< Carries HARQ_FEEDBACK
    };

    /**
     * @brief Captured over-the-air UL control message (across UL_PUCCH or UL_PUSCH).
     */
    struct CapturedUlCtrlMsg
    {
        Time txTime;                                          ///< Final-rep TX start timestamp
        EmtcSignalType signalType{EmtcSignalType::UL_PUCCH};  ///< UL channel carrying message
        EmtcControlMessage::MessageType msgType{
            EmtcControlMessage::MessageType::CQI_REPORT};     ///< Control message type
        uint16_t rnti{0};                                     ///< UE RNTI
        EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A};             ///< Signal CE mode
        uint16_t totalRepetitions{1};                         ///< Signal total repetitions
        double cqiSinrDb{-200.0};                             ///< CQI sinrDb (for CQI_REPORT)
    };

    /**
     * @brief Captured eNB DL scheduling grant from EmtcEnbMac Scheduling trace.
     */
    struct CapturedDlSchedGrant
    {
        uint64_t absSf{0};      ///< Scheduling subframe
        uint16_t rnti{0};       ///< Target UE C-RNTI
        uint8_t mcs{0};         ///< Selected DL MCS
        uint16_t tbsBytes{0};   ///< Transport block size (bytes)
        uint16_t dataReps{1};   ///< Selected PDSCH repetitions
        uint8_t harqProcId{0};  ///< HARQ process ID
    };

    /**
     * @brief Captured over-the-air DL MPDCCH DCI grant.
     */
    struct CapturedDlDci
    {
        Time txTime;                                     ///< Final-rep TX start timestamp
        uint16_t rnti{0};                                ///< Target RNTI
        bool isRar{false};                               ///< True for Msg2 RAR DCI
        bool isMsg4{false};                              ///< True for Msg4 DCI
        uint8_t mcs{0};                                  ///< Granted MCS
        uint16_t mpdcchReps{1};                          ///< MPDCCH repetitions
        uint16_t dataReps{1};                            ///< PDSCH repetitions
        uint16_t pucchReps{1};                           ///< PUCCH HARQ-ACK repetitions
        uint64_t mpdcchStartSf{0};                       ///< MPDCCH start subframe
    };

    /**
     * @brief Aggregate capture buffers owned on the caller stack outside CellRig.
     */
    struct CaptureStore
    {
        std::vector<CapturedMsg3> msg3s;               ///< Captured Msg3 requests
        std::vector<CapturedUlPucchSf> ulPucchSfs;     ///< Captured UL_PUCCH subframes
        std::vector<CapturedUlCtrlMsg> ulCtrlMsgs;     ///< Captured UL control messages
        std::vector<CapturedDlSchedGrant> dlGrants;    ///< Captured eNB DL grants
        std::vector<CapturedDlDci> dlDcis;             ///< Captured DL MPDCCH DCIs
    };

    /**
     * @brief Compute deterministic DL pathloss (dB) producing an exact raw per-subframe DL SINR.
     *
     * @param targetRawSinrDb Desired raw per-subframe DL SINR (dB).
     * @param systemPrbs LTE carrier bandwidth in PRBs.
     * @return Required DL propagation loss (dB).
     */
    static double ComputeDlLossDbForRawSinr(double targetRawSinrDb, uint16_t systemPrbs)
    {
        const double txPsdDbmPerHz =
            kEnbTxPowerDbm -
            10.0 * std::log10(static_cast<double>(systemPrbs) * EMTC_PRB_BANDWIDTH_HZ);
        const double noisePsdDbmPerHz = EMTC_THERMAL_NOISE_DBM_PER_HZ + kUeNoiseFigureDb;
        return (txPsdDbmPerHz - noisePsdDbmPerHz) - targetRawSinrDb;
    }

    /**
     * @brief Compute deterministic UL pathloss (dB) producing an exact raw per-subframe UL SINR
     *        for a given active PRB allocation (1 PRB for PUCCH, 6 PRBs for Cat-M1 PUSCH/PRACH).
     *
     * @param targetRawSinrDb Desired raw per-subframe UL SINR (dB).
     * @param activePrbs Number of active UL PRBs sharing kUeTxPowerDbm.
     * @return Required UL propagation loss (dB).
     */
    static double ComputeUlLossDbForRawSinr(double targetRawSinrDb, uint8_t activePrbs)
    {
        const double txPsdDbmPerHz =
            kUeTxPowerDbm -
            10.0 * std::log10(static_cast<double>(activePrbs) * EMTC_PRB_BANDWIDTH_HZ);
        const double noisePsdDbmPerHz = EMTC_THERMAL_NOISE_DBM_PER_HZ + kEnbNoiseFigureDb;
        return (txPsdDbmPerHz - noisePsdDbmPerHz) - targetRawSinrDb;
    }

    /**
     * @brief Compute expected per-subframe effective SINR (dB) from raw SINR (dB) via
     *        EmtcErrorModel (accounting for low-SINR channel-estimation implementation loss).
     *
     * @param rawSinrDb Raw per-subframe SINR (dB).
     * @return Per-subframe effective SINR (dB).
     */
    static double ComputeExpectedEffectiveSinrDb(double rawSinrDb)
    {
        Ptr<EmtcErrorModel> em = CreateObject<EmtcErrorModel>();
        double effLin = em->ComputeSubframeEffectiveSinr(EmtcCommon::DbToLinear(rawSinrDb),
                                                         false,
                                                         0.0,
                                                         0.0);
        return EmtcCommon::LinearToDb(effLin);
    }

    /**
     * @brief Check whether a PUCCH repetition count belongs to TS 36.331 Sec. 6.3.2
     *        pucch-NumRepetitionCE-ModeB-r13 = {4, 8, 16, 32}.
     *
     * @param reps PUCCH repetition count.
     * @return True if reps is in {4, 8, 16, 32}.
     */
    static bool IsValidModeBPucchReps(uint16_t reps)
    {
        return reps == 4 || reps == 8 || reps == 16 || reps == 32;
    }

    /**
     * @brief Check whether a PUCCH repetition count belongs to TS 36.331 Sec. 6.3.2
     *        pucch-NumRepetitionCE-ModeA-r13 = {1, 2, 4, 8}.
     *
     * @param reps PUCCH repetition count.
     * @return True if reps is in {1, 2, 4, 8}.
     */
    static bool IsValidModeAPucchReps(uint16_t reps)
    {
        return reps == 1 || reps == 2 || reps == 4 || reps == 8;
    }

    /**
     * @brief SpectrumChannel TxSigParams hook capturing UL Msg3, PUCCH subframes, and UL control.
     *
     * @param store Destination capture store.
     * @param baseParams Transmitted spectrum signal parameters.
     */
    static void OnUlTxSigParams(CaptureStore* store, Ptr<SpectrumSignalParameters> baseParams)
    {
        if (!store || !baseParams)
        {
            return;
        }
        auto sig = DynamicCast<EmtcSpectrumSignalParameters>(baseParams);
        if (!sig)
        {
            return;
        }

        const Time now = Simulator::Now();
        if (sig->signalType == EmtcSignalType::UL_PUCCH)
        {
            CapturedUlPucchSf rec;
            rec.txTime = now;
            rec.rnti = sig->rnti;
            rec.imsi = sig->imsi;
            rec.ceMode = sig->ceMode;
            rec.logicalSubframe = sig->logicalSubframe;
            rec.repetitionIndex = sig->repetitionIndex;
            rec.totalRepetitions = sig->totalRepetitions;
            for (const auto& msg : sig->ctrlMsgList)
            {
                if (!msg)
                {
                    continue;
                }
                if (msg->GetMessageType() == EmtcControlMessage::MessageType::BSR)
                {
                    auto bsr = DynamicCast<EmtcBsrMessage>(msg);
                    if (bsr)
                    {
                        rec.hasBsr = true;
                        rec.bsrBytes = bsr->bufferBytes;
                    }
                }
                else if (msg->GetMessageType() == EmtcControlMessage::MessageType::CQI_REPORT)
                {
                    auto cqi = DynamicCast<EmtcCqiReportMessage>(msg);
                    if (cqi)
                    {
                        rec.hasCqi = true;
                        rec.cqiSinrDb = cqi->sinrDb;
                        rec.cqiRecMcs = cqi->recommendedMcs;
                        rec.cqiRecReps = cqi->recommendedReps;
                    }
                }
                else if (msg->GetMessageType() == EmtcControlMessage::MessageType::HARQ_FEEDBACK)
                {
                    rec.hasHarqFb = true;
                }
            }
            store->ulPucchSfs.push_back(rec);
        }

        for (const auto& msg : sig->ctrlMsgList)
        {
            if (!msg)
            {
                continue;
            }
            const auto type = msg->GetMessageType();
            if (type == EmtcControlMessage::MessageType::RRC_CONN_REQUEST)
            {
                auto req = DynamicCast<EmtcRrcConnRequestMessage>(msg);
                if (req)
                {
                    store->msg3s.push_back(CapturedMsg3{now,
                                                        req->imsi,
                                                        req->tempCRnti,
                                                        req->ceLevel,
                                                        req->measuredRsrpDbm,
                                                        req->measuredSinrDb,
                                                        sig->totalRepetitions});
                }
            }
            else if (type == EmtcControlMessage::MessageType::BSR ||
                     type == EmtcControlMessage::MessageType::CQI_REPORT)
            {
                CapturedUlCtrlMsg entry;
                entry.txTime = now;
                entry.signalType = sig->signalType;
                entry.msgType = type;
                entry.rnti = sig->rnti;
                entry.ceMode = sig->ceMode;
                entry.totalRepetitions = sig->totalRepetitions;
                if (type == EmtcControlMessage::MessageType::CQI_REPORT)
                {
                    auto cqi = DynamicCast<EmtcCqiReportMessage>(msg);
                    if (cqi)
                    {
                        entry.cqiSinrDb = cqi->sinrDb;
                    }
                }
                store->ulCtrlMsgs.push_back(entry);
            }
        }
    }

    /**
     * @brief SpectrumChannel TxSigParams hook capturing DL MPDCCH DCI grants.
     *
     * @param store Destination capture store.
     * @param baseParams Transmitted spectrum signal parameters.
     */
    static void OnDlTxSigParams(CaptureStore* store, Ptr<SpectrumSignalParameters> baseParams)
    {
        if (!store || !baseParams)
        {
            return;
        }
        auto sig = DynamicCast<EmtcSpectrumSignalParameters>(baseParams);
        if (!sig || sig->signalType != EmtcSignalType::DL_MPDCCH)
        {
            return;
        }
        for (const auto& msg : sig->ctrlMsgList)
        {
            if (msg && msg->GetMessageType() == EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
            {
                auto dci = DynamicCast<EmtcMpdcchDciMessage>(msg);
                if (dci)
                {
                    store->dlDcis.push_back(CapturedDlDci{Simulator::Now(),
                                                          dci->grant.rnti,
                                                          dci->grant.isRar,
                                                          dci->grant.isMsg4,
                                                          dci->grant.mcs,
                                                          dci->grant.mpdcchRepetitions,
                                                          dci->grant.dataRepetitions,
                                                          dci->grant.pucchRepetitions,
                                                          dci->grant.mpdcchStartAbsSf});
                }
            }
        }
    }

    /**
     * @brief EmtcEnbMac Scheduling trace hook capturing DL scheduling grants.
     *
     * @param store Destination capture store.
     * @param absSf Scheduling subframe.
     * @param rnti Target UE RNTI.
     * @param isUl True for UL grant, false for DL assignment.
     * @param mcs Selected MCS.
     * @param tbsBytes Transport block size (bytes).
     * @param reps Data repetitions.
     * @param harqId HARQ process ID.
     */
    static void OnEnbScheduling(CaptureStore* store,
                                uint64_t absSf,
                                uint16_t rnti,
                                bool isUl,
                                uint8_t mcs,
                                uint16_t tbsBytes,
                                uint16_t reps,
                                uint8_t harqId)
    {
        if (!store || isUl)
        {
            return;
        }
        store->dlGrants.push_back(CapturedDlSchedGrant{absSf, rnti, mcs, tbsBytes, reps, harqId});
    }

    /**
     * @brief Deterministic single-cell eMTC test rig with dynamic DL/UL pathloss control and
     *        RAII cleanup before stack-allocated capture buffers go out of scope.
     */
    struct DeterministicCellRig
    {
        NodeContainer enbNodes;                                     ///< Single eNB node
        NodeContainer ueNodes;                                      ///< Single UE node
        Ptr<MultiModelSpectrumChannel> dlCh;                        ///< DL spectrum channel
        Ptr<MultiModelSpectrumChannel> ulCh;                        ///< UL spectrum channel
        Ptr<MatrixPropagationLossModel> dlLoss;                     ///< Controllable DL loss
        Ptr<MatrixPropagationLossModel> ulLoss;                     ///< Controllable UL loss
        Ptr<EmtcHelper> helper;                                     ///< eMTC helper
        NetDeviceContainer enbDevs;                                 ///< eNB net device
        NetDeviceContainer ueDevs;                                  ///< UE net device
        Ptr<EmtcEnbNetDevice> enbDev;                               ///< Typed eNB device
        Ptr<EmtcUeNetDevice> ueDev;                                 ///< Typed UE device
        Ptr<MobilityModel> enbMob;                                  ///< eNB mobility model
        Ptr<MobilityModel> ueMob;                                   ///< UE mobility model
        Callback<void, Ptr<SpectrumSignalParameters>> dlTraceCb;    ///< DL TxSigParams callback
        Callback<void, Ptr<SpectrumSignalParameters>> ulTraceCb;    ///< UL TxSigParams callback
        Callback<void, uint64_t, uint16_t, bool, uint8_t, uint16_t, uint16_t, uint8_t>
            schedTraceCb;                                           ///< eNB Scheduling callback

        /**
         * @brief Build a deterministic 1-eNB, 1-UE cell with configurable DL and UL pathloss.
         *
         * @param initialDlLossDb Initial DL pathloss (dB).
         * @param initialUlLossDb Initial UL pathloss (dB).
         * @param duplex UE duplex mode (HD-FDD or FD-FDD).
         * @param seed Stream seed for deterministic RNGs.
         * @param store Capture store (must outlive DeterministicCellRig).
         */
        DeterministicCellRig(double initialDlLossDb,
                             double initialUlLossDb,
                             EmtcDuplexMode duplex,
                             int64_t seed,
                             CaptureStore* store)
        {
            enbNodes.Create(1);
            ueNodes.Create(1);

            MobilityHelper mob;
            Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
            pos->Add(Vector(0.0, 0.0, 25.0));
            pos->Add(Vector(500.0, 0.0, 1.5));
            mob.SetPositionAllocator(pos);
            mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
            mob.Install(enbNodes);
            mob.Install(ueNodes);

            enbMob = enbNodes.Get(0)->GetObject<MobilityModel>();
            ueMob = ueNodes.Get(0)->GetObject<MobilityModel>();

            dlCh = CreateObject<MultiModelSpectrumChannel>();
            ulCh = CreateObject<MultiModelSpectrumChannel>();
            dlLoss = CreateObject<MatrixPropagationLossModel>();
            ulLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(initialDlLossDb);
            ulLoss->SetDefaultLoss(initialUlLossDb);
            dlLoss->SetLoss(enbMob, ueMob, initialDlLossDb, true);
            ulLoss->SetLoss(enbMob, ueMob, initialUlLossDb, true);
            dlCh->AddPropagationLossModel(dlLoss);
            ulCh->AddPropagationLossModel(ulLoss);

            helper = CreateObject<EmtcHelper>();
            helper->SetCarrierConfiguration(kDlFreqHz, kUlFreqHz, kSystemPrbs);
            helper->SetSchedulerType("ns3::EmtcRrScheduler");
            helper->SetChannels(dlCh, ulCh);
            helper->SetEnbAntennaGainDbi(0.0);
            helper->SetUeAntennaGainDbi(0.0);
            helper->SetEnbRadioParameters(kEnbTxPowerDbm, kEnbNoiseFigureDb);
            helper->SetUeRadioParameters(kUeTxPowerDbm, kUeNoiseFigureDb);
            helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, duplex);
            helper->SetHarqConfiguration(8, 3, true);

            enbDevs = helper->InstallEnbDevice(enbNodes);
            ueDevs = helper->InstallUeDevice(ueNodes);
            helper->AssignStreams(enbDevs, seed);
            helper->AssignStreams(ueDevs, seed + 50);

            enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevs.Get(0));
            ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
            ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

            if (store)
            {
                dlTraceCb = MakeBoundCallback(
                    &EmtcMsg3SinrAndModeBCqiPucchTestCase::OnDlTxSigParams,
                    store);
                ulTraceCb = MakeBoundCallback(
                    &EmtcMsg3SinrAndModeBCqiPucchTestCase::OnUlTxSigParams,
                    store);
                schedTraceCb = MakeBoundCallback(
                    &EmtcMsg3SinrAndModeBCqiPucchTestCase::OnEnbScheduling,
                    store);
                dlCh->TraceConnectWithoutContext("TxSigParams", dlTraceCb);
                ulCh->TraceConnectWithoutContext("TxSigParams", ulTraceCb);
                enbDev->GetMac()->TraceConnectWithoutContext("Scheduling", schedTraceCb);
            }
        }

        /**
         * @brief Update DL pathloss dynamically during simulation.
         *
         * @param newLossDb New DL propagation loss (dB).
         */
        void SetDlLossDb(double newLossDb)
        {
            dlLoss->SetDefaultLoss(newLossDb);
            dlLoss->SetLoss(enbMob, ueMob, newLossDb, true);
        }

        /**
         * @brief Update UL pathloss dynamically during simulation.
         *
         * @param newLossDb New UL propagation loss (dB).
         */
        void SetUlLossDb(double newLossDb)
        {
            ulLoss->SetDefaultLoss(newLossDb);
            ulLoss->SetLoss(enbMob, ueMob, newLossDb, true);
        }

        ~DeterministicCellRig()
        {
            if (dlCh && !dlTraceCb.IsNull())
            {
                dlCh->TraceDisconnectWithoutContext("TxSigParams", dlTraceCb);
            }
            if (ulCh && !ulTraceCb.IsNull())
            {
                ulCh->TraceDisconnectWithoutContext("TxSigParams", ulTraceCb);
            }
            if (enbDev && enbDev->GetMac() && !schedTraceCb.IsNull())
            {
                enbDev->GetMac()->TraceDisconnectWithoutContext("Scheduling", schedTraceCb);
            }
            if (ueDev)
            {
                if (ueDev->GetRrc())
                {
                    ueDev->GetRrc()->SetDlPacketRxCallback(MakeNullCallback<void, Ptr<Packet>>());
                }
                ueDev->Dispose();
                ueDev = nullptr;
            }
            if (enbDev)
            {
                if (enbDev->GetRrc())
                {
                    enbDev->GetRrc()->SetUlPacketRxCallback(
                        MakeNullCallback<void, Ptr<Packet>, uint16_t>());
                }
                enbDev->Dispose();
                enbDev = nullptr;
            }
            if (helper)
            {
                helper->Dispose();
                helper = nullptr;
            }
            if (dlCh)
            {
                dlCh->Dispose();
                dlCh = nullptr;
            }
            if (ulCh)
            {
                ulCh->Dispose();
                ulCh = nullptr;
            }
            dlLoss = nullptr;
            ulLoss = nullptr;
            enbMob = nullptr;
            ueMob = nullptr;
            enbDevs = NetDeviceContainer();
            ueDevs = NetDeviceContainer();
            enbNodes = NodeContainer();
            ueNodes = NodeContainer();
            Simulator::Destroy();
        }

        DeterministicCellRig(const DeterministicCellRig&) = delete;
        DeterministicCellRig& operator=(const DeterministicCellRig&) = delete;
    };

    /**
     * @brief Sub-test 1: Verify 4-step RACH Msg3 reports per-subframe effective DL SINR (NOT
     *        repetition-combined RAR SINR) and seeds eNB DL link adaptation accurately BEFORE any
     *        periodic CQI arrives, across CE2 (-10 dB / R=16), CE3 (-14 dB / R=64), CE1 (-3 dB /
     *        R=4), and CE0 (+10 dB / R=1 control) per 3GPP TS 36.213 Sec. 7.2.
     */
    void VerifyMsg3PerSubframeSinrAndImmediateDlLinkAdaptation()
    {
        struct RachSinrCase
        {
            const char* label;             ///< Diagnostic label
            EmtcCeLevel ceLevel;           ///< RACH CE level (CE0..CE3)
            EmtcCeMode ceMode;             ///< Expected CE mode (A or B)
            uint16_t rarReps;              ///< Expected RAR PDSCH repetitions
            double rawDlSinrDb;            ///< Per-subframe raw DL SINR (dB)
            double rawUl6PrbSinrDb;        ///< Per-subframe raw 6-PRB UL SINR (dB)
            uint64_t dlStartMs;            ///< First DL packet enqueue time (ms)
            uint64_t dlSpacingMs;          ///< Spacing between 3 DL packets (ms)
            uint64_t stopMs;               ///< Simulation stop time (ms)
            uint32_t pktBytes;             ///< DL packet size (bytes)
            int64_t seed;                  ///< Deterministic RNG seed
        };

        const std::array<RachSinrCase, 4> cases = {{
            {"1a CE2 (R=16 RAR, -10 dB DL)",
             EmtcCeLevel::CE_LEVEL_2,
             EmtcCeMode::CE_MODE_B,
             16,
             -10.0,
             -10.0,
             200,
             80,
             550,
             16,
             8100},
            {"1b CE3 (R=64 RAR, -14 dB DL)",
             EmtcCeLevel::CE_LEVEL_3,
             EmtcCeMode::CE_MODE_B,
             64,
             -14.0,
             -14.0,
             420,
             180,
             1100,
             16,
             8200},
            {"1c CE1 (R=4 RAR, -3 dB DL)",
             EmtcCeLevel::CE_LEVEL_1,
             EmtcCeMode::CE_MODE_A,
             4,
             -3.0,
             -3.0,
             100,
             40,
             320,
             20,
             8300},
            {"1d CE0 control (R=1 RAR, +10 dB DL)",
             EmtcCeLevel::CE_LEVEL_0,
             EmtcCeMode::CE_MODE_A,
             1,
             10.0,
             10.0,
             80,
             30,
             240,
             32,
             8400},
        }};

        for (const auto& tc : cases)
        {
            const double expectedEffSinrDb = ComputeExpectedEffectiveSinrDb(tc.rawDlSinrDb);
            uint8_t expectedMcs = 0;
            uint16_t expectedDataReps = 1;
            EmtcCommon::SelectMcsAndRepetitions(expectedEffSinrDb,
                                                EmtcUeCategory::CAT_M1,
                                                tc.ceMode,
                                                expectedMcs,
                                                expectedDataReps,
                                                EmtcDirection::DOWNLINK);
            uint16_t expectedMpdcchReps =
                (expectedDataReps == 1)
                    ? 1
                    : std::clamp<uint16_t>(
                          static_cast<uint16_t>(std::max<uint16_t>(1, expectedDataReps / 2)),
                          1,
                          (tc.ceMode == EmtcCeMode::CE_MODE_B) ? 64 : 8);

            CaptureStore store;
            EmtcRrcState finalState = EmtcRrcState::RRC_IDLE;
            uint16_t assignedRnti = 0;
            uint32_t rachAttempts = 0;
            uint32_t dlRxCount = 0;
            EmtcHarqStats dlHarqStats;

            {
                const double dlLossDb = ComputeDlLossDbForRawSinr(tc.rawDlSinrDb, kSystemPrbs);
                const double ulLossDb = ComputeUlLossDbForRawSinr(tc.rawUl6PrbSinrDb, 6);
                DeterministicCellRig rig(dlLossDb,
                                         ulLossDb,
                                         EmtcDuplexMode::HD_FDD,
                                         tc.seed,
                                         &store);

                // Suppress periodic SIB1-BR and periodic CQI so Msg3 seeding is tested in pure
                // isolation without CQI masking a poisoned eNB dlSinrDb.
                rig.enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(10.0));
                rig.ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(Seconds(10.0)));

                rig.ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &dlRxCount));

                rig.helper->AttachViaRach(rig.ueDevs,
                                          rig.enbDev,
                                          MilliSeconds(20),
                                          Seconds(0.0),
                                          tc.ceLevel);

                for (uint32_t p = 0; p < 3; ++p)
                {
                    Simulator::Schedule(MilliSeconds(tc.dlStartMs + p * tc.dlSpacingMs),
                                        [enbDev = rig.enbDev,
                                         ueDev = rig.ueDev,
                                         sz = tc.pktBytes]() {
                                            uint16_t rnti = ueDev->GetRrc()->GetRnti();
                                            if (rnti != 0)
                                            {
                                                enbDev->GetRrc()->SendDlDataToRnti(
                                                    rnti,
                                                    Create<Packet>(sz));
                                            }
                                        });
                }

                Simulator::Stop(MilliSeconds(tc.stopMs));
                Simulator::Run();

                finalState = rig.ueDev->GetRrc()->GetState();
                assignedRnti = rig.ueDev->GetRrc()->GetRnti();
                rachAttempts = rig.ueDev->GetMac()->GetRachAttempts();
                if (assignedRnti != 0)
                {
                    dlHarqStats = rig.enbDev->GetMac()->GetUeDlHarqStats(assignedRnti);
                }
            }

            NS_TEST_EXPECT_MSG_EQ(finalState,
                                  EmtcRrcState::RRC_CONNECTED,
                                  tc.label << ": UE must complete 4-step RACH");
            NS_TEST_EXPECT_MSG_NE(assignedRnti, 0u, tc.label << ": UE must receive non-zero RNTI");
            NS_TEST_EXPECT_MSG_EQ(rachAttempts,
                                  1u,
                                  tc.label << ": 4-step RACH must succeed on first attempt");
            NS_TEST_EXPECT_MSG_EQ(store.msg3s.size(),
                                  1u,
                                  tc.label << ": Exactly 1 Msg3 RRCConnectionRequest transmitted");
            if (!store.msg3s.empty())
            {
                // Verify per-subframe effective DL SINR (NOT inflated by +10*log10(rarReps)).
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    store.msg3s[0].measuredSinrDb,
                    expectedEffSinrDb,
                    0.5,
                    tc.label << ": Msg3 measuredSinrDb must carry per-subframe DL SINR, not "
                             << "repetition-combined RAR SINR (R=" << tc.rarReps << ")");
            }

            // Verify zero periodic CQI intervened before DL packets were scheduled.
            uint32_t cqiCount = 0;
            for (const auto& ctrl : store.ulCtrlMsgs)
            {
                if (ctrl.msgType == EmtcControlMessage::MessageType::CQI_REPORT)
                {
                    ++cqiCount;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(cqiCount,
                                  0u,
                                  tc.label << ": Test isolation sanity: zero periodic CQI emitted");

            // Verify eNB initial DL grants match per-subframe SelectMcsAndRepetitions output.
            NS_TEST_EXPECT_MSG_GT_OR_EQ(store.dlGrants.size(),
                                        3u,
                                        tc.label << ": eNB must schedule all 3 DL packets");
            if (!store.dlGrants.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(store.dlGrants[0].mcs),
                                      static_cast<uint32_t>(expectedMcs),
                                      tc.label << ": Initial DL MCS must match per-subframe SINR");
                NS_TEST_EXPECT_MSG_EQ(
                    store.dlGrants[0].dataReps,
                    expectedDataReps,
                    tc.label << ": Initial DL dataReps must match per-subframe SINR");
            }

            // Verify corresponding user-data DL MPDCCH DCI repetitions (not poisoned to R=2).
            std::optional<CapturedDlDci> firstDataDci;
            for (const auto& dci : store.dlDcis)
            {
                if (!dci.isRar && !dci.isMsg4 && dci.rnti == assignedRnti)
                {
                    firstDataDci = dci;
                    break;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(firstDataDci.has_value(),
                                  true,
                                  tc.label << ": User-data DL MPDCCH DCI transmitted");
            if (firstDataDci.has_value())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    firstDataDci->mpdcchReps,
                    expectedMpdcchReps,
                    tc.label << ": Initial DL MPDCCH repetitions must match per-subframe SINR");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(firstDataDci->mcs),
                                      static_cast<uint32_t>(expectedMcs),
                                      tc.label << ": Initial DL DCI MCS must match");
                NS_TEST_EXPECT_MSG_EQ(firstDataDci->dataReps,
                                      expectedDataReps,
                                      tc.label << ": Initial DL DCI dataReps must match");
            }

            // Verify reliable immediate DL delivery with zero TB drops (not 99.98-100% BLER).
            NS_TEST_EXPECT_MSG_EQ(dlRxCount,
                                  3u,
                                  tc.label << ": All 3 immediate post-RACH DL packets must deliver");
            NS_TEST_EXPECT_MSG_EQ(dlHarqStats.maxRetxDrops,
                                  0u,
                                  tc.label << ": Zero DL HARQ TB drops after RACH");
            if (tc.ceLevel == EmtcCeLevel::CE_LEVEL_1)
            {
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    dlHarqStats.retxCount,
                    1u,
                    tc.label << ": CE1 initial DL BLER must stay low (not 99.98% MCS 6 failure)");
            }
        }
    }

    /**
     * @brief Sub-test 2: Verify TS 36.213 Sec. 10.1.2.2.1 / TS 36.331 Sec. 6.3.2 PUCCH repetition
     *        compliance for periodic CQI_REPORT across CE Mode B (CE2/CE3: >= 4 in {4, 8, 16, 32})
     *        and CE Mode A (CE0: in {1, 2, 4, 8}), plus deep-coverage UL PUCCH decode and closed-
     *        loop DL link adaptation recovery at -10 dB raw UL PUCCH SINR (-10.6 dB eff).
     */
    void VerifyModeBCqiPucchRepetitionsAndDeepCoverageSinrRecovery()
    {
        // 2a. Verify over-the-air UL_PUCCH CQI_REPORT repetition counts and full-bundle
        //     transmission across CE Mode B (CE2 and CE3) and CE Mode A (CE0).
        struct CqiRepComplianceCase
        {
            const char* label;
            EmtcCeMode ceMode;
            EmtcCeLevel ceLevel;
            double rawDlSinrDb;
            double rawUlPucchSinrDb;
            int64_t seed;
        };

        const std::array<CqiRepComplianceCase, 3> repCases = {{
            {"2a-i CE Mode B CE2 CQI PUCCH reps",
             EmtcCeMode::CE_MODE_B,
             EmtcCeLevel::CE_LEVEL_2,
             -10.0,
             -10.0,
             8500},
            {"2a-ii CE Mode B CE3 CQI PUCCH reps",
             EmtcCeMode::CE_MODE_B,
             EmtcCeLevel::CE_LEVEL_3,
             -14.0,
             -10.0,
             8550},
            {"2a-iii CE Mode A CE0 CQI PUCCH reps",
             EmtcCeMode::CE_MODE_A,
             EmtcCeLevel::CE_LEVEL_0,
             10.0,
             10.0,
             8600},
        }};

        for (const auto& tc : repCases)
        {
            const double expectedEffDlSinrDb = ComputeExpectedEffectiveSinrDb(tc.rawDlSinrDb);
            CaptureStore store;
            uint16_t rnti = 0;

            {
                const double dlLossDb = ComputeDlLossDbForRawSinr(tc.rawDlSinrDb, kSystemPrbs);
                const double ulLossDb = ComputeUlLossDbForRawSinr(tc.rawUlPucchSinrDb, 1);
                DeterministicCellRig rig(dlLossDb,
                                         ulLossDb,
                                         EmtcDuplexMode::HD_FDD,
                                         tc.seed,
                                         &store);
                rig.enbDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(53));
                rig.ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(40)));
                rig.helper->Attach(rig.ueDevs, rig.enbDev, tc.ceMode, tc.ceLevel);
                rnti = rig.ueDev->GetRrc()->GetRnti();

                Simulator::Stop(MilliSeconds(260));
                Simulator::Run();
            }

            // Group captured UL_PUCCH subframes by logicalSubframe to verify bundle completeness.
            std::map<uint64_t, uint32_t> pucchSfCountByLogicalSf;
            for (const auto& sf : store.ulPucchSfs)
            {
                if (sf.rnti == rnti)
                {
                    ++pucchSfCountByLogicalSf[sf.logicalSubframe];
                }
            }

            uint32_t cqiBundles = 0;
            for (const auto& sf : store.ulPucchSfs)
            {
                if (sf.rnti != rnti || !sf.hasCqi)
                {
                    continue;
                }
                ++cqiBundles;
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(sf.ceMode),
                                      static_cast<uint32_t>(tc.ceMode),
                                      tc.label << ": UL_PUCCH CQI ceMode must match UE CE mode");
                if (tc.ceMode == EmtcCeMode::CE_MODE_B)
                {
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(
                        sf.totalRepetitions,
                        4u,
                        tc.label << ": TS 36.213 Sec. 10.1.2.2.1 / TS 36.331 "
                                 << "pucch-NumRepetitionCE-ModeB-r13 minimum is 4 reps (not 1)");
                    NS_TEST_EXPECT_MSG_EQ(
                        IsValidModeBPucchReps(sf.totalRepetitions),
                        true,
                        tc.label << ": CE Mode B CQI PUCCH reps=" << sf.totalRepetitions
                                 << " must be in {4, 8, 16, 32}");
                }
                else
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        IsValidModeAPucchReps(sf.totalRepetitions),
                        true,
                        tc.label << ": CE Mode A CQI PUCCH reps=" << sf.totalRepetitions
                                 << " must be in {1, 2, 4, 8}");
                }
                NS_TEST_EXPECT_MSG_EQ(pucchSfCountByLogicalSf[sf.logicalSubframe],
                                      static_cast<uint32_t>(sf.totalRepetitions),
                                      tc.label << ": All R UL_PUCCH CQI repetitions must transmit");
                NS_TEST_EXPECT_MSG_EQ_TOL(sf.cqiSinrDb,
                                          expectedEffDlSinrDb,
                                          0.5,
                                          tc.label << ": CQI must report per-subframe DL SINR");
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(cqiBundles,
                                        3u,
                                        tc.label << ": UE must transmit >= 3 periodic CQI bundles");
        }

        // 2b. Deep-coverage UL PUCCH decode and closed-loop DL recovery at -10 dB raw 1-PRB UL
        //     PUCCH SINR (-10.6 dB eff: R=1 BLER = 99.62%, R>=4 BLER <= 0.52%).
        {
            const double degradedEffDlSinrDb = ComputeExpectedEffectiveSinrDb(-10.0);
            uint8_t expectedDegradedMcs = 0;
            uint16_t expectedDegradedReps = 1;
            EmtcCommon::SelectMcsAndRepetitions(degradedEffDlSinrDb,
                                                EmtcUeCategory::CAT_M1,
                                                EmtcCeMode::CE_MODE_B,
                                                expectedDegradedMcs,
                                                expectedDegradedReps,
                                                EmtcDirection::DOWNLINK);

            CaptureStore store;
            uint16_t rnti = 0;
            uint32_t warmupDlRx = 0;
            uint32_t totalDlRx = 0;
            EmtcHarqStats dlHarqStats;

            {
                const double goodDlLoss = ComputeDlLossDbForRawSinr(5.0, kSystemPrbs);
                const double goodUlLoss = ComputeUlLossDbForRawSinr(5.0, 1);
                const double badDlLoss = ComputeDlLossDbForRawSinr(-10.0, kSystemPrbs);
                const double badUlPucchLoss = ComputeUlLossDbForRawSinr(-10.0, 1);

                DeterministicCellRig rig(goodDlLoss,
                                         goodUlLoss,
                                         EmtcDuplexMode::HD_FDD,
                                         8650,
                                         &store);
                rig.enbDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(53));
                rig.ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(40)));
                rig.helper->Attach(rig.ueDevs,
                                   rig.enbDev,
                                   EmtcCeMode::CE_MODE_B,
                                   EmtcCeLevel::CE_LEVEL_2);
                rnti = rig.ueDev->GetRrc()->GetRnti();

                rig.ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &totalDlRx));

                // Phase 1: after t=40 ms CQI updates eNB dlSinrDb to +5 dB (MCS 9, reps 4), send
                // 1 warmup DL packet at t=70 ms to prove eNB initially operates at high MCS.
                Simulator::Schedule(MilliSeconds(70), [enbDev = rig.enbDev, rnti]() {
                    enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(16));
                });
                Simulator::Schedule(MilliSeconds(135), [&]() { warmupDlRx = totalDlRx; });

                // Phase 2 (t=140 ms): degrade DL to -10 dB and UL 1-PRB PUCCH to -10 dB.
                // SIB1-BR at t=159 ms updates UE per-subframe DL SINR to -10.6 dB; periodic CQI
                // reports at t=200..360 ms must decode over -10 dB UL PUCCH and correct dlSinrDb.
                Simulator::Schedule(MilliSeconds(140), [&rig, badDlLoss, badUlPucchLoss]() {
                    rig.SetDlLossDb(badDlLoss);
                    rig.SetUlLossDb(badUlPucchLoss);
                });

                // Phase 3 (t=415, 535, 655 ms): send 3 DL packets under degraded -10 dB DL.
                for (uint32_t p = 0; p < 3; ++p)
                {
                    Simulator::Schedule(MilliSeconds(415 + p * 120), [enbDev = rig.enbDev, rnti]() {
                        enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(16));
                    });
                }

                Simulator::Stop(MilliSeconds(950));
                Simulator::Run();

                dlHarqStats = rig.enbDev->GetMac()->GetUeDlHarqStats(rnti);
            }

            // Confirm Phase 1 warmup ran at MCS 9, dataReps 4 (proving eNB had stale +5 dB SINR).
            bool sawWarmupHighMcs = false;
            std::vector<CapturedDlSchedGrant> phase3Grants;
            for (const auto& g : store.dlGrants)
            {
                if (g.rnti != rnti)
                {
                    continue;
                }
                if (g.absSf < 140 && g.mcs == 9 && g.dataReps == 4)
                {
                    sawWarmupHighMcs = true;
                }
                else if (g.absSf >= 415)
                {
                    phase3Grants.push_back(g);
                }
            }

            uint32_t degradedCqiCount = 0;
            for (const auto& sf : store.ulPucchSfs)
            {
                if (sf.rnti == rnti && sf.hasCqi && sf.txTime >= MilliSeconds(165) &&
                    sf.txTime <= MilliSeconds(415))
                {
                    ++degradedCqiCount;
                    NS_TEST_EXPECT_MSG_EQ(
                        IsValidModeBPucchReps(sf.totalRepetitions),
                        true,
                        "2b: CE Mode B CQI at -10 dB UL PUCCH SINR must use {4, 8, 16, 32} reps");
                    NS_TEST_EXPECT_MSG_EQ_TOL(
                        sf.cqiSinrDb,
                        degradedEffDlSinrDb,
                        0.5,
                        "2b: Degraded-phase CQI must report -10.6 dB per-subframe DL SINR");
                }
            }

            NS_TEST_EXPECT_MSG_EQ(warmupDlRx,
                                  1u,
                                  "2b: Phase 1 warmup DL packet must deliver at +5 dB DL");
            NS_TEST_EXPECT_MSG_EQ(sawWarmupHighMcs,
                                  true,
                                  "2b: Phase 1 eNB dlSinrDb must initially select MCS 9 / reps 4");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(degradedCqiCount,
                                        2u,
                                        "2b: UE must transmit CQI during degraded Phase 2");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(phase3Grants.size(),
                                        3u,
                                        "2b: eNB must schedule Phase 3 DL packets");
            if (!phase3Grants.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(phase3Grants[0].mcs),
                    static_cast<uint32_t>(expectedDegradedMcs),
                    "2b: Multi-rep CE Mode B CQI must decode at -10 dB UL and adapt DL to MCS 0");
                NS_TEST_EXPECT_MSG_EQ(
                    phase3Grants[0].dataReps,
                    expectedDegradedReps,
                    "2b: Multi-rep CE Mode B CQI must decode at -10 dB UL and adapt dataReps to 8");
            }
            NS_TEST_EXPECT_MSG_EQ(
                totalDlRx,
                4u,
                "2b: All 3 Phase 3 DL packets (plus 1 warmup) must deliver after CQI recovery");
            NS_TEST_EXPECT_MSG_EQ(dlHarqStats.maxRetxDrops,
                                  0u,
                                  "2b: Zero DL HARQ TB drops after CE Mode B CQI recovery");
        }
    }

    /**
     * @brief Sub-test 3: Verify EmtcUeMac::SendPeriodicBsrAndCqi does NOT starve CQI_REPORT when
     *        UL RLC buffer > 0 (both persistent UL backlog without PUSCH draining and live
     *        bidirectional HD-FDD CE Mode B traffic), avoids UL_PUCCH BSR/CQI self-collision, and
     *        adapts DL link quality cleanly across CE Mode B and CE Mode A.
     */
    void VerifyPeriodicCqiNotStarvedWhenUlBufferNonEmpty()
    {
        // 3a. Persistent UL RLC backlog (ulRlc->GetBufferBytes() == 500 > 0 across all periodic
        //     ticks): verify both BSR and CQI_REPORT are sent without UL_PUCCH subframe overlap
        //     and eNB adapts DL link quality cleanly in both CE Mode B (-10 dB UL PUCCH) and
        //     CE Mode A (-3 dB UL PUCCH).
        struct BacklogCqiCase
        {
            const char* label;
            EmtcCeMode ceMode;
            EmtcCeLevel ceLevel;
            double degradedDlSinrDb;
            double degradedUlPucchSinrDb;
            uint8_t expectedWarmupMcs;
            uint16_t expectedWarmupReps;
            int64_t seed;
        };

        const std::array<BacklogCqiCase, 2> backlogCases = {{
            {"3a-i CE Mode B persistent UL backlog",
             EmtcCeMode::CE_MODE_B,
             EmtcCeLevel::CE_LEVEL_2,
             -10.0,
             -10.0,
             9,
             4,
             8700},
            {"3a-ii CE Mode A persistent UL backlog",
             EmtcCeMode::CE_MODE_A,
             EmtcCeLevel::CE_LEVEL_1,
             -3.0,
             -3.0,
             7,
             1,
             8750},
        }};

        for (const auto& tc : backlogCases)
        {
            const double expectedEffDlSinrDb = ComputeExpectedEffectiveSinrDb(tc.degradedDlSinrDb);
            uint8_t expectedDegradedMcs = 0;
            uint16_t expectedDegradedReps = 1;
            EmtcCommon::SelectMcsAndRepetitions(expectedEffDlSinrDb,
                                                EmtcUeCategory::CAT_M1,
                                                tc.ceMode,
                                                expectedDegradedMcs,
                                                expectedDegradedReps,
                                                EmtcDirection::DOWNLINK);

            CaptureStore store;
            uint16_t rnti = 0;
            uint32_t warmupDlRx = 0;
            uint32_t totalDlRx = 0;
            uint32_t ulBufAt190 = 0;
            uint32_t ulBufAt350 = 0;
            uint32_t ulBufAt550 = 0;
            EmtcHarqStats dlHarqStats;

            {
                const double goodDlLoss = ComputeDlLossDbForRawSinr(5.0, kSystemPrbs);
                const double goodUlLoss = ComputeUlLossDbForRawSinr(5.0, 1);
                const double badDlLoss = ComputeDlLossDbForRawSinr(tc.degradedDlSinrDb, kSystemPrbs);
                const double badUlPucchLoss = ComputeUlLossDbForRawSinr(tc.degradedUlPucchSinrDb, 1);

                DeterministicCellRig rig(goodDlLoss,
                                         goodUlLoss,
                                         EmtcDuplexMode::HD_FDD,
                                         tc.seed,
                                         &store);
                rig.enbDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(53));
                rig.ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(40)));
                rig.helper->Attach(rig.ueDevs, rig.enbDev, tc.ceMode, tc.ceLevel);
                rnti = rig.ueDev->GetRrc()->GetRnti();

                rig.ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &totalDlRx));

                // Phase 1: seed eNB dlSinrDb to +5 dB and verify warmup DL packet uses high MCS.
                Simulator::Schedule(MilliSeconds(90), [enbDev = rig.enbDev, rnti]() {
                    enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(16));
                });
                Simulator::Schedule(MilliSeconds(128), [&]() { warmupDlRx = totalDlRx; });

                // Phase 2 (t=130 ms): keep UL RLC buffer strictly > 0 across 9 periodic ticks
                // [200..520 ms] while degrading DL and UL PUCCH at t=140 ms.
                Simulator::Schedule(MilliSeconds(130), [enbDev = rig.enbDev, ueDev = rig.ueDev, rnti]() {
                    enbDev->GetMac()->SetUeUlSyncStatus(rnti, false);
                    ueDev->GetRrc()->SendUlData(Create<Packet>(500));
                });
                Simulator::Schedule(MilliSeconds(140), [&rig, badDlLoss, badUlPucchLoss]() {
                    rig.SetDlLossDb(badDlLoss);
                    rig.SetUlLossDb(badUlPucchLoss);
                });

                Simulator::Schedule(MilliSeconds(190), [&]() {
                    ulBufAt190 = rig.ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });
                Simulator::Schedule(MilliSeconds(350), [&]() {
                    ulBufAt350 = rig.ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });
                Simulator::Schedule(MilliSeconds(550), [&]() {
                    ulBufAt550 = rig.ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });

                // Phase 3 (t=575, 695, 815 ms): send 3 DL packets while UL buffer is still > 0.
                for (uint32_t p = 0; p < 3; ++p)
                {
                    Simulator::Schedule(MilliSeconds(575 + p * 120), [enbDev = rig.enbDev, rnti]() {
                        enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(16));
                    });
                }

                Simulator::Stop(MilliSeconds(1100));
                Simulator::Run();

                dlHarqStats = rig.enbDev->GetMac()->GetUeDlHarqStats(rnti);
            }

            // Confirm UL RLC buffer stayed strictly > 0 throughout the entire Phase 2 window
            // (EmtcRlc adds framing header bytes to the 500-byte queued SDU).
            NS_TEST_EXPECT_MSG_GT_OR_EQ(ulBufAt190, 500u, tc.label << ": UL buffer > 0 at t=190 ms");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(ulBufAt350, 500u, tc.label << ": UL buffer > 0 at t=350 ms");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(ulBufAt550, 500u, tc.label << ": UL buffer > 0 at t=550 ms");
            NS_TEST_EXPECT_MSG_EQ(warmupDlRx, 1u, tc.label << ": Phase 1 warmup DL delivered");

            // Count BSR and CQI bundles in [165, 555] ms and verify zero UL_PUCCH self-overlap.
            uint32_t bsrInWindow = 0;
            uint32_t cqiInWindow = 0;
            std::map<uint64_t, uint32_t> pucchTxPerMs;
            for (const auto& sf : store.ulPucchSfs)
            {
                if (sf.rnti != rnti || sf.txTime < MilliSeconds(165) ||
                    sf.txTime > MilliSeconds(555))
                {
                    continue;
                }
                const uint64_t ms = static_cast<uint64_t>(sf.txTime.GetMilliSeconds());
                ++pucchTxPerMs[ms];

                if (sf.hasBsr)
                {
                    ++bsrInWindow;
                    if (tc.ceMode == EmtcCeMode::CE_MODE_B)
                    {
                        NS_TEST_EXPECT_MSG_EQ(
                            IsValidModeBPucchReps(sf.totalRepetitions),
                            true,
                            tc.label << ": CE Mode B BSR PUCCH reps must be in {4, 8, 16, 32}");
                    }
                }
                if (sf.hasCqi)
                {
                    ++cqiInWindow;
                    if (tc.ceMode == EmtcCeMode::CE_MODE_B)
                    {
                        NS_TEST_EXPECT_MSG_EQ(
                            IsValidModeBPucchReps(sf.totalRepetitions),
                            true,
                            tc.label << ": CE Mode B CQI PUCCH reps must be in {4, 8, 16, 32}");
                    }
                    else
                    {
                        NS_TEST_EXPECT_MSG_EQ(
                            IsValidModeAPucchReps(sf.totalRepetitions),
                            true,
                            tc.label << ": CE Mode A CQI PUCCH reps must be in {1, 2, 4, 8}");
                    }
                    NS_TEST_EXPECT_MSG_EQ_TOL(
                        sf.cqiSinrDb,
                        expectedEffDlSinrDb,
                        0.5,
                        tc.label << ": CQI during UL backlog must report per-subframe DL SINR");
                }
            }

            uint32_t overlappingPucchMs = 0;
            for (const auto& kv : pucchTxPerMs)
            {
                if (kv.second > 1u)
                {
                    ++overlappingPucchMs;
                }
            }

            NS_TEST_EXPECT_MSG_GT_OR_EQ(bsrInWindow,
                                        1u,
                                        tc.label << ": Periodic BSR must transmit during UL backlog");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                cqiInWindow,
                1u,
                tc.label << ": Periodic CQI_REPORT must NOT be starved while UL RLC buffer > 0");
            NS_TEST_EXPECT_MSG_EQ(
                overlappingPucchMs,
                0u,
                tc.label << ": BSR and CQI UL_PUCCH bundles must not collide in the same subframe");

            bool sawWarmupGrant = false;
            std::vector<CapturedDlSchedGrant> phase3Grants;
            for (const auto& g : store.dlGrants)
            {
                if (g.rnti != rnti)
                {
                    continue;
                }
                if (g.absSf < 140 && g.mcs == tc.expectedWarmupMcs &&
                    g.dataReps == tc.expectedWarmupReps)
                {
                    sawWarmupGrant = true;
                }
                else if (g.absSf >= 570)
                {
                    phase3Grants.push_back(g);
                }
            }

            NS_TEST_EXPECT_MSG_EQ(sawWarmupGrant,
                                  true,
                                  tc.label << ": Phase 1 warmup used stale +5 dB high MCS");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(phase3Grants.size(),
                                        3u,
                                        tc.label << ": eNB scheduled Phase 3 DL packets");
            if (!phase3Grants.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(phase3Grants[0].mcs),
                    static_cast<uint32_t>(expectedDegradedMcs),
                    tc.label << ": eNB DL MCS must adapt from CQI received during UL backlog");
                NS_TEST_EXPECT_MSG_EQ(
                    phase3Grants[0].dataReps,
                    expectedDegradedReps,
                    tc.label << ": eNB DL dataReps must adapt from CQI received during UL backlog");
            }
            NS_TEST_EXPECT_MSG_EQ(totalDlRx,
                                  4u,
                                  tc.label << ": All 3 Phase 3 DL packets must deliver cleanly");
            NS_TEST_EXPECT_MSG_EQ(dlHarqStats.maxRetxDrops,
                                  0u,
                                  tc.label << ": Zero DL TB drops under persistent UL backlog");
        }

        // 3b. Live bidirectional HD-FDD CE Mode B cell with continuous UL PUSCH traffic keeping
        //     UL RLC buffer > 0 while DL degrades from +5 dB to -10 dB.
        {
            const double degradedEffDlSinrDb = ComputeExpectedEffectiveSinrDb(-10.0);
            uint8_t expectedDegradedMcs = 0;
            uint16_t expectedDegradedReps = 1;
            EmtcCommon::SelectMcsAndRepetitions(degradedEffDlSinrDb,
                                                EmtcUeCategory::CAT_M1,
                                                EmtcCeMode::CE_MODE_B,
                                                expectedDegradedMcs,
                                                expectedDegradedReps,
                                                EmtcDirection::DOWNLINK);

            CaptureStore store;
            uint16_t rnti = 0;
            uint32_t ulRxCount = 0;
            uint32_t dlRxCount = 0;
            uint32_t ulBufAt200 = 0;
            uint32_t ulBufAt320 = 0;
            uint32_t ulBufAt440 = 0;

            {
                const double goodDlLoss = ComputeDlLossDbForRawSinr(5.0, kSystemPrbs);
                const double badDlLoss = ComputeDlLossDbForRawSinr(-10.0, kSystemPrbs);
                // 6-PRB UL PUSCH at -10 dB raw SINR so active UL PUSCH transfers cleanly.
                const double ulLoss = ComputeUlLossDbForRawSinr(-10.0, 6);

                DeterministicCellRig rig(goodDlLoss,
                                         ulLoss,
                                         EmtcDuplexMode::HD_FDD,
                                         8800,
                                         &store);
                rig.enbDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(53));
                rig.ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(40)));
                rig.helper->Attach(rig.ueDevs,
                                   rig.enbDev,
                                   EmtcCeMode::CE_MODE_B,
                                   EmtcCeLevel::CE_LEVEL_2);
                rnti = rig.ueDev->GetRrc()->GetRnti();

                rig.ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &dlRxCount));
                rig.enbDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/, uint16_t /*rxRnti*/) { ++(*cnt); },
                    &ulRxCount));

                // Warmup DL packet at +5 dB DL (after t=40 ms CQI sets dlSinrDb = +5 dB).
                Simulator::Schedule(MilliSeconds(90), [enbDev = rig.enbDev, rnti]() {
                    enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(16));
                });

                // Continuous UL stream keeping UL RLC buffer > 0 from t=130 ms past t=450 ms.
                for (uint32_t k = 0; k < 7; ++k)
                {
                    Simulator::Schedule(MilliSeconds(130 + k * 50), [ueDev = rig.ueDev]() {
                        ueDev->GetRrc()->SendUlData(Create<Packet>(64));
                    });
                }

                // Degrade DL to -10 dB at t=140 ms while UL PUSCH traffic is actively running.
                Simulator::Schedule(MilliSeconds(140), [&rig, badDlLoss]() {
                    rig.SetDlLossDb(badDlLoss);
                });

                Simulator::Schedule(MilliSeconds(200), [&]() {
                    ulBufAt200 = rig.ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });
                Simulator::Schedule(MilliSeconds(320), [&]() {
                    ulBufAt320 = rig.ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });
                Simulator::Schedule(MilliSeconds(440), [&]() {
                    ulBufAt440 = rig.ueDev->GetRrc()->GetUlRlc()->GetBufferBytes();
                });

                // Send 3 DL packets after DL degradation + active UL window.
                for (uint32_t p = 0; p < 3; ++p)
                {
                    Simulator::Schedule(MilliSeconds(520 + p * 140), [enbDev = rig.enbDev, rnti]() {
                        enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(16));
                    });
                }

                Simulator::Stop(MilliSeconds(1200));
                Simulator::Run();
            }

            uint32_t cqiDuringActiveUl = 0;
            for (const auto& ctrl : store.ulCtrlMsgs)
            {
                if (ctrl.rnti == rnti &&
                    ctrl.msgType == EmtcControlMessage::MessageType::CQI_REPORT &&
                    ctrl.txTime >= MilliSeconds(165) && ctrl.txTime <= MilliSeconds(515))
                {
                    ++cqiDuringActiveUl;
                    if (ctrl.signalType == EmtcSignalType::UL_PUCCH)
                    {
                        NS_TEST_EXPECT_MSG_EQ(
                            IsValidModeBPucchReps(ctrl.totalRepetitions),
                            true,
                            "3b: Active-UL CE Mode B CQI on UL_PUCCH must use {4, 8, 16, 32} reps");
                    }
                }
            }

            std::vector<CapturedDlSchedGrant> postDegradeGrants;
            for (const auto& g : store.dlGrants)
            {
                if (g.rnti == rnti && g.absSf >= 520)
                {
                    postDegradeGrants.push_back(g);
                }
            }

            NS_TEST_EXPECT_MSG_GT(ulBufAt200, 0u, "3b: UL backlog active at t=200 ms");
            NS_TEST_EXPECT_MSG_GT(ulBufAt320, 0u, "3b: UL backlog active at t=320 ms");
            NS_TEST_EXPECT_MSG_GT(ulBufAt440, 0u, "3b: UL backlog active at t=440 ms");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(ulRxCount,
                                        2u,
                                        "3b: Active UL PUSCH traffic must deliver to eNB RRC");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                cqiDuringActiveUl,
                1u,
                "3b: Bidirectional CE Mode B UE must emit CQI during continuous UL backlog");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(postDegradeGrants.size(),
                                        3u,
                                        "3b: eNB must schedule all 3 post-degradation DL packets");
            if (!postDegradeGrants.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(postDegradeGrants[0].mcs),
                    static_cast<uint32_t>(expectedDegradedMcs),
                    "3b: Bidirectional UE DL MCS must adapt to MCS 0 despite active UL backlog");
                NS_TEST_EXPECT_MSG_EQ(
                    postDegradeGrants[0].dataReps,
                    expectedDegradedReps,
                    "3b: Bidirectional UE DL reps must adapt to 8 despite active UL backlog");
            }
            NS_TEST_EXPECT_MSG_EQ(
                dlRxCount,
                4u,
                "3b: Bidirectional CE Mode B UE must deliver warmup + all 3 degraded DL packets");
        }
    }

    /**
     * @brief Sub-test 4: End-to-end CE2 (-10 dB DL) and CE3 (-14 dB DL) 4-step RACH attachment
     *        with periodic BSR/CQI active (and -10 dB post-RACH UL PUCCH SINR for CE2), verifying
     *        sustained 100% DL delivery instead of permanent 0% DL stall.
     */
    void VerifyEndToEndModeBRachAttachedSustainedDlDelivery()
    {
        struct E2eModeBCase
        {
            const char* label;
            EmtcCeLevel ceLevel;
            double rawDlSinrDb;
            double rachUl6PrbSinrDb;
            bool stepToDeepUlPucchAfterRach;
            uint64_t postRachStepMs;
            uint64_t firstDlMs;
            uint64_t dlSpacingMs;
            uint64_t stopMs;
            int64_t seed;
        };

        const std::array<E2eModeBCase, 2> e2eCases = {{
            {"4a E2E CE2 RACH + periodic CQI + sustained DL",
             EmtcCeLevel::CE_LEVEL_2,
             -10.0,
             -10.0,
             true,
             180,
             240,
             120,
             1050,
             8900},
            {"4b E2E CE3 RACH + periodic CQI + sustained DL",
             EmtcCeLevel::CE_LEVEL_3,
             -14.0,
             -14.0,
             true,
             370,
             495,
             240,
             2000,
             8950},
        }};

        for (const auto& tc : e2eCases)
        {
            const double expectedEffDlSinrDb = ComputeExpectedEffectiveSinrDb(tc.rawDlSinrDb);
            uint8_t expectedMcs = 0;
            uint16_t expectedDataReps = 1;
            EmtcCommon::SelectMcsAndRepetitions(expectedEffDlSinrDb,
                                                EmtcUeCategory::CAT_M1,
                                                EmtcCeMode::CE_MODE_B,
                                                expectedMcs,
                                                expectedDataReps,
                                                EmtcDirection::DOWNLINK);

            CaptureStore store;
            EmtcRrcState finalState = EmtcRrcState::RRC_IDLE;
            uint16_t assignedRnti = 0;
            uint32_t dlRxCount = 0;
            EmtcHarqStats dlHarqStats;

            {
                const double dlLossDb = ComputeDlLossDbForRawSinr(tc.rawDlSinrDb, kSystemPrbs);
                const double rachUlLossDb = ComputeUlLossDbForRawSinr(tc.rachUl6PrbSinrDb, 6);
                const double deepPucchUlLossDb = ComputeUlLossDbForRawSinr(-10.0, 1);

                DeterministicCellRig rig(dlLossDb,
                                         rachUlLossDb,
                                         EmtcDuplexMode::HD_FDD,
                                         tc.seed,
                                         &store);
                rig.enbDev->GetPhy()->SetSibBroadcastInterval(MilliSeconds(53));
                rig.ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(60)));

                rig.ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &dlRxCount));

                rig.helper->AttachViaRach(rig.ueDevs,
                                          rig.enbDev,
                                          MilliSeconds(20),
                                          Seconds(0.0),
                                          tc.ceLevel);

                if (tc.stepToDeepUlPucchAfterRach)
                {
                    Simulator::Schedule(MilliSeconds(tc.postRachStepMs),
                                        [&rig, deepPucchUlLossDb]() {
                                            rig.SetUlLossDb(deepPucchUlLossDb);
                                        });
                }

                for (uint32_t p = 0; p < 5; ++p)
                {
                    Simulator::Schedule(MilliSeconds(tc.firstDlMs + p * tc.dlSpacingMs),
                                        [enbDev = rig.enbDev, ueDev = rig.ueDev]() {
                                            uint16_t rnti = ueDev->GetRrc()->GetRnti();
                                            if (rnti != 0)
                                            {
                                                enbDev->GetRrc()->SendDlDataToRnti(
                                                    rnti,
                                                    Create<Packet>(16));
                                            }
                                        });
                }

                Simulator::Stop(MilliSeconds(tc.stopMs));
                Simulator::Run();

                finalState = rig.ueDev->GetRrc()->GetState();
                assignedRnti = rig.ueDev->GetRrc()->GetRnti();
                if (assignedRnti != 0)
                {
                    dlHarqStats = rig.enbDev->GetMac()->GetUeDlHarqStats(assignedRnti);
                }
            }

            NS_TEST_EXPECT_MSG_EQ(finalState,
                                  EmtcRrcState::RRC_CONNECTED,
                                  tc.label << ": UE must connect via 4-step RACH");
            NS_TEST_EXPECT_MSG_EQ(store.msg3s.size(), 1u, tc.label << ": 1 Msg3 transmitted");
            if (!store.msg3s.empty())
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(store.msg3s[0].measuredSinrDb,
                                          expectedEffDlSinrDb,
                                          0.5,
                                          tc.label << ": Msg3 SINR must be per-subframe");
            }

            uint32_t cqiCount = 0;
            for (const auto& sf : store.ulPucchSfs)
            {
                if (sf.rnti == assignedRnti && sf.hasCqi)
                {
                    ++cqiCount;
                    NS_TEST_EXPECT_MSG_EQ(
                        IsValidModeBPucchReps(sf.totalRepetitions),
                        true,
                        tc.label << ": Every CE Mode B CQI must use {4, 8, 16, 32} PUCCH reps");
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(cqiCount,
                                        1u,
                                        tc.label << ": Periodic CQI transmitted after RACH");

            NS_TEST_EXPECT_MSG_GT_OR_EQ(store.dlGrants.size(),
                                        5u,
                                        tc.label << ": eNB scheduled all 5 DL packets");
            for (const auto& g : store.dlGrants)
            {
                if (g.rnti == assignedRnti)
                {
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(g.mcs),
                                          static_cast<uint32_t>(expectedMcs),
                                          tc.label << ": Every DL grant must use MCS 0");
                    NS_TEST_EXPECT_MSG_EQ(g.dataReps,
                                          expectedDataReps,
                                          tc.label << ": Every DL grant must use CE Mode B reps");
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                dlRxCount,
                5u,
                tc.label << ": All 5 DL packets must deliver (no permanent 0% DL stall)");
            NS_TEST_EXPECT_MSG_EQ(dlHarqStats.maxRetxDrops,
                                  0u,
                                  tc.label << ": Zero DL HARQ TB drops across sustained delivery");
        }
    }

    void DoRun() override
    {
        VerifyMsg3PerSubframeSinrAndImmediateDlLinkAdaptation();
        VerifyModeBCqiPucchRepetitionsAndDeepCoverageSinrRecovery();
        VerifyPeriodicCqiNotStarvedWhenUlBufferNonEmpty();
        VerifyEndToEndModeBRachAttachedSustainedDlDelivery();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.212 Sec. 5.3.3.1.11 (DCI 6-0B) & Sec. 5.3.3.1.13 (DCI 6-1B),
 *        TS 36.213 Sec. 7.1.6 & Sec. 8.1, TS 36.306 (ce-PDSCH-PUSCH-MaxBandwidth-r14), and
 *        TS 36.331 (ce-PDSCH-MaxBandwidth-r14 / ce-PUSCH-MaxBandwidth-r14): Cat-M2 UEs operating
 *        in CE Mode B are restricted to a single 1.4 MHz narrowband (1 NB / max 6 PRBs) across
 *        EmtcCommon, EmtcErrorModel, EmtcScheduler (DL, UL, PF), and EmtcUePhy::SendUlData.
 */
class EmtcCatM2CeModeBSingleNarrowbandTestCase : public TestCase
{
  public:
    EmtcCatM2CeModeBSingleNarrowbandTestCase()
        : TestCase("eMTC Cat-M2 CE Mode B single narrowband (1 NB, 6 PRB) enforcement")
    {
    }

  private:
    static constexpr double kDlFreqHz = 1.8e9;        ///< DL carrier frequency (Hz)
    static constexpr double kUlFreqHz = 1.71e9;       ///< UL carrier frequency (Hz)
    static constexpr double kEnbTxPowerDbm = 43.0;    ///< eNB rated carrier TX power (dBm)
    static constexpr double kUeTxPowerDbm = 23.0;     ///< UE Power Class 3 TX power (dBm)
    static constexpr double kEnbNoiseFigureDb = 5.0;  ///< eNB receiver noise figure (dB)
    static constexpr double kUeNoiseFigureDb = 7.0;   ///< UE receiver noise figure (dB)
    static constexpr uint16_t kCellId = 1;            ///< Serving cell ID
    static constexpr uint16_t kRnti = 11;             ///< Test UE C-RNTI
    static constexpr uint16_t kFiveMhzPrbs = 25;      ///< 5 MHz carrier (4 narrowbands)

    /**
     * @brief Compute deterministic DL propagation loss (dB) producing @p targetRawSinrDb
     *        at a 0 dBi UE receiver in a @p systemPrbs carrier.
     *
     * @param targetRawSinrDb Desired per-subframe raw DL SINR (dB).
     * @param systemPrbs System carrier bandwidth in PRBs.
     * @return Required DL propagation loss (dB).
     */
    static double ComputeDlLossDbForRawSinr(double targetRawSinrDb, uint16_t systemPrbs)
    {
        const double txPsdDbmPerHz =
            kEnbTxPowerDbm - 10.0 * std::log10(static_cast<double>(systemPrbs) * EMTC_PRB_BANDWIDTH_HZ);
        const double noisePsdDbmPerHz = EMTC_THERMAL_NOISE_DBM_PER_HZ + kUeNoiseFigureDb;
        return txPsdDbmPerHz - noisePsdDbmPerHz - targetRawSinrDb;
    }

    /**
     * @brief Compute deterministic UL propagation loss (dB) producing @p targetRawSinrDb
     *        at a 0 dBi eNB receiver for a @p activePrbs UL allocation at 23 dBm UE TX power.
     *
     * @param targetRawSinrDb Desired per-subframe raw UL SINR (dB).
     * @param activePrbs Number of UL PRBs across which UE TX power is distributed.
     * @return Required UL propagation loss (dB).
     */
    static double ComputeUlLossDbForRawSinr(double targetRawSinrDb, uint8_t activePrbs)
    {
        const double txPsdDbmPerHz =
            kUeTxPowerDbm - 10.0 * std::log10(static_cast<double>(activePrbs) * EMTC_PRB_BANDWIDTH_HZ);
        const double noisePsdDbmPerHz = EMTC_THERMAL_NOISE_DBM_PER_HZ + kEnbNoiseFigureDb;
        return txPsdDbmPerHz - noisePsdDbmPerHz - targetRawSinrDb;
    }

    /**
     * @brief RAII guard for direct scheduler and HARQ unit tests.
     */
    struct SchedulerTestGuard
    {
        Ptr<EmtcScheduler> scheduler;                 ///< Scheduler under test
        std::map<uint16_t, EmtcSchedulerUeInfo> ues;  ///< Active UE map

        /**
         * @brief Construct guard wrapping a configured scheduler.
         *
         * @param sched Scheduler instance.
         * @param systemPrbs LTE carrier bandwidth in PRBs.
         */
        SchedulerTestGuard(Ptr<EmtcScheduler> sched, uint16_t systemPrbs)
            : scheduler(sched)
        {
            scheduler->ConfigureCell(systemPrbs);
        }

        /**
         * @brief Register a UE with configured category, duplex mode, CE mode, and link SINR.
         *
         * @param rnti UE C-RNTI.
         * @param cat UE category.
         * @param duplex Duplex mode.
         * @param ceMode CE mode.
         * @param dlSinrDb DL SINR (dB).
         * @param ulSinrDb UL SINR (dB).
         * @param avgDlBps Historical average DL throughput (bps).
         * @param avgUlBps Historical average UL throughput (bps).
         * @param hopping Whether narrowband frequency hopping is enabled.
         */
        void AddUe(uint16_t rnti,
                   EmtcUeCategory cat,
                   EmtcDuplexMode duplex,
                   EmtcCeMode ceMode,
                   double dlSinrDb,
                   double ulSinrDb,
                   double avgDlBps = 1000.0,
                   double avgUlBps = 1000.0,
                   bool hopping = false)
        {
            EmtcSchedulerUeInfo info;
            info.rnti = rnti;
            info.ueCategory = cat;
            info.duplexMode = duplex;
            info.ceMode = ceMode;
            info.ceLevel =
                (ceMode == EmtcCeMode::CE_MODE_B) ? EmtcCeLevel::CE_LEVEL_2 : EmtcCeLevel::CE_LEVEL_0;
            info.dlSinrDb = dlSinrDb;
            info.ulSinrDb = ulSinrDb;
            info.avgDlThroughputBps = avgDlBps;
            info.avgUlThroughputBps = avgUlBps;
            info.freqHoppingEnabled = hopping;

            const uint8_t maxDlHarq =
                EmtcCommon::GetMaxHarqProcesses(ceMode, duplex, EmtcDirection::DOWNLINK);
            const uint8_t maxUlHarq =
                EmtcCommon::GetMaxHarqProcesses(ceMode, duplex, EmtcDirection::UPLINK);
            info.dlHarq = CreateObject<EmtcHarqEntity>();
            info.dlHarq->Configure(maxDlHarq, 3, true);
            info.ulHarq = CreateObject<EmtcHarqEntity>();
            info.ulHarq->Configure(maxUlHarq, 3, true);
            ues[rnti] = std::move(info);
        }

        ~SchedulerTestGuard()
        {
            for (auto& kv : ues)
            {
                if (kv.second.dlHarq)
                {
                    kv.second.dlHarq->Dispose();
                    kv.second.dlHarq = nullptr;
                }
                if (kv.second.ulHarq)
                {
                    kv.second.ulHarq->Dispose();
                    kv.second.ulHarq = nullptr;
                }
            }
            ues.clear();
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        }

        SchedulerTestGuard(const SchedulerTestGuard&) = delete;
        SchedulerTestGuard& operator=(const SchedulerTestGuard&) = delete;
    };

    /**
     * @brief Sub-test 1: Verify EmtcCommon::GetEffectiveItbs, GetTbsBits, and GetTbsBytes
     *        clamp Cat-M2 CE Mode B PRB allocations to 6 PRBs (1 narrowband), preventing
     *        the 24-PRB 936-bit cap step-down from I_TBS=9 (936 bits) to I_TBS=1 (872 bits).
     */
    void VerifyCommonTbsAndEffectiveItbsModeBPrbCap()
    {
        for (EmtcDirection dir : {EmtcDirection::DOWNLINK, EmtcDirection::UPLINK})
        {
            const char* dirLabel = (dir == EmtcDirection::DOWNLINK) ? "DL" : "UL";

            // Explicit audit cases: MCS 9 at 24 PRBs and 12 PRBs must clamp to 6 PRBs -> I_TBS=9, 936 bits.
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(EmtcCommon::GetEffectiveItbs(9,
                                                                   24,
                                                                   EmtcUeCategory::CAT_M2,
                                                                   EmtcCeMode::CE_MODE_B,
                                                                   dir)),
                9u,
                "1[" << dirLabel
                     << "]: Cat-M2 CE Mode B MCS 9 at 24 PRBs must clamp to 6 PRBs (I_TBS=9, not 1)");
            NS_TEST_EXPECT_MSG_EQ(
                EmtcCommon::GetTbsBits(9, 24, EmtcUeCategory::CAT_M2, EmtcCeMode::CE_MODE_B, dir),
                936u,
                "1[" << dirLabel
                     << "]: Cat-M2 CE Mode B MCS 9 at 24 PRBs must yield 936 bits (not 872)");
            NS_TEST_EXPECT_MSG_EQ(
                EmtcCommon::GetTbsBytes(9, 24, EmtcUeCategory::CAT_M2, EmtcCeMode::CE_MODE_B, dir),
                117u,
                "1[" << dirLabel
                     << "]: Cat-M2 CE Mode B MCS 9 at 24 PRBs must yield 117 bytes (not 109)");

            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(EmtcCommon::GetEffectiveItbs(9,
                                                                   12,
                                                                   EmtcUeCategory::CAT_M2,
                                                                   EmtcCeMode::CE_MODE_B,
                                                                   dir)),
                9u,
                "1[" << dirLabel << "]: Cat-M2 CE Mode B MCS 9 at 12 PRBs must keep I_TBS=9");
            NS_TEST_EXPECT_MSG_EQ(
                EmtcCommon::GetTbsBits(9, 12, EmtcUeCategory::CAT_M2, EmtcCeMode::CE_MODE_B, dir),
                936u,
                "1[" << dirLabel << "]: Cat-M2 CE Mode B MCS 9 at 12 PRBs must yield 936 bits");

            // MCS 0 and MCS 5 at 24 PRBs must also clamp to 6 PRBs (152 and 504 bits).
            NS_TEST_EXPECT_MSG_EQ(
                EmtcCommon::GetTbsBits(0, 24, EmtcUeCategory::CAT_M2, EmtcCeMode::CE_MODE_B, dir),
                152u,
                "1[" << dirLabel
                     << "]: Cat-M2 CE Mode B MCS 0 at 24 PRBs must yield 152 bits (not 648)");
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(EmtcCommon::GetEffectiveItbs(5,
                                                                   24,
                                                                   EmtcUeCategory::CAT_M2,
                                                                   EmtcCeMode::CE_MODE_B,
                                                                   dir)),
                5u,
                "1[" << dirLabel << "]: Cat-M2 CE Mode B MCS 5 at 24 PRBs must keep I_TBS=5");
            NS_TEST_EXPECT_MSG_EQ(
                EmtcCommon::GetTbsBits(5, 24, EmtcUeCategory::CAT_M2, EmtcCeMode::CE_MODE_B, dir),
                504u,
                "1[" << dirLabel
                     << "]: Cat-M2 CE Mode B MCS 5 at 24 PRBs must yield 504 bits (not 872)");

            // Exhaustive parity: in CE Mode B, Cat-M2 and Cat-M1 must match for all MCS 0..24
            // and all N_PRB 1..24, with N_PRB > 6 clamped strictly to 6 PRBs.
            uint32_t itbsMismatches = 0;
            uint32_t tbsMismatches = 0;
            for (uint8_t mcs = 0; mcs <= 24; ++mcs)
            {
                const uint8_t expectedItbs = std::min<uint8_t>(mcs, 9);
                for (uint8_t prbs = 1; prbs <= 24; ++prbs)
                {
                    const uint8_t clampedPrbs = std::min<uint8_t>(prbs, EMTC_PRBS_PER_NARROWBAND);
                    const uint16_t expectedBits =
                        EmtcCommon::GetRawTbsBits(expectedItbs, clampedPrbs);

                    const uint8_t m2Itbs = EmtcCommon::GetEffectiveItbs(mcs,
                                                                        prbs,
                                                                        EmtcUeCategory::CAT_M2,
                                                                        EmtcCeMode::CE_MODE_B,
                                                                        dir);
                    const uint8_t m1Itbs = EmtcCommon::GetEffectiveItbs(mcs,
                                                                        prbs,
                                                                        EmtcUeCategory::CAT_M1,
                                                                        EmtcCeMode::CE_MODE_B,
                                                                        dir);
                    const uint16_t m2Bits = EmtcCommon::GetTbsBits(mcs,
                                                                   prbs,
                                                                   EmtcUeCategory::CAT_M2,
                                                                   EmtcCeMode::CE_MODE_B,
                                                                   dir);
                    const uint16_t m1Bits = EmtcCommon::GetTbsBits(mcs,
                                                                   prbs,
                                                                   EmtcUeCategory::CAT_M1,
                                                                   EmtcCeMode::CE_MODE_B,
                                                                   dir);
                    if (m2Itbs != expectedItbs || m2Itbs != m1Itbs)
                    {
                        ++itbsMismatches;
                    }
                    if (m2Bits != expectedBits || m2Bits != m1Bits)
                    {
                        ++tbsMismatches;
                    }
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                itbsMismatches,
                0u,
                "1[" << dirLabel
                     << "]: Cat-M2 CE Mode B effective I_TBS must match Cat-M1 across all MCS 0..24 and N_PRB 1..24");
            NS_TEST_EXPECT_MSG_EQ(
                tbsMismatches,
                0u,
                "1[" << dirLabel
                     << "]: Cat-M2 CE Mode B TBS must match Cat-M1 across all MCS 0..24 and N_PRB 1..24");
        }

        // CE Mode A regression: Cat-M2 wideband 24-PRB TBS support must remain intact.
        NS_TEST_EXPECT_MSG_EQ(
            static_cast<uint32_t>(EmtcCommon::GetEffectiveItbs(11,
                                                               23,
                                                               EmtcUeCategory::CAT_M2,
                                                               EmtcCeMode::CE_MODE_A,
                                                               EmtcDirection::DOWNLINK)),
            10u,
            "1[ModeA-reg]: Cat-M2 CE Mode A DL MCS 11 N_PRB=23 retains I_TBS=10");
        NS_TEST_EXPECT_MSG_EQ(
            EmtcCommon::GetTbsBits(11,
                                   23,
                                   EmtcUeCategory::CAT_M2,
                                   EmtcCeMode::CE_MODE_A,
                                   EmtcDirection::DOWNLINK),
            4008u,
            "1[ModeA-reg]: Cat-M2 CE Mode A DL retains 4008-bit max TBS");
        NS_TEST_EXPECT_MSG_EQ(
            EmtcCommon::GetTbsBits(9,
                                   24,
                                   EmtcUeCategory::CAT_M2,
                                   EmtcCeMode::CE_MODE_A,
                                   EmtcDirection::DOWNLINK),
            3752u,
            "1[ModeA-reg]: Cat-M2 CE Mode A DL MCS 9 N_PRB=24 retains 3752 bits");
        NS_TEST_EXPECT_MSG_EQ(
            EmtcCommon::GetTbsBits(15,
                                   24,
                                   EmtcUeCategory::CAT_M2,
                                   EmtcCeMode::CE_MODE_A,
                                   EmtcDirection::UPLINK),
            6968u,
            "1[ModeA-reg]: Cat-M2 CE Mode A UL MCS 15 N_PRB=24 retains 6968 bits");
    }

    /**
     * @brief Sub-test 2: Verify EmtcErrorModel::ComputeDataBler clamps Cat-M2 CE Mode B
     *        maxPrbs to 6 (both default numPrbs=0 and explicit numPrbs > 6), preventing the
     *        10.0 dB 50%-BLER threshold collapse (+4.5 dB down to -5.5 dB) at MCS 9.
     */
    void VerifyErrorModelModeB50PctThresholdNo10DbShift()
    {
        struct ErrorModelGuard
        {
            Ptr<EmtcErrorModel> model; ///< Managed error model

            ~ErrorModelGuard()
            {
                if (model)
                {
                    model->Dispose();
                    model = nullptr;
                }
                Simulator::Destroy();
            }
        };

        ErrorModelGuard guard{CreateObject<EmtcErrorModel>()};
        Ptr<EmtcErrorModel> em = guard.model;

        // Normative 50%-BLER thresholds (dB) for QPSK MCS 0..9 in EmtcErrorModel.
        constexpr std::array<double, 10> kQpskBler50Db = {
            -6.8, -5.5, -4.2, -2.8, -1.5, -0.2, 1.0, 2.2, 3.4, 4.5};

        for (EmtcDirection dir : {EmtcDirection::DOWNLINK, EmtcDirection::UPLINK})
        {
            const char* dirLabel = (dir == EmtcDirection::DOWNLINK) ? "DL" : "UL";

            // MCS 9, 936 bits (117 bytes): default numPrbs=0 and oversized numPrbs (12, 24)
            // must all evaluate at +4.5 dB 50%-BLER threshold (never shifted by -10.0 dB to -5.5 dB).
            for (uint8_t numPrbs : {uint8_t{0}, uint8_t{6}, uint8_t{12}, uint8_t{24}})
            {
                const double blerAtPlus4p5 = em->ComputeDataBler(EmtcCommon::DbToLinear(4.5),
                                                                 9,
                                                                 117,
                                                                 EmtcCeMode::CE_MODE_B,
                                                                 EmtcUeCategory::CAT_M2,
                                                                 dir,
                                                                 numPrbs);
                const double blerAtZero = em->ComputeDataBler(EmtcCommon::DbToLinear(0.0),
                                                              9,
                                                              117,
                                                              EmtcCeMode::CE_MODE_B,
                                                              EmtcUeCategory::CAT_M2,
                                                              dir,
                                                              numPrbs);
                const double blerAtMinus5p5 = em->ComputeDataBler(EmtcCommon::DbToLinear(-5.5),
                                                                  9,
                                                                  117,
                                                                  EmtcCeMode::CE_MODE_B,
                                                                  EmtcUeCategory::CAT_M2,
                                                                  dir,
                                                                  numPrbs);
                const double blerAtPlus7 = em->ComputeDataBler(EmtcCommon::DbToLinear(7.0),
                                                               9,
                                                               117,
                                                               EmtcCeMode::CE_MODE_B,
                                                               EmtcUeCategory::CAT_M2,
                                                               dir,
                                                               numPrbs);

                NS_TEST_EXPECT_MSG_EQ_TOL(
                    blerAtPlus4p5,
                    0.5,
                    1e-9,
                    "2[" << dirLabel << " numPrbs=" << static_cast<uint32_t>(numPrbs)
                         << "]: Cat-M2 CE Mode B MCS 9 50%-BLER threshold must stay at +4.5 dB");
                NS_TEST_EXPECT_MSG_GT(
                    blerAtZero,
                    0.999,
                    "2[" << dirLabel << " numPrbs=" << static_cast<uint32_t>(numPrbs)
                         << "]: Cat-M2 CE Mode B MCS 9 at 0.0 dB must fail (BLER > 0.999)");
                NS_TEST_EXPECT_MSG_GT(
                    blerAtMinus5p5,
                    0.9999,
                    "2[" << dirLabel << " numPrbs=" << static_cast<uint32_t>(numPrbs)
                         << "]: Cat-M2 CE Mode B MCS 9 must not have 50% threshold shifted to -5.5 dB");
                NS_TEST_EXPECT_MSG_LT(
                    blerAtPlus7,
                    0.01,
                    "2[" << dirLabel << " numPrbs=" << static_cast<uint32_t>(numPrbs)
                         << "]: Cat-M2 CE Mode B MCS 9 at +7.0 dB must decode reliably");
            }

            // Parity sweep across MCS {0, 3, 6, 9, 15, 24} and numPrbs {0, 3, 6, 12, 24}.
            for (uint8_t mcs : {uint8_t{0}, uint8_t{3}, uint8_t{6}, uint8_t{9}, uint8_t{15}, uint8_t{24}})
            {
                const uint8_t clampedMcs = std::min<uint8_t>(mcs, 9);
                const double threshSinr = EmtcCommon::DbToLinear(kQpskBler50Db[clampedMcs]);
                for (uint8_t numPrbs : {uint8_t{0}, uint8_t{3}, uint8_t{6}, uint8_t{12}, uint8_t{24}})
                {
                    const uint8_t effPrbs =
                        (numPrbs == 0) ? EMTC_PRBS_PER_NARROWBAND
                                       : std::min<uint8_t>(numPrbs, EMTC_PRBS_PER_NARROWBAND);
                    const uint16_t tbsBytes = EmtcCommon::GetTbsBytes(mcs,
                                                                      effPrbs,
                                                                      EmtcUeCategory::CAT_M1,
                                                                      EmtcCeMode::CE_MODE_B,
                                                                      dir);
                    const double m2Bler = em->ComputeDataBler(threshSinr,
                                                              mcs,
                                                              tbsBytes,
                                                              EmtcCeMode::CE_MODE_B,
                                                              EmtcUeCategory::CAT_M2,
                                                              dir,
                                                              numPrbs);
                    const double m1Bler = em->ComputeDataBler(threshSinr,
                                                              mcs,
                                                              tbsBytes,
                                                              EmtcCeMode::CE_MODE_B,
                                                              EmtcUeCategory::CAT_M1,
                                                              dir,
                                                              numPrbs);
                    NS_TEST_EXPECT_MSG_EQ_TOL(
                        m2Bler,
                        0.5,
                        1e-9,
                        "2[" << dirLabel << " mcs=" << static_cast<uint32_t>(mcs)
                             << " prbs=" << static_cast<uint32_t>(numPrbs)
                             << "]: Cat-M2 CE Mode B BLER at MCS threshold must be 0.5");
                    NS_TEST_EXPECT_MSG_EQ_TOL(
                        m2Bler,
                        m1Bler,
                        1e-12,
                        "2[" << dirLabel << " mcs=" << static_cast<uint32_t>(mcs)
                             << " prbs=" << static_cast<uint32_t>(numPrbs)
                             << "]: Cat-M2 CE Mode B BLER must match Cat-M1 CE Mode B");
                }
            }
        }

        // CE Mode A regression: Cat-M2 default numPrbs=0 still resolves wideband 24-PRB cap.
        const double modeAM2At4p5 = em->ComputeDataBler(EmtcCommon::DbToLinear(4.5),
                                                        24,
                                                        469,
                                                        EmtcCeMode::CE_MODE_A,
                                                        EmtcUeCategory::CAT_M2,
                                                        EmtcDirection::DOWNLINK,
                                                        0);
        const double modeAM2At10 = em->ComputeDataBler(EmtcCommon::DbToLinear(10.0),
                                                       24,
                                                       469,
                                                       EmtcCeMode::CE_MODE_A,
                                                       EmtcUeCategory::CAT_M2,
                                                       EmtcDirection::DOWNLINK,
                                                       0);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            modeAM2At4p5,
            0.5,
            1e-9,
            "2[ModeA-reg]: Cat-M2 CE Mode A 469-byte DL cap retains 24-PRB effective I_TBS=9 (+4.5 dB)");
        NS_TEST_EXPECT_MSG_LT(modeAM2At10,
                              0.01,
                              "2[ModeA-reg]: Cat-M2 CE Mode A 469-byte DL decodes at 10.0 dB");
    }

    /**
     * @brief Sub-test 3: Verify EmtcScheduler::TryScheduleDlUe, EmtcScheduler::TryScheduleUlUe,
     *        and EmtcPfScheduler::RankUes enforce 1 NB / 6 PRBs for Cat-M2 in CE Mode B across
     *        all scheduler subclasses, carrier bandwidths, duplex modes, HARQ retransmissions,
     *        5 MHz narrowband multiplexing, and PF metric ranking.
     */
    void VerifySchedulersDlUlSingleNbAndPfRanking()
    {
        // 3a. Single-NB / 6-PRB allocation across RR, PF, CE-Aware, bandwidths {15, 25, 50},
        //     duplex modes {HD_FDD, FD_FDD}, high/low SINR, hopping, and HARQ retransmissions.
        const std::array<const char*, 3> schedTypes = {
            "ns3::EmtcRrScheduler",
            "ns3::EmtcPfScheduler",
            "ns3::EmtcCeAwareScheduler",
        };

        for (const char* schedType : schedTypes)
        {
            for (uint16_t sysPrbs : {uint16_t{15}, uint16_t{25}, uint16_t{50}})
            {
                for (EmtcDuplexMode duplex : {EmtcDuplexMode::FD_FDD, EmtcDuplexMode::HD_FDD})
                {
                    ObjectFactory factory;
                    factory.SetTypeId(schedType);
                    SchedulerTestGuard g(factory.Create<EmtcScheduler>(), sysPrbs);

                    // High-SINR CE Mode B (+2.0 dB -> combinedAt4Db=8.02 -> MCS 9, R=4).
                    // Schedule UL at sf=0 (MPDCCH [0..1], PUSCH [5..8]), then DL at sf=2 (FD-FDD,
                    // simultaneous with UL PUSCH [5..8]) or sf=20 (HD-FDD, after UL + guard).
                    g.AddUe(1,
                            EmtcUeCategory::CAT_M2,
                            duplex,
                            EmtcCeMode::CE_MODE_B,
                            2.0,
                            2.0,
                            1000.0,
                            1000.0,
                            true);
                    g.ues[1].dlBufferBytes = 0;
                    g.ues[1].ulBufferBytes = 2000;

                    std::vector<EmtcSchedulingGrant> dlGrants;
                    std::vector<EmtcSchedulingGrant> ulGrants;
                    g.scheduler->ScheduleSubframe(0, g.ues, dlGrants, ulGrants);

                    NS_TEST_EXPECT_MSG_EQ(ulGrants.size(),
                                          1u,
                                          "3a[" << schedType << " prbs=" << sysPrbs
                                                << "]: Cat-M2 CE Mode B UL must schedule at sf=0");
                    if (ulGrants.size() == 1u)
                    {
                        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants[0].numNarrowbands),
                                              1u,
                                              "3a[" << schedType << " prbs=" << sysPrbs
                                                    << "]: Cat-M2 CE Mode B UL must allocate 1 NB");
                        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants[0].numPrbs),
                                              6u,
                                              "3a[" << schedType << " prbs=" << sysPrbs
                                                    << "]: Cat-M2 CE Mode B UL must allocate 6 PRBs");
                        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants[0].mcs),
                                              9u,
                                              "3a: High-SINR CE Mode B UL selects MCS 9");
                        NS_TEST_EXPECT_MSG_EQ(ulGrants[0].tbsBytes,
                                              117u,
                                              "3a: Cat-M2 CE Mode B UL MCS 9 TBS must be 117 B (936 b)");
                        NS_TEST_EXPECT_MSG_EQ(
                            ulGrants[0].freqHoppingEnabled,
                            true,
                            "3a[" << schedType << " prbs=" << sysPrbs
                                  << "]: 1-NB Cat-M2 CE Mode B must keep UL hopping enabled in >=3 MHz");
                    }

                    const uint64_t dlSchedSf = (duplex == EmtcDuplexMode::FD_FDD) ? 2 : 20;
                    g.ues[1].dlBufferBytes = 2000;
                    g.ues[1].ulBufferBytes = 0;
                    std::vector<EmtcSchedulingGrant> unusedUl;
                    g.scheduler->ScheduleSubframe(dlSchedSf, g.ues, dlGrants, unusedUl);

                    NS_TEST_EXPECT_MSG_EQ(dlGrants.size(),
                                          1u,
                                          "3a[" << schedType << " prbs=" << sysPrbs
                                                << "]: Cat-M2 CE Mode B DL must schedule");
                    if (dlGrants.size() == 1u)
                    {
                        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dlGrants[0].numNarrowbands),
                                              1u,
                                              "3a[" << schedType << " prbs=" << sysPrbs
                                                    << "]: Cat-M2 CE Mode B DL must allocate 1 NB");
                        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dlGrants[0].numPrbs),
                                              6u,
                                              "3a[" << schedType << " prbs=" << sysPrbs
                                                    << "]: Cat-M2 CE Mode B DL must allocate 6 PRBs");
                        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dlGrants[0].mcs),
                                              9u,
                                              "3a: High-SINR CE Mode B DL selects MCS 9");
                        NS_TEST_EXPECT_MSG_EQ(dlGrants[0].tbsBytes,
                                              117u,
                                              "3a: Cat-M2 CE Mode B DL MCS 9 TBS must be 117 B (936 b)");
                        NS_TEST_EXPECT_MSG_EQ(
                            dlGrants[0].freqHoppingEnabled,
                            true,
                            "3a[" << schedType << " prbs=" << sysPrbs
                                  << "]: 1-NB Cat-M2 CE Mode B must keep DL hopping enabled in >=3 MHz");
                    }

                    // Verify HARQ retransmissions (UL at sf=40, DL at sf=42) also stay 1 NB / 6 PRBs.
                    if (duplex == EmtcDuplexMode::FD_FDD && sysPrbs == 25 &&
                        dlGrants.size() == 1u && ulGrants.size() == 1u)
                    {
                        auto dummyBurst = CreateObject<PacketBurst>();
                        dummyBurst->AddPacket(Create<Packet>(117));
                        g.ues[1].ulHarq->StartNewTransmission(ulGrants[0].harqProcessId,
                                                              ulGrants[0],
                                                              dummyBurst);
                        g.ues[1].ulHarq->ReceiveFeedback(ulGrants[0].harqProcessId, false);
                        g.ues[1].dlBufferBytes = 0;
                        g.ues[1].ulBufferBytes = 0;

                        std::vector<EmtcSchedulingGrant> retxDl;
                        std::vector<EmtcSchedulingGrant> retxUl;
                        g.scheduler->ScheduleSubframe(40, g.ues, retxDl, retxUl);
                        NS_TEST_EXPECT_MSG_EQ(retxUl.size(), 1u, "3a: UL HARQ retx scheduled");
                        if (retxUl.size() == 1u)
                        {
                            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(retxUl[0].numNarrowbands),
                                                  1u,
                                                  "3a: UL HARQ retx stays 1 NB");
                            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(retxUl[0].numPrbs),
                                                  6u,
                                                  "3a: UL HARQ retx stays 6 PRBs");
                            NS_TEST_EXPECT_MSG_EQ(retxUl[0].tbsBytes, 117u, "3a: UL retx TBS 117 B");
                        }

                        g.ues[1].dlHarq->StartNewTransmission(dlGrants[0].harqProcessId,
                                                              dlGrants[0],
                                                              dummyBurst);
                        g.ues[1].dlHarq->ReceiveFeedback(dlGrants[0].harqProcessId, false);
                        std::vector<EmtcSchedulingGrant> unusedUlRetx;
                        g.scheduler->ScheduleSubframe(42, g.ues, retxDl, unusedUlRetx);
                        NS_TEST_EXPECT_MSG_EQ(retxDl.size(), 1u, "3a: DL HARQ retx scheduled");
                        if (retxDl.size() == 1u)
                        {
                            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(retxDl[0].numNarrowbands),
                                                  1u,
                                                  "3a: DL HARQ retx stays 1 NB");
                            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(retxDl[0].numPrbs),
                                                  6u,
                                                  "3a: DL HARQ retx stays 6 PRBs");
                            NS_TEST_EXPECT_MSG_EQ(retxDl[0].tbsBytes, 117u, "3a: DL retx TBS 117 B");
                        }
                    }
                }
            }
        }

        // Low-SINR CE Mode B (-10.0 dB -> MCS 0, R=8) DL & UL TBS must be 19 B (not 81 B),
        // while Cat-M2 CE Mode A in a 5 MHz (25-PRB) cell still allocates 4 NBs / 24 PRBs.
        {
            SchedulerTestGuard g(CreateObject<EmtcRrScheduler>(), 25);
            g.AddUe(1,
                    EmtcUeCategory::CAT_M2,
                    EmtcDuplexMode::FD_FDD,
                    EmtcCeMode::CE_MODE_B,
                    -10.0,
                    -10.0);
            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            g.ues[1].dlBufferBytes = 500;
            g.ues[1].ulBufferBytes = 0;
            g.scheduler->ScheduleSubframe(0, g.ues, dlGrants, ulGrants);
            g.ues[1].dlBufferBytes = 0;
            g.ues[1].ulBufferBytes = 500;
            std::vector<EmtcSchedulingGrant> unusedDl;
            g.scheduler->ScheduleSubframe(30, g.ues, unusedDl, ulGrants);

            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(), 1u, "3a[low-SINR]: DL grant issued");
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "3a[low-SINR]: UL grant issued");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dlGrants[0].numNarrowbands),
                                      1u,
                                      "3a[low-SINR]: DL 1 NB");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dlGrants[0].numPrbs),
                                      6u,
                                      "3a[low-SINR]: DL 6 PRBs");
                NS_TEST_EXPECT_MSG_EQ(dlGrants[0].tbsBytes,
                                      19u,
                                      "3a[low-SINR]: DL MCS 0 TBS 19 B (not 81 B)");
            }
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants[0].numNarrowbands),
                                      1u,
                                      "3a[low-SINR]: UL 1 NB");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants[0].numPrbs),
                                      6u,
                                      "3a[low-SINR]: UL 6 PRBs");
                NS_TEST_EXPECT_MSG_EQ(ulGrants[0].tbsBytes,
                                      19u,
                                      "3a[low-SINR]: UL MCS 0 TBS 19 B (not 81 B)");
            }
        }
        {
            SchedulerTestGuard g(CreateObject<EmtcRrScheduler>(), 25);
            g.AddUe(1,
                    EmtcUeCategory::CAT_M2,
                    EmtcDuplexMode::FD_FDD,
                    EmtcCeMode::CE_MODE_A,
                    15.0,
                    15.0);
            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;

            g.ues[1].dlBufferBytes = 5000;
            g.ues[1].ulBufferBytes = 0;
            g.scheduler->ScheduleSubframe(0, g.ues, dlGrants, ulGrants);
            g.ues[1].dlBufferBytes = 0;
            g.ues[1].ulBufferBytes = 5000;
            std::vector<EmtcSchedulingGrant> unusedDl;
            g.scheduler->ScheduleSubframe(20, g.ues, unusedDl, ulGrants);

            NS_TEST_EXPECT_MSG_EQ(dlGrants.size(), 1u, "3a[ModeA-reg]: DL grant issued");
            NS_TEST_EXPECT_MSG_EQ(ulGrants.size(), 1u, "3a[ModeA-reg]: UL grant issued");
            if (dlGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dlGrants[0].numNarrowbands),
                                      4u,
                                      "3a[ModeA-reg]: Cat-M2 CE Mode A DL still allocates 4 NBs");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dlGrants[0].numPrbs),
                                      24u,
                                      "3a[ModeA-reg]: Cat-M2 CE Mode A DL still allocates 24 PRBs");
            }
            if (ulGrants.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants[0].numNarrowbands),
                                      4u,
                                      "3a[ModeA-reg]: Cat-M2 CE Mode A UL still allocates 4 NBs");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ulGrants[0].numPrbs),
                                      24u,
                                      "3a[ModeA-reg]: Cat-M2 CE Mode A UL still allocates 24 PRBs");
            }
        }

        // 3b. 5 MHz (25-PRB, 4-NB) cell multiplexing: 4 Cat-M2 CE Mode B UEs must ALL schedule
        //     simultaneously across NBs 0..3 on DL and UL (zero 100% narrowband exhaustion).
        for (EmtcDirection dir : {EmtcDirection::DOWNLINK, EmtcDirection::UPLINK})
        {
            const char* dirLabel = (dir == EmtcDirection::DOWNLINK) ? "DL" : "UL";
            SchedulerTestGuard g(CreateObject<EmtcRrScheduler>(), 25);
            for (uint16_t rnti = 1; rnti <= 4; ++rnti)
            {
                g.AddUe(rnti,
                        EmtcUeCategory::CAT_M2,
                        EmtcDuplexMode::FD_FDD,
                        EmtcCeMode::CE_MODE_B,
                        -10.0,
                        -10.0,
                        1000.0,
                        1000.0,
                        false);
                if (dir == EmtcDirection::DOWNLINK)
                {
                    g.ues[rnti].dlBufferBytes = 1000;
                }
                else
                {
                    g.ues[rnti].ulBufferBytes = 1000;
                }
            }

            std::vector<EmtcSchedulingGrant> dlGrants;
            std::vector<EmtcSchedulingGrant> ulGrants;
            g.scheduler->ScheduleSubframe(0, g.ues, dlGrants, ulGrants);
            const auto& grants = (dir == EmtcDirection::DOWNLINK) ? dlGrants : ulGrants;

            NS_TEST_EXPECT_MSG_EQ(
                grants.size(),
                4u,
                "3b[" << dirLabel
                      << "]: All 4 Cat-M2 CE Mode B UEs must multiplex across 4 NBs in 5 MHz cell");
            std::set<uint8_t> usedNbs;
            for (const auto& grant : grants)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(grant.numNarrowbands),
                                      1u,
                                      "3b[" << dirLabel << "]: Multiplexed grant uses 1 NB");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(grant.numPrbs),
                                      6u,
                                      "3b[" << dirLabel << "]: Multiplexed grant uses 6 PRBs");
                usedNbs.insert(grant.startNarrowband);
            }
            NS_TEST_EXPECT_MSG_EQ(usedNbs.size(),
                                  4u,
                                  "3b[" << dirLabel << "]: 4 distinct narrowbands occupied");
        }

        // 3c. EmtcPfScheduler::RankUes metric accuracy in both low-SINR (MCS 0 inflation)
        //     and high-SINR (MCS 9 cap-stepdown deflation) regimes on DL and UL.
        for (EmtcDirection dir : {EmtcDirection::DOWNLINK, EmtcDirection::UPLINK})
        {
            const char* dirLabel = (dir == EmtcDirection::DOWNLINK) ? "DL" : "UL";
            auto setBuf = [dir](EmtcSchedulerUeInfo& ue, uint32_t bytes) {
                if (dir == EmtcDirection::DOWNLINK)
                {
                    ue.dlBufferBytes = bytes;
                    ue.ulBufferBytes = 0;
                }
                else
                {
                    ue.dlBufferBytes = 0;
                    ue.ulBufferBytes = bytes;
                }
            };

            // Low-SINR (-10 dB, MCS 0, R=8) in 50-PRB cell: both UEs have true 6-PRB TBS=19 B.
            // UE 1 (Cat-M1, avg=1000) metric = 19.0 > UE 2 (Cat-M2, avg=2000) metric = 9.5.
            // Buggy RankUes gives UE 2 24-PRB TBS=81 B -> metric = 40.5, falsely ranking UE 2 first.
            {
                SchedulerTestGuard g(CreateObject<EmtcPfScheduler>(), 50);
                g.AddUe(1,
                        EmtcUeCategory::CAT_M1,
                        EmtcDuplexMode::FD_FDD,
                        EmtcCeMode::CE_MODE_B,
                        -10.0,
                        -10.0,
                        1000.0,
                        1000.0,
                        false);
                g.AddUe(2,
                        EmtcUeCategory::CAT_M2,
                        EmtcDuplexMode::FD_FDD,
                        EmtcCeMode::CE_MODE_B,
                        -10.0,
                        -10.0,
                        2000.0,
                        2000.0,
                        false);
                setBuf(g.ues[1], 1000);
                setBuf(g.ues[2], 1000);

                std::vector<EmtcSchedulingGrant> dlGrants;
                std::vector<EmtcSchedulingGrant> ulGrants;
                g.scheduler->ScheduleSubframe(0, g.ues, dlGrants, ulGrants);
                const auto& grants = (dir == EmtcDirection::DOWNLINK) ? dlGrants : ulGrants;

                NS_TEST_EXPECT_MSG_EQ(grants.size(), 2u, "3c[low-SINR " << dirLabel << "]: Both UEs");
                if (!grants.empty())
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        grants[0].rnti,
                        1u,
                        "3c[low-SINR " << dirLabel
                                       << "]: PF must rank Cat-M1 (avg=1000) ahead of Cat-M2 CE Mode B (avg=2000)");
                }
            }

            // High-SINR (+2 dB, MCS 9, R=4) in 50-PRB cell: both UEs have true 6-PRB TBS=117 B.
            // UE 2 (Cat-M2, avg=950) metric = 246.3 > UE 1 (Cat-M1, avg=1000) metric = 234.0.
            // Buggy RankUes gives UE 2 24-PRB capped TBS=109 B -> metric = 229.5, falsely ranking UE 1 first.
            {
                SchedulerTestGuard g(CreateObject<EmtcPfScheduler>(), 50);
                g.AddUe(1,
                        EmtcUeCategory::CAT_M1,
                        EmtcDuplexMode::FD_FDD,
                        EmtcCeMode::CE_MODE_B,
                        2.0,
                        2.0,
                        1000.0,
                        1000.0,
                        false);
                g.AddUe(2,
                        EmtcUeCategory::CAT_M2,
                        EmtcDuplexMode::FD_FDD,
                        EmtcCeMode::CE_MODE_B,
                        2.0,
                        2.0,
                        950.0,
                        950.0,
                        false);
                setBuf(g.ues[1], 1000);
                setBuf(g.ues[2], 1000);

                std::vector<EmtcSchedulingGrant> dlGrants;
                std::vector<EmtcSchedulingGrant> ulGrants;
                g.scheduler->ScheduleSubframe(0, g.ues, dlGrants, ulGrants);
                const auto& grants = (dir == EmtcDirection::DOWNLINK) ? dlGrants : ulGrants;

                NS_TEST_EXPECT_MSG_EQ(grants.size(), 2u, "3c[high-SINR " << dirLabel << "]: Both UEs");
                if (!grants.empty())
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        grants[0].rnti,
                        2u,
                        "3c[high-SINR " << dirLabel
                                        << "]: PF must rank Cat-M2 CE Mode B (avg=950) ahead of Cat-M1 (avg=1000)");
                }
            }

            // 5 MHz (25-PRB) cell with NBs 1..3 reserved (only NB 0 free): Cat-M2 CE Mode B
            // (avg=950) must win the single free narrowband.
            {
                SchedulerTestGuard g(CreateObject<EmtcPfScheduler>(), 25);
                g.AddUe(1,
                        EmtcUeCategory::CAT_M1,
                        EmtcDuplexMode::FD_FDD,
                        EmtcCeMode::CE_MODE_B,
                        2.0,
                        2.0,
                        1000.0,
                        1000.0,
                        false);
                g.AddUe(2,
                        EmtcUeCategory::CAT_M2,
                        EmtcDuplexMode::FD_FDD,
                        EmtcCeMode::CE_MODE_B,
                        2.0,
                        2.0,
                        950.0,
                        950.0,
                        false);
                setBuf(g.ues[1], 1000);
                setBuf(g.ues[2], 1000);

                g.scheduler->ReserveNarrowbands(dir, 1, 3, 0, 20);

                std::vector<EmtcSchedulingGrant> dlGrants;
                std::vector<EmtcSchedulingGrant> ulGrants;
                g.scheduler->ScheduleSubframe(0, g.ues, dlGrants, ulGrants);
                const auto& grants = (dir == EmtcDirection::DOWNLINK) ? dlGrants : ulGrants;

                NS_TEST_EXPECT_MSG_EQ(grants.size(),
                                      1u,
                                      "3c[1-NB-left " << dirLabel << "]: Exactly 1 UE fits");
                if (!grants.empty())
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        grants[0].rnti,
                        2u,
                        "3c[1-NB-left " << dirLabel
                                        << "]: Cat-M2 CE Mode B (higher PF metric) wins single free NB");
                }
            }

            // CE Mode A PF regression in 50-PRB cell: Cat-M2 (wideband 4-NB rate ~4x Cat-M1)
            // with avg=2000 still outranks Cat-M1 with avg=1000.
            {
                SchedulerTestGuard g(CreateObject<EmtcPfScheduler>(), 50);
                g.AddUe(1,
                        EmtcUeCategory::CAT_M1,
                        EmtcDuplexMode::FD_FDD,
                        EmtcCeMode::CE_MODE_A,
                        15.0,
                        15.0,
                        1000.0,
                        1000.0,
                        false);
                g.AddUe(2,
                        EmtcUeCategory::CAT_M2,
                        EmtcDuplexMode::FD_FDD,
                        EmtcCeMode::CE_MODE_A,
                        15.0,
                        15.0,
                        2000.0,
                        2000.0,
                        false);
                setBuf(g.ues[1], 5000);
                setBuf(g.ues[2], 5000);

                std::vector<EmtcSchedulingGrant> dlGrants;
                std::vector<EmtcSchedulingGrant> ulGrants;
                g.scheduler->ScheduleSubframe(0, g.ues, dlGrants, ulGrants);
                const auto& grants = (dir == EmtcDirection::DOWNLINK) ? dlGrants : ulGrants;

                NS_TEST_EXPECT_MSG_EQ(grants.size(), 2u, "3c[ModeA-reg " << dirLabel << "]: Both UEs");
                if (!grants.empty())
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        grants[0].rnti,
                        2u,
                        "3c[ModeA-reg " << dirLabel
                                        << "]: Cat-M2 CE Mode A wideband outranks Cat-M1");
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(grants[0].numNarrowbands),
                                          4u,
                                          "3c[ModeA-reg " << dirLabel
                                                          << "]: Cat-M2 CE Mode A allocates 4 NBs");
                }
            }
        }
    }

    /**
     * @brief Sub-test 4: Verify EmtcUePhy::SendUlData defense-in-depth clamps malformed wideband
     *        (4 NB / 24 PRB) CE Mode B grants on a Cat-M2 UE to 1 NB / 6 PRBs, preserving full
     *        23 dBm / 6-PRB PSD (+6.02 dB higher UL SNR than 24-PRB spread), while allowing
     *        4-NB / 24-PRB UL transmission in CE Mode A.
     */
    void VerifyUePhySendUlDataClampsModeBToSingleNbAndPreservesSnr()
    {
        struct CapturedUlPusch
        {
            uint64_t logicalSubframe{0};      ///< Grant start subframe
            uint16_t repetitionIndex{0};      ///< Repetition index
            EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A}; ///< Signal CE mode
            std::vector<uint16_t> activePrbs; ///< Emitted PRB indices
            double rxPsdPerActivePrb{0.0};    ///< Received PSD on first active PRB at probe (W/Hz)
            double rawSinrDb{0.0};            ///< Observed raw UL SNR at eNB probe (dB)
        };

        struct UlPhyClampRig
        {
            Ptr<Node> enbNode;                    ///< eNB node
            Ptr<Node> ueNode;                     ///< UE node
            Ptr<MultiModelSpectrumChannel> dlCh;  ///< DL channel
            Ptr<MultiModelSpectrumChannel> ulCh;  ///< UL channel
            Ptr<MatrixPropagationLossModel> ulLoss; ///< Deterministic UL pathloss
            Ptr<EmtcSpectrumPhy> ulProbeSpec;     ///< Passive UL probe at eNB
            Ptr<EmtcSpectrumPhy> ueDlSpec;        ///< UE DL SpectrumPhy
            Ptr<EmtcSpectrumPhy> ueUlSpec;        ///< UE UL SpectrumPhy
            Ptr<EmtcUePhy> uePhy;                 ///< Cat-M2 UE PHY under test

            UlPhyClampRig(double ulLossDb, std::vector<CapturedUlPusch>* capturedOut)
            {
                enbNode = CreateObject<Node>();
                ueNode = CreateObject<Node>();

                MobilityHelper mob;
                Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                pos->Add(Vector(0.0, 0.0, 25.0));
                pos->Add(Vector(500.0, 0.0, 1.5));
                mob.SetPositionAllocator(pos);
                mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                mob.Install(enbNode);
                mob.Install(ueNode);

                Ptr<MobilityModel> enbMob = enbNode->GetObject<MobilityModel>();
                Ptr<MobilityModel> ueMob = ueNode->GetObject<MobilityModel>();

                dlCh = CreateObject<MultiModelSpectrumChannel>();
                ulCh = CreateObject<MultiModelSpectrumChannel>();
                ulLoss = CreateObject<MatrixPropagationLossModel>();
                ulLoss->SetDefaultLoss(ulLossDb);
                ulLoss->SetLoss(enbMob, ueMob, ulLossDb, true);
                ulCh->AddPropagationLossModel(ulLoss);

                auto makeSpec = [](Ptr<MobilityModel> m, Ptr<MultiModelSpectrumChannel> ch) {
                    auto spec = CreateObject<EmtcSpectrumPhy>();
                    auto ant = CreateObject<IsotropicAntennaModel>();
                    ant->SetAttribute("Gain", DoubleValue(0.0));
                    spec->SetMobility(m);
                    spec->SetChannel(ch);
                    spec->SetAntenna(ant);
                    return spec;
                };

                ulProbeSpec = makeSpec(enbMob, ulCh);
                ulProbeSpec->ConfigureSpectrum(kUlFreqHz, kFiveMhzPrbs, kEnbNoiseFigureDb);
                ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
                    +[](std::vector<CapturedUlPusch>* out,
                        Ptr<const EmtcSpectrumSignalParameters> params,
                        double rawSinrLinear,
                        double /*rxPowerDbm*/) {
                        if (!out || !params || params->signalType != EmtcSignalType::UL_PUSCH)
                        {
                            return;
                        }
                        double psdVal = 0.0;
                        if (params->psd && !params->activePrbs.empty() &&
                            params->activePrbs[0] < params->psd->GetValuesN())
                        {
                            psdVal = (*params->psd)[params->activePrbs[0]];
                        }
                        out->push_back(CapturedUlPusch{params->logicalSubframe,
                                                       params->repetitionIndex,
                                                       params->ceMode,
                                                       params->activePrbs,
                                                       psdVal,
                                                       EmtcCommon::LinearToDb(rawSinrLinear)});
                    },
                    capturedOut));

                ueDlSpec = makeSpec(ueMob, dlCh);
                ueUlSpec = makeSpec(ueMob, ulCh);

                uePhy = CreateObject<EmtcUePhy>();
                uePhy->SetSpectrumPhys(ueDlSpec, ueUlSpec);
                uePhy->SetCellId(kCellId);
                uePhy->SetImsi(1);
                uePhy->SetRnti(kRnti);
                uePhy->SetUeCategory(EmtcUeCategory::CAT_M2);
                uePhy->SetDuplexMode(EmtcDuplexMode::FD_FDD);
                uePhy->SetTxPowerDbm(kUeTxPowerDbm);
                uePhy->SetNoiseFigureDb(kUeNoiseFigureDb);
                uePhy->ConfigureCarrier(kDlFreqHz, kUlFreqHz, kFiveMhzPrbs);
                uePhy->SetServingEnbMobility(enbMob);
                uePhy->GetErrorModel()->AssignStreams(9100);

                ulCh->AddRx(ulProbeSpec);
                dlCh->AddRx(ueDlSpec);
                uePhy->Initialize();
            }

            ~UlPhyClampRig()
            {
                if (ulProbeSpec)
                {
                    ulProbeSpec->SetRxEndCallback(
                        MakeNullCallback<void,
                                         Ptr<const EmtcSpectrumSignalParameters>,
                                         double,
                                         double>());
                }
                if (uePhy)
                {
                    uePhy->Dispose();
                    uePhy = nullptr;
                }
                if (ulProbeSpec)
                {
                    ulProbeSpec->Dispose();
                    ulProbeSpec = nullptr;
                }
                if (ueDlSpec)
                {
                    ueDlSpec->Dispose();
                    ueDlSpec = nullptr;
                }
                if (ueUlSpec)
                {
                    ueUlSpec->Dispose();
                    ueUlSpec = nullptr;
                }
                if (dlCh)
                {
                    dlCh->Dispose();
                    dlCh = nullptr;
                }
                if (ulCh)
                {
                    ulCh->Dispose();
                    ulCh = nullptr;
                }
                ulLoss = nullptr;
                enbNode = nullptr;
                ueNode = nullptr;
                Simulator::Destroy();
            }

            UlPhyClampRig(const UlPhyClampRig&) = delete;
            UlPhyClampRig& operator=(const UlPhyClampRig&) = delete;
        };

        constexpr double kTarget6PrbSnrDb = -8.0;
        const double ulLossDb = ComputeUlLossDbForRawSinr(kTarget6PrbSnrDb, 6);
        std::vector<CapturedUlPusch> captured;

        {
            UlPhyClampRig rig(ulLossDb, &captured);

            // Grant A (t=10 ms): Malformed wideband 4-NB / 24-PRB CE Mode B grant on NB 2.
            // EmtcUePhy::SendUlData must clamp to 1 NB / 6 PRBs on NB 2 (PRBs 13..18).
            Simulator::Schedule(MilliSeconds(10), [phy = rig.uePhy]() {
                EmtcSchedulingGrant g;
                g.rnti = kRnti;
                g.direction = EmtcDirection::UPLINK;
                g.ceMode = EmtcCeMode::CE_MODE_B;
                g.ueCategory = EmtcUeCategory::CAT_M2;
                g.harqProcessId = 0;
                g.ndi = true;
                g.mcs = 0;
                g.tbsBytes = 19;
                g.startNarrowband = 2;
                g.numNarrowbands = 4;
                g.numPrbs = 24;
                g.dataRepetitions = 4;
                g.freqHoppingEnabled = false;
                g.dataStartAbsSf = 10;
                g.dataEndAbsSf = 13;
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(19));
                phy->SendUlData(g, burst);
            });

            // Grant B (t=20 ms): Partial 3-PRB CE Mode B grant on NB 1 (PRBs 6..8).
            Simulator::Schedule(MilliSeconds(20), [phy = rig.uePhy]() {
                EmtcSchedulingGrant g;
                g.rnti = kRnti;
                g.direction = EmtcDirection::UPLINK;
                g.ceMode = EmtcCeMode::CE_MODE_B;
                g.ueCategory = EmtcUeCategory::CAT_M2;
                g.harqProcessId = 1;
                g.ndi = true;
                g.mcs = 0;
                g.tbsBytes = 7;
                g.startNarrowband = 1;
                g.numNarrowbands = 1;
                g.numPrbs = 3;
                g.dataRepetitions = 1;
                g.freqHoppingEnabled = false;
                g.dataStartAbsSf = 20;
                g.dataEndAbsSf = 20;
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(7));
                phy->SendUlData(g, burst);
            });

            // Grant C (t=30 ms): Valid wideband 4-NB / 24-PRB CE Mode A control grant.
            Simulator::Schedule(MilliSeconds(30), [phy = rig.uePhy]() {
                EmtcSchedulingGrant g;
                g.rnti = kRnti;
                g.direction = EmtcDirection::UPLINK;
                g.ceMode = EmtcCeMode::CE_MODE_A;
                g.ueCategory = EmtcUeCategory::CAT_M2;
                g.harqProcessId = 0;
                g.ndi = true;
                g.mcs = 0;
                g.tbsBytes = 81;
                g.startNarrowband = 0;
                g.numNarrowbands = 4;
                g.numPrbs = 24;
                g.dataRepetitions = 1;
                g.freqHoppingEnabled = false;
                g.dataStartAbsSf = 30;
                g.dataEndAbsSf = 30;
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(81));
                phy->SendUlData(g, burst);
            });

            Simulator::Stop(MilliSeconds(40));
            Simulator::Run();
        }

        const std::vector<uint16_t> expectedNb2Prbs = EmtcCommon::GetAllocatedPrbs(2, 1, 6, 25);
        const std::vector<uint16_t> expectedNb1Partial = EmtcCommon::GetAllocatedPrbs(1, 1, 3, 25);
        const double pathlossLinear = EmtcCommon::DbToLinear(ulLossDb);
        const double expected6PrbRxPsdWPerHz =
            EmtcCommon::DbmToWatts(kUeTxPowerDbm) / (6.0 * EMTC_PRB_BANDWIDTH_HZ * pathlossLinear);
        const double expected24PrbRxPsdWPerHz =
            EmtcCommon::DbmToWatts(kUeTxPowerDbm) / (24.0 * EMTC_PRB_BANDWIDTH_HZ * pathlossLinear);
        const double expected24PrbSnrDb = kTarget6PrbSnrDb - 10.0 * std::log10(4.0);

        std::vector<CapturedUlPusch> modeBWide;
        std::vector<CapturedUlPusch> modeBPartial;
        std::vector<CapturedUlPusch> modeAWide;
        for (const auto& tx : captured)
        {
            if (tx.logicalSubframe == 10)
            {
                modeBWide.push_back(tx);
            }
            else if (tx.logicalSubframe == 20)
            {
                modeBPartial.push_back(tx);
            }
            else if (tx.logicalSubframe == 30)
            {
                modeAWide.push_back(tx);
            }
        }

        NS_TEST_EXPECT_MSG_EQ(modeBWide.size(), 4u, "4: All 4 CE Mode B PUSCH reps captured");
        for (std::size_t r = 0; r < modeBWide.size(); ++r)
        {
            NS_TEST_EXPECT_MSG_EQ(
                modeBWide[r].activePrbs.size(),
                6u,
                "4[rep=" << r << "]: EmtcUePhy::SendUlData must clamp CE Mode B Cat-M2 to 6 PRBs");
            NS_TEST_EXPECT_MSG_EQ(modeBWide[r].activePrbs == expectedNb2Prbs,
                                  true,
                                  "4[rep=" << r << "]: Clamped CE Mode B UL must stay on NB 2");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                modeBWide[r].rxPsdPerActivePrb,
                expected6PrbRxPsdWPerHz,
                expected6PrbRxPsdWPerHz * 1e-6,
                "4[rep=" << r << "]: CE Mode B UL must concentrate 23 dBm into 6 PRBs");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                modeBWide[r].rawSinrDb,
                kTarget6PrbSnrDb,
                0.05,
                "4[rep=" << r << "]: Clamped CE Mode B UL SNR must remain -8.0 dB (no -6.02 dB drop)");
        }

        NS_TEST_EXPECT_MSG_EQ(modeBPartial.size(), 1u, "4: Partial 3-PRB CE Mode B captured");
        if (!modeBPartial.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(modeBPartial[0].activePrbs == expectedNb1Partial,
                                  true,
                                  "4: Partial 3-PRB CE Mode B allocation preserved on NB 1");
        }

        NS_TEST_EXPECT_MSG_EQ(modeAWide.size(), 1u, "4: CE Mode A wideband control captured");
        if (!modeAWide.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(modeAWide[0].activePrbs.size(),
                                  24u,
                                  "4[ModeA-reg]: Cat-M2 CE Mode A retains 24-PRB UL transmission");
            NS_TEST_EXPECT_MSG_EQ_TOL(modeAWide[0].rxPsdPerActivePrb,
                                      expected24PrbRxPsdWPerHz,
                                      expected24PrbRxPsdWPerHz * 1e-6,
                                      "4[ModeA-reg]: Cat-M2 CE Mode A spreads 23 dBm across 24 PRBs");
            NS_TEST_EXPECT_MSG_EQ_TOL(modeAWide[0].rawSinrDb,
                                      expected24PrbSnrDb,
                                      0.05,
                                      "4[ModeA-reg]: 24-PRB CE Mode A SNR is 6.02 dB below 6-PRB Mode B");
        }
    }

    /**
     * @brief Sub-test 5: End-to-end 5 MHz (25-PRB) Cat-M2 CE Mode B tests verifying:
     *        (5a) RACH escalation from CE1 to CE2 (CE Mode B) preserves 1 NB / 6 PRBs,
     *             prevents the -6.02 dB UL SNR collapse and 16x UL capacity waste (8 reps * 1 NB
     *             vs 32 reps * 4 NBs), and yields 936-bit (117 B) DL TBS at MCS 9;
     *        (5b) Direct RSRP-selected CE3 (CE Mode B) RACH uses 1 NB / 6 PRBs on DL & UL;
     *        (5c) End-to-end DL MCS 9 BLER evaluates at +4.5 dB threshold (failing at +0.52 dB
     *             combined SINR instead of falsely decoding via the buggy -5.5 dB shift, and
     *             succeeding at +7.02 dB combined SINR).
     */
    void VerifyEndToEndCatM2ModeBRachAndBler()
    {
        struct CapturedPdsch
        {
            uint64_t logicalSubframe{0};      ///< PDSCH start subframe
            uint16_t rnti{0};                 ///< Target RNTI
            uint8_t mcs{0};                   ///< MCS index
            uint16_t tbsBytes{0};             ///< TBS (bytes)
            std::size_t numActivePrbs{0};     ///< Emitted PRB count
            EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A}; ///< CE mode
            EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1}; ///< UE category tag
        };

        struct CapturedPusch
        {
            uint64_t logicalSubframe{0};      ///< PUSCH start subframe
            uint16_t rnti{0};                 ///< UE RNTI
            uint8_t mcs{0};                   ///< MCS index
            uint16_t tbsBytes{0};             ///< TBS (bytes)
            uint16_t totalRepetitions{0};     ///< Repetition bundle size
            std::size_t numActivePrbs{0};     ///< Emitted PRB count
            double rawSinrDb{0.0};            ///< Observed raw UL SNR at eNB (dB)
            EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A}; ///< CE mode
            EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1}; ///< UE category tag
        };

        struct CapturedSchedGrant
        {
            uint64_t absSf{0};    ///< Scheduling subframe
            uint16_t rnti{0};     ///< Target UE RNTI
            bool isUl{false};     ///< True for UL grant
            uint8_t mcs{0};       ///< MCS index
            uint16_t tbsBytes{0}; ///< TBS (bytes)
            uint16_t reps{0};     ///< Data repetitions
        };

        struct CapturedDlPhyRx
        {
            uint8_t mcs{0};            ///< MCS index
            uint16_t reps{0};          ///< Data repetitions
            double combinedSinrDb{0.0}; ///< Combined SINR (dB)
            double bler{0.0};          ///< Evaluated BLER
            bool decodedOk{false};     ///< Decode outcome
        };

        struct E2eCellRig
        {
            NodeContainer enbNodes;                             ///< Single eNB node
            NodeContainer ueNodes;                              ///< Single UE node
            Ptr<MultiModelSpectrumChannel> dlCh;                ///< DL channel
            Ptr<MultiModelSpectrumChannel> ulCh;                ///< UL channel
            Ptr<MatrixPropagationLossModel> dlLoss;             ///< Controllable DL loss
            Ptr<MatrixPropagationLossModel> ulLoss;             ///< Controllable UL loss
            Ptr<EmtcSpectrumPhy> dlProbeSpec;                   ///< Passive DL probe at UE
            Ptr<EmtcSpectrumPhy> ulProbeSpec;                   ///< Passive UL probe at eNB
            Ptr<EmtcHelper> helper;                             ///< eMTC helper
            NetDeviceContainer enbDevs;                         ///< eNB net device
            NetDeviceContainer ueDevs;                          ///< UE net device
            Ptr<EmtcEnbNetDevice> enbDev;                       ///< Typed eNB device
            Ptr<EmtcUeNetDevice> ueDev;                         ///< Typed UE device
            Ptr<MobilityModel> enbMob;                          ///< eNB mobility
            Ptr<MobilityModel> ueMob;                           ///< UE mobility
            Callback<void, uint64_t, uint16_t, bool, uint8_t, uint16_t, uint16_t, uint8_t>
                schedCb;                                        ///< eNB Scheduling callback
            Callback<void, uint16_t, uint16_t, uint8_t, uint16_t, double, double, bool>
                dlPhyRxCb;                                      ///< UE DlPhyRx callback

            E2eCellRig(double initialDlLossDb,
                       double initialUlLossDb,
                       EmtcDuplexMode duplex,
                       uint8_t maxHarqRetx,
                       int64_t seed)
            {
                enbNodes.Create(1);
                ueNodes.Create(1);

                MobilityHelper mob;
                Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                pos->Add(Vector(0.0, 0.0, 25.0));
                pos->Add(Vector(500.0, 0.0, 1.5));
                mob.SetPositionAllocator(pos);
                mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                mob.Install(enbNodes);
                mob.Install(ueNodes);

                enbMob = enbNodes.Get(0)->GetObject<MobilityModel>();
                ueMob = ueNodes.Get(0)->GetObject<MobilityModel>();

                dlCh = CreateObject<MultiModelSpectrumChannel>();
                ulCh = CreateObject<MultiModelSpectrumChannel>();
                dlLoss = CreateObject<MatrixPropagationLossModel>();
                ulLoss = CreateObject<MatrixPropagationLossModel>();
                dlLoss->SetDefaultLoss(initialDlLossDb);
                ulLoss->SetDefaultLoss(initialUlLossDb);
                dlLoss->SetLoss(enbMob, ueMob, initialDlLossDb, true);
                ulLoss->SetLoss(enbMob, ueMob, initialUlLossDb, true);
                dlCh->AddPropagationLossModel(dlLoss);
                ulCh->AddPropagationLossModel(ulLoss);

                helper = CreateObject<EmtcHelper>();
                helper->SetCarrierConfiguration(kDlFreqHz, kUlFreqHz, kFiveMhzPrbs);
                helper->SetSchedulerType("ns3::EmtcRrScheduler");
                helper->SetChannels(dlCh, ulCh);
                helper->SetEnbAntennaGainDbi(0.0);
                helper->SetUeAntennaGainDbi(0.0);
                helper->SetEnbRadioParameters(kEnbTxPowerDbm, kEnbNoiseFigureDb);
                helper->SetUeRadioParameters(kUeTxPowerDbm, kUeNoiseFigureDb);
                helper->SetUeCapabilities(EmtcUeCategory::CAT_M2, duplex);
                helper->SetHarqConfiguration(8, maxHarqRetx, true);

                enbDevs = helper->InstallEnbDevice(enbNodes);
                ueDevs = helper->InstallUeDevice(ueNodes);
                helper->AssignStreams(enbDevs, seed);
                helper->AssignStreams(ueDevs, seed + 50);

                enbDev = DynamicCast<EmtcEnbNetDevice>(enbDevs.Get(0));
                ueDev = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                ueDev->GetRrc()->GetPowerSavingModel()->SetInactivityTimer(Seconds(10.0));

                auto makeProbe = [](Ptr<MobilityModel> m,
                                    Ptr<MultiModelSpectrumChannel> ch,
                                    double freqHz,
                                    double nfDb) {
                    auto spec = CreateObject<EmtcSpectrumPhy>();
                    auto ant = CreateObject<IsotropicAntennaModel>();
                    ant->SetAttribute("Gain", DoubleValue(0.0));
                    spec->SetMobility(m);
                    spec->SetChannel(ch);
                    spec->SetAntenna(ant);
                    spec->ConfigureSpectrum(freqHz, kFiveMhzPrbs, nfDb);
                    ch->AddRx(spec);
                    return spec;
                };
                dlProbeSpec = makeProbe(ueMob, dlCh, kDlFreqHz, kUeNoiseFigureDb);
                ulProbeSpec = makeProbe(enbMob, ulCh, kUlFreqHz, kEnbNoiseFigureDb);
            }

            void SetDlLossDb(double newLossDb)
            {
                dlLoss->SetDefaultLoss(newLossDb);
                dlLoss->SetLoss(enbMob, ueMob, newLossDb, true);
            }

            void SetUlLossDb(double newLossDb)
            {
                ulLoss->SetDefaultLoss(newLossDb);
                ulLoss->SetLoss(enbMob, ueMob, newLossDb, true);
            }

            ~E2eCellRig()
            {
                if (dlProbeSpec)
                {
                    dlProbeSpec->SetRxEndCallback(
                        MakeNullCallback<void,
                                         Ptr<const EmtcSpectrumSignalParameters>,
                                         double,
                                         double>());
                }
                if (ulProbeSpec)
                {
                    ulProbeSpec->SetRxEndCallback(
                        MakeNullCallback<void,
                                         Ptr<const EmtcSpectrumSignalParameters>,
                                         double,
                                         double>());
                }
                if (enbDev && enbDev->GetMac() && !schedCb.IsNull())
                {
                    enbDev->GetMac()->TraceDisconnectWithoutContext("Scheduling", schedCb);
                }
                if (ueDev && ueDev->GetPhy() && !dlPhyRxCb.IsNull())
                {
                    ueDev->GetPhy()->TraceDisconnectWithoutContext("DlPhyRx", dlPhyRxCb);
                }
                if (ueDev && ueDev->GetRrc())
                {
                    ueDev->GetRrc()->SetDlPacketRxCallback(MakeNullCallback<void, Ptr<Packet>>());
                }
                if (enbDev && enbDev->GetRrc())
                {
                    enbDev->GetRrc()->SetUlPacketRxCallback(
                        MakeNullCallback<void, Ptr<Packet>, uint16_t>());
                }
                if (dlProbeSpec)
                {
                    dlProbeSpec->Dispose();
                    dlProbeSpec = nullptr;
                }
                if (ulProbeSpec)
                {
                    ulProbeSpec->Dispose();
                    ulProbeSpec = nullptr;
                }
                if (ueDev)
                {
                    ueDev->Dispose();
                    ueDev = nullptr;
                }
                if (enbDev)
                {
                    enbDev->Dispose();
                    enbDev = nullptr;
                }
                if (helper)
                {
                    helper->Dispose();
                    helper = nullptr;
                }
                if (dlCh)
                {
                    dlCh->Dispose();
                    dlCh = nullptr;
                }
                if (ulCh)
                {
                    ulCh->Dispose();
                    ulCh = nullptr;
                }
                dlLoss = nullptr;
                ulLoss = nullptr;
                enbMob = nullptr;
                ueMob = nullptr;
                Simulator::Destroy();
            }

            E2eCellRig(const E2eCellRig&) = delete;
            E2eCellRig& operator=(const E2eCellRig&) = delete;
        };

        // 5a. End-to-end Cat-M2 RACH escalation CE1 (Mode A) -> CE2 (Mode B) in 5 MHz cell.
        {
            constexpr double kRawDlSinrDb = 8.0;       // RSRP ~ -117.24 dBm -> starts at CE1
            constexpr double kRawUl6PrbSinrDb = -10.0; // 6-PRB UL SNR = -10.0 dB (24-PRB = -16.02 dB)
            const double dlLossDb = ComputeDlLossDbForRawSinr(kRawDlSinrDb, 25);
            const double deepBlockUlLossDb = 175.0;
            const double activeUlLossDb = ComputeUlLossDbForRawSinr(kRawUl6PrbSinrDb, 6);

            std::vector<EmtcCeLevel> prachCeLevels;
            std::vector<CapturedPdsch> pdschSignals;
            std::vector<CapturedPusch> puschSignals;
            std::vector<CapturedSchedGrant> schedGrants;
            uint32_t dlRxCount = 0;
            uint32_t ulRxCount = 0;
            EmtcRrcState finalState = EmtcRrcState::RRC_IDLE;
            EmtcCeLevel finalCeLevel = EmtcCeLevel::CE_LEVEL_0;
            EmtcCeMode finalCeMode = EmtcCeMode::CE_MODE_A;
            uint16_t assignedRnti = 0;

            {
                E2eCellRig rig(dlLossDb, deepBlockUlLossDb, EmtcDuplexMode::HD_FDD, 3, 9200);
                auto rachCfgs = EmtcCommon::GetDefaultRachCeConfigs(false);
                rachCfgs[1].maxPreambleAttempts = 2; // Deterministic escalation CE1 -> CE2
                rig.enbDev->GetMac()->SetRachCeConfigs(rachCfgs);
                rig.ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(60)));

                uint32_t ce1PreambleCompletions = 0;
                rig.ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
                    +[](std::vector<EmtcCeLevel>* ceOut,
                        std::vector<CapturedPusch>* puschOut,
                        uint32_t* ce1Done,
                        E2eCellRig* cellRig,
                        double targetUlLossDb,
                        Ptr<const EmtcSpectrumSignalParameters> params,
                        double rawSinrLinear,
                        double /*rxPowerDbm*/) {
                        if (!params)
                        {
                            return;
                        }
                        if (params->signalType == EmtcSignalType::UL_PRACH &&
                            params->repetitionIndex + 1 == params->totalRepetitions)
                        {
                            for (const auto& m : params->ctrlMsgList)
                            {
                                auto prach = DynamicCast<EmtcRachPreambleMessage>(m);
                                if (prach)
                                {
                                    ceOut->push_back(prach->ceLevel);
                                    if (prach->ceLevel == EmtcCeLevel::CE_LEVEL_1)
                                    {
                                        ++(*ce1Done);
                                        if (*ce1Done == 2)
                                        {
                                            cellRig->SetUlLossDb(targetUlLossDb);
                                        }
                                    }
                                }
                            }
                        }
                        else if (params->signalType == EmtcSignalType::UL_PUSCH)
                        {
                            // Skip RACH Msg3 (carries RRC_CONN_REQUEST); capture connected UL data.
                            bool isMsg3 = false;
                            for (const auto& m : params->ctrlMsgList)
                            {
                                if (m && m->GetMessageType() ==
                                             EmtcControlMessage::MessageType::RRC_CONN_REQUEST)
                                {
                                    isMsg3 = true;
                                    break;
                                }
                            }
                            if (!isMsg3 && params->logicalSubframe >= 400)
                            {
                                puschOut->push_back(
                                    CapturedPusch{params->logicalSubframe,
                                                  params->rnti,
                                                  params->mcs,
                                                  params->tbsBytes,
                                                  params->totalRepetitions,
                                                  params->activePrbs.size(),
                                                  EmtcCommon::LinearToDb(rawSinrLinear),
                                                  params->ceMode,
                                                  params->ueCategory});
                            }
                        }
                    },
                    &prachCeLevels,
                    &puschSignals,
                    &ce1PreambleCompletions,
                    &rig,
                    activeUlLossDb));

                rig.dlProbeSpec->SetRxEndCallback(MakeBoundCallback(
                    +[](std::vector<CapturedPdsch>* pdschOut,
                        Ptr<const EmtcSpectrumSignalParameters> params,
                        double /*rawSinrLinear*/,
                        double /*rxPowerDbm*/) {
                        if (params && params->signalType == EmtcSignalType::DL_PDSCH &&
                            !params->isRar && params->logicalSubframe >= 400 &&
                            params->repetitionIndex == 0)
                        {
                            pdschOut->push_back(CapturedPdsch{params->logicalSubframe,
                                                              params->rnti,
                                                              params->mcs,
                                                              params->tbsBytes,
                                                              params->activePrbs.size(),
                                                              params->ceMode,
                                                              params->ueCategory});
                        }
                    },
                    &pdschSignals));

                rig.schedCb = MakeBoundCallback(
                    +[](std::vector<CapturedSchedGrant>* out,
                        uint64_t absSf,
                        uint16_t rnti,
                        bool isUl,
                        uint8_t mcs,
                        uint16_t tbsBytes,
                        uint16_t reps,
                        uint8_t /*harqId*/) {
                        out->push_back(CapturedSchedGrant{absSf, rnti, isUl, mcs, tbsBytes, reps});
                    },
                    &schedGrants);
                rig.enbDev->GetMac()->TraceConnectWithoutContext("Scheduling", rig.schedCb);

                rig.ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &dlRxCount));
                rig.enbDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/, uint16_t /*rxRnti*/) { ++(*cnt); },
                    &ulRxCount));

                // Automatic RSRP-based RACH at t=20 ms (selects CE1, escalates to CE2 / Mode B).
                rig.helper->AttachViaRach(rig.ueDevs,
                                          rig.enbDev,
                                          MilliSeconds(20),
                                          Seconds(0.0));

                // Send 2 DL packets (64 B) after CE2 connection establishes.
                for (uint32_t d = 0; d < 2; ++d)
                {
                    Simulator::Schedule(MilliSeconds(450 + d * 100),
                                        [enbDev = rig.enbDev, ueDev = rig.ueDev]() {
                                            uint16_t rnti = ueDev->GetRrc()->GetRnti();
                                            if (rnti != 0)
                                            {
                                                enbDev->GetRrc()->SendDlDataToRnti(
                                                    rnti,
                                                    Create<Packet>(64));
                                            }
                                        });
                }

                // Send 8 UL packets (8 B each, fits in 19 B MCS 0 TB) spaced 90 ms for UL LA.
                for (uint32_t u = 0; u < 8; ++u)
                {
                    Simulator::Schedule(MilliSeconds(650 + u * 90), [ueDev = rig.ueDev]() {
                        ueDev->GetRrc()->SendUlData(Create<Packet>(8));
                    });
                }

                Simulator::Stop(MilliSeconds(1700));
                Simulator::Run();

                finalState = rig.ueDev->GetRrc()->GetState();
                finalCeLevel = rig.ueDev->GetMac()->GetCurrentCeLevel();
                finalCeMode = rig.ueDev->GetMac()->GetCurrentCeMode();
                assignedRnti = rig.ueDev->GetRrc()->GetRnti();
            }

            // Verify genuine RACH escalation CE1 -> CE2 (CE Mode B).
            uint32_t ce1Preambles = 0;
            uint32_t ce2Preambles = 0;
            for (EmtcCeLevel lvl : prachCeLevels)
            {
                if (lvl == EmtcCeLevel::CE_LEVEL_1)
                {
                    ++ce1Preambles;
                }
                else if (lvl == EmtcCeLevel::CE_LEVEL_2)
                {
                    ++ce2Preambles;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(ce1Preambles, 2u, "5a: UE attempted 2 CE1 preambles before escalating");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(ce2Preambles, 1u, "5a: UE escalated to CE2 preamble");
            NS_TEST_EXPECT_MSG_EQ(finalState,
                                  EmtcRrcState::RRC_CONNECTED,
                                  "5a: Cat-M2 UE connected after CE1->CE2 RACH escalation");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(finalCeLevel),
                                  static_cast<uint32_t>(EmtcCeLevel::CE_LEVEL_2),
                                  "5a: UE operating at CE2");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(finalCeMode),
                                  static_cast<uint32_t>(EmtcCeMode::CE_MODE_B),
                                  "5a: UE operating in CE Mode B");

            // Verify post-RACH DL PDSCH (at +8 dB DL -> MCS 9, 1 NB / 6 PRBs, 117 B TBS).
            NS_TEST_EXPECT_MSG_GT_OR_EQ(pdschSignals.size(),
                                        2u,
                                        "5a: Captured >= 2 post-RACH Cat-M2 CE Mode B DL PDSCHs");
            for (const auto& sig : pdschSignals)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    sig.numActivePrbs,
                    6u,
                    "5a: Post-escalation Cat-M2 CE Mode B DL PDSCH must use 6 PRBs (1 NB)");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(sig.mcs),
                                      9u,
                                      "5a: Post-escalation DL at +8 dB selects MCS 9");
                NS_TEST_EXPECT_MSG_EQ(
                    sig.tbsBytes,
                    117u,
                    "5a: Post-escalation DL MCS 9 TBS must be 117 B (936 b), not 109 B (872 b)");
            }
            NS_TEST_EXPECT_MSG_EQ(dlRxCount, 2u, "5a: Both DL packets delivered");

            // Verify post-RACH UL PUSCH: strictly 6 PRBs, raw UL SNR = -10.0 dB (no -6.02 dB
            // collapse), converged reps = 8 on 1 NB (8 NB-subframes, not 32 * 4 = 128).
            NS_TEST_EXPECT_MSG_GT_OR_EQ(puschSignals.size(),
                                        8u,
                                        "5a: Captured post-RACH Cat-M2 CE Mode B UL PUSCH subframes");
            uint32_t wrongUlPrbSfs = 0;
            uint32_t wrongUlSnrSfs = 0;
            for (const auto& sig : puschSignals)
            {
                if (sig.numActivePrbs != 6u)
                {
                    ++wrongUlPrbSfs;
                }
                if (std::abs(sig.rawSinrDb - kRawUl6PrbSinrDb) > 0.1)
                {
                    ++wrongUlSnrSfs;
                }
            }
            if (!puschSignals.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    puschSignals[0].numActivePrbs,
                    6u,
                    "5a: Post-escalation Cat-M2 CE Mode B UL PUSCH must use 6 PRBs (1 NB)");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    puschSignals[0].rawSinrDb,
                    kRawUl6PrbSinrDb,
                    0.1,
                    "5a: Post-escalation Cat-M2 CE Mode B UL SNR must stay -10.0 dB (no -6.02 dB drop)");
            }
            NS_TEST_EXPECT_MSG_EQ(wrongUlPrbSfs,
                                  0u,
                                  "5a: Every post-escalation UL PUSCH subframe must use 6 PRBs");
            NS_TEST_EXPECT_MSG_EQ(wrongUlSnrSfs,
                                  0u,
                                  "5a: Every post-escalation UL PUSCH subframe must keep -10.0 dB SNR");

            std::vector<CapturedSchedGrant> ulGrants;
            for (const auto& g : schedGrants)
            {
                if (g.rnti == assignedRnti && g.isUl && g.absSf >= 650)
                {
                    ulGrants.push_back(g);
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(ulGrants.size(), 8u, "5a: >= 8 UL grants issued");
            if (!ulGrants.empty())
            {
                const CapturedSchedGrant& lastUlGrant = ulGrants.back();
                NS_TEST_EXPECT_MSG_EQ(
                    lastUlGrant.reps,
                    8u,
                    "5a: Converged UL grant at -10 dB must use 8 reps on 1 NB (not 32 reps on 4 NBs)");
                NS_TEST_EXPECT_MSG_EQ(
                    lastUlGrant.tbsBytes,
                    19u,
                    "5a: Converged UL grant MCS 0 TBS must be 19 B (not 81 B)");
            }
            NS_TEST_EXPECT_MSG_EQ(ulRxCount, 8u, "5a: All 8 UL packets delivered cleanly");
        }

        // 5b. Direct RSRP-selected CE3 (CE Mode B) RACH for Cat-M2 in 5 MHz cell.
        {
            constexpr double kRawDlSinrDb = -10.0; // RSRP ~ -135.24 dBm < -130 dBm -> CE3
            constexpr double kRawUl6PrbSinrDb = -10.0;
            const double dlLossDb = ComputeDlLossDbForRawSinr(kRawDlSinrDb, 25);
            const double ulLossDb = ComputeUlLossDbForRawSinr(kRawUl6PrbSinrDb, 6);

            std::vector<CapturedPdsch> pdschSignals;
            std::vector<CapturedPusch> puschSignals;
            uint32_t dlRxCount = 0;
            uint32_t ulRxCount = 0;
            EmtcRrcState finalState = EmtcRrcState::RRC_IDLE;
            EmtcCeLevel finalCeLevel = EmtcCeLevel::CE_LEVEL_0;
            EmtcCeMode finalCeMode = EmtcCeMode::CE_MODE_A;

            {
                E2eCellRig rig(dlLossDb, ulLossDb, EmtcDuplexMode::HD_FDD, 3, 9300);
                rig.ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(60)));

                rig.dlProbeSpec->SetRxEndCallback(MakeBoundCallback(
                    +[](std::vector<CapturedPdsch>* pdschOut,
                        Ptr<const EmtcSpectrumSignalParameters> params,
                        double /*rawSinrLinear*/,
                        double /*rxPowerDbm*/) {
                        if (params && params->signalType == EmtcSignalType::DL_PDSCH &&
                            !params->isRar && params->logicalSubframe >= 450 &&
                            params->repetitionIndex == 0)
                        {
                            pdschOut->push_back(CapturedPdsch{params->logicalSubframe,
                                                              params->rnti,
                                                              params->mcs,
                                                              params->tbsBytes,
                                                              params->activePrbs.size(),
                                                              params->ceMode,
                                                              params->ueCategory});
                        }
                    },
                    &pdschSignals));

                rig.ulProbeSpec->SetRxEndCallback(MakeBoundCallback(
                    +[](std::vector<CapturedPusch>* puschOut,
                        Ptr<const EmtcSpectrumSignalParameters> params,
                        double rawSinrLinear,
                        double /*rxPowerDbm*/) {
                        if (params && params->signalType == EmtcSignalType::UL_PUSCH &&
                            params->logicalSubframe >= 450 && params->repetitionIndex == 0)
                        {
                            puschOut->push_back(CapturedPusch{params->logicalSubframe,
                                                              params->rnti,
                                                              params->mcs,
                                                              params->tbsBytes,
                                                              params->totalRepetitions,
                                                              params->activePrbs.size(),
                                                              EmtcCommon::LinearToDb(rawSinrLinear),
                                                              params->ceMode,
                                                              params->ueCategory});
                        }
                    },
                    &puschSignals));

                rig.ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &dlRxCount));
                rig.enbDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/, uint16_t /*rxRnti*/) { ++(*cnt); },
                    &ulRxCount));

                // Automatic RSRP-based RACH at t=20 ms -> selects CE3 (CE Mode B).
                rig.helper->AttachViaRach(rig.ueDevs, rig.enbDev, MilliSeconds(20), Seconds(0.0));

                Simulator::Schedule(MilliSeconds(500), [enbDev = rig.enbDev, ueDev = rig.ueDev]() {
                    uint16_t rnti = ueDev->GetRrc()->GetRnti();
                    if (rnti != 0)
                    {
                        enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(8));
                    }
                });
                Simulator::Schedule(MilliSeconds(650), [ueDev = rig.ueDev]() {
                    ueDev->GetRrc()->SendUlData(Create<Packet>(8));
                });

                Simulator::Stop(MilliSeconds(1000));
                Simulator::Run();

                finalState = rig.ueDev->GetRrc()->GetState();
                finalCeLevel = rig.ueDev->GetMac()->GetCurrentCeLevel();
                finalCeMode = rig.ueDev->GetMac()->GetCurrentCeMode();
            }

            NS_TEST_EXPECT_MSG_EQ(finalState, EmtcRrcState::RRC_CONNECTED, "5b: CE3 RACH connected");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(finalCeLevel),
                                  static_cast<uint32_t>(EmtcCeLevel::CE_LEVEL_3),
                                  "5b: Cat-M2 UE selected CE3");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(finalCeMode),
                                  static_cast<uint32_t>(EmtcCeMode::CE_MODE_B),
                                  "5b: CE3 operates in CE Mode B");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(pdschSignals.size(), 1u, "5b: Captured CE3 DL PDSCH");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(puschSignals.size(), 1u, "5b: Captured CE3 UL PUSCH");
            if (!pdschSignals.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(pdschSignals[0].numActivePrbs,
                                      6u,
                                      "5b: CE3 Cat-M2 DL PDSCH uses 6 PRBs (1 NB)");
            }
            if (!puschSignals.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(puschSignals[0].numActivePrbs,
                                      6u,
                                      "5b: CE3 Cat-M2 UL PUSCH uses 6 PRBs (1 NB)");
                NS_TEST_EXPECT_MSG_EQ_TOL(puschSignals[0].rawSinrDb,
                                          kRawUl6PrbSinrDb,
                                          0.1,
                                          "5b: CE3 Cat-M2 UL SNR preserved at -10.0 dB");
            }
            NS_TEST_EXPECT_MSG_EQ(dlRxCount, 1u, "5b: CE3 DL packet delivered");
            NS_TEST_EXPECT_MSG_EQ(ulRxCount, 1u, "5b: CE3 UL packet delivered");
        }

        // 5c. End-to-end Cat-M2 CE Mode B DL MCS 9 BLER in 5 MHz cell:
        //     Stage A (raw -5.5 dB, 4 reps -> +0.5206 dB combined) must FAIL with BLER > 0.999
        //     at +4.5 dB threshold (not falsely decode via buggy 24-PRB I_TBS=1 -5.5 dB shift);
        //     Stage B (raw +1.0 dB, 4 reps -> +7.0206 dB combined) must SUCCEED with BLER < 0.01.
        {
            const double stageADlLossDb = ComputeDlLossDbForRawSinr(-5.5, 25);
            const double stageBDlLossDb = ComputeDlLossDbForRawSinr(1.0, 25);
            const double ulLossDb = ComputeUlLossDbForRawSinr(5.0, 6);

            std::vector<CapturedPdsch> pdschSignals;
            std::vector<CapturedDlPhyRx> dlPhyRxEvents;
            uint32_t dlRxCount = 0;
            uint32_t dlRxAfterStageA = 0;

            {
                // maxHarqRetx = 0 so Stage A produces exactly 1 DL PDSCH TB without retx.
                E2eCellRig rig(stageADlLossDb, ulLossDb, EmtcDuplexMode::FD_FDD, 0, 9400);
                rig.enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(100.0));
                rig.helper->Attach(rig.ueDevs,
                                   rig.enbDev,
                                   EmtcCeMode::CE_MODE_B,
                                   EmtcCeLevel::CE_LEVEL_2);
                const uint16_t rnti = rig.ueDev->GetRrc()->GetRnti();
                rig.enbDev->GetMac()->SetUeLinkAdaptationOverride(rnti,
                                                                  uint8_t{9},
                                                                  uint16_t{4});
                rig.enbDev->GetMac()->SetUeFrequencyHopping(rnti, false, 2, 1);

                rig.dlProbeSpec->SetRxEndCallback(MakeBoundCallback(
                    +[](std::vector<CapturedPdsch>* pdschOut,
                        Ptr<const EmtcSpectrumSignalParameters> params,
                        double /*rawSinrLinear*/,
                        double /*rxPowerDbm*/) {
                        if (params && params->signalType == EmtcSignalType::DL_PDSCH &&
                            !params->isRar && params->repetitionIndex == 0)
                        {
                            pdschOut->push_back(CapturedPdsch{params->logicalSubframe,
                                                              params->rnti,
                                                              params->mcs,
                                                              params->tbsBytes,
                                                              params->activePrbs.size(),
                                                              params->ceMode,
                                                              params->ueCategory});
                        }
                    },
                    &pdschSignals));

                rig.dlPhyRxCb = MakeBoundCallback(
                    +[](std::vector<CapturedDlPhyRx>* out,
                        uint16_t /*cellId*/,
                        uint16_t /*rxRnti*/,
                        uint8_t mcs,
                        uint16_t reps,
                        double combinedSinrDb,
                        double bler,
                        bool decodedOk) {
                        out->push_back(CapturedDlPhyRx{mcs, reps, combinedSinrDb, bler, decodedOk});
                    },
                    &dlPhyRxEvents);
                rig.ueDev->GetPhy()->TraceConnectWithoutContext("DlPhyRx", rig.dlPhyRxCb);

                rig.ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &dlRxCount));

                // Stage A: t=20 ms, raw DL SINR = -5.5 dB, 4 reps -> combined = +0.5206 dB.
                Simulator::Schedule(MilliSeconds(20), [enbDev = rig.enbDev, rnti]() {
                    enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(64));
                });
                Simulator::Schedule(MilliSeconds(70), [&]() { dlRxAfterStageA = dlRxCount; });

                // Stage B: t=80 ms raise DL SINR to +1.0 dB; t=90 ms send 64 B -> combined = +7.0206 dB.
                Simulator::Schedule(MilliSeconds(80),
                                    [&rig, stageBDlLossDb]() { rig.SetDlLossDb(stageBDlLossDb); });
                Simulator::Schedule(MilliSeconds(90), [enbDev = rig.enbDev, rnti]() {
                    enbDev->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(64));
                });

                Simulator::Stop(MilliSeconds(150));
                Simulator::Run();
            }

            NS_TEST_EXPECT_MSG_EQ(pdschSignals.size(), 2u, "5c: Captured Stage A and Stage B PDSCH");
            NS_TEST_EXPECT_MSG_EQ(dlPhyRxEvents.size(), 2u, "5c: Captured Stage A and Stage B DlPhyRx");

            for (std::size_t idx = 0; idx < pdschSignals.size(); ++idx)
            {
                NS_TEST_EXPECT_MSG_EQ(pdschSignals[idx].numActivePrbs,
                                      6u,
                                      "5c[stage=" << idx
                                                  << "]: Cat-M2 CE Mode B DL PDSCH uses 6 PRBs");
                NS_TEST_EXPECT_MSG_EQ(pdschSignals[idx].tbsBytes,
                                      117u,
                                      "5c[stage=" << idx
                                                  << "]: Cat-M2 CE Mode B MCS 9 TBS is 117 B (936 b)");
            }

            if (dlPhyRxEvents.size() >= 1u)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(dlPhyRxEvents[0].combinedSinrDb,
                                          -5.5 + 10.0 * std::log10(4.0),
                                          0.05,
                                          "5c[Stage A]: Combined SINR over 4 reps is +0.5206 dB");
                NS_TEST_EXPECT_MSG_GT(
                    dlPhyRxEvents[0].bler,
                    0.999,
                    "5c[Stage A]: MCS 9 at +0.52 dB must have BLER > 0.999 (no -10 dB shift)");
                NS_TEST_EXPECT_MSG_EQ(dlPhyRxEvents[0].decodedOk,
                                      false,
                                      "5c[Stage A]: MCS 9 at +0.52 dB must fail decoding");
            }
            NS_TEST_EXPECT_MSG_EQ(dlRxAfterStageA, 0u, "5c[Stage A]: 0 packets delivered");

            if (dlPhyRxEvents.size() >= 2u)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(dlPhyRxEvents[1].combinedSinrDb,
                                          1.0 + 10.0 * std::log10(4.0),
                                          0.05,
                                          "5c[Stage B]: Combined SINR over 4 reps is +7.0206 dB");
                NS_TEST_EXPECT_MSG_LT(dlPhyRxEvents[1].bler,
                                      0.01,
                                      "5c[Stage B]: MCS 9 at +7.02 dB must have BLER < 0.01");
                NS_TEST_EXPECT_MSG_EQ(dlPhyRxEvents[1].decodedOk,
                                      true,
                                      "5c[Stage B]: MCS 9 at +7.02 dB must decode cleanly");
            }
            NS_TEST_EXPECT_MSG_EQ(dlRxCount, 1u, "5c[Stage B]: Stage B packet delivered");
        }
    }

    void DoRun() override
    {
        VerifyCommonTbsAndEffectiveItbsModeBPrbCap();
        VerifyErrorModelModeB50PctThresholdNo10DbShift();
        VerifySchedulersDlUlSingleNbAndPfRanking();
        VerifyUePhySendUlDataClampsModeBToSingleNbAndPreservesSnr();
        VerifyEndToEndCatM2ModeBRachAndBler();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Verify 3GPP TS 36.213 Sec. 4.3 (HD-FDD Type B switching guard), TS 36.213 Sec. 10.1.1
 *        (single-carrier SC-FDMA UL PUSCH/PUCCH exclusion), and TS 36.101 Sec. 6.2.2 (UE Power
 *        Class 3 max 23 dBm): unscheduled UL PUCCH (targetEnbAbsSf == 0, periodic BSR/CQI and
 *        NotifyUlDataQueued triggered BSR) must not clobber authorized HD-FDD DL PDSCH (including
 *        at exact S + d and during in-flight rep-0 before EndRx) and must not overlap active or
 *        scheduled UL PUSCH or UL PRACH bundles (nor extend m_txBusyUntil past uePuschEnd into the
 *        next scheduler-valid DL MPDCCH/PDSCH).
 */
class EmtcUnscheduledPucchDlPdschAndUlOverlapTestCase : public TestCase
{
  public:
    EmtcUnscheduledPucchDlPdschAndUlOverlapTestCase()
        : TestCase("eMTC unscheduled UL PUCCH defers for authorized HD-FDD DL PDSCH and active "
                   "UL PUSCH and PRACH")
    {
    }

  private:
    static constexpr uint16_t kRnti = EmtcPhyLoopbackRig::kRnti; ///< Default UE C-RNTI
    static constexpr double kMaxClass3PowerDbm = 23.0;           ///< TS 36.101 Power Class 3 limit

    /**
     * @brief Captured UE UL transmission interval and unattenuated TX PSD power on UL channel.
     */
    struct CapturedUlTxWindow
    {
        Time startTime;                                      ///< UE TX start time on UL channel
        Time endTime;                                        ///< UE TX end time on UL channel
        EmtcSignalType signalType{EmtcSignalType::UL_PUCCH}; ///< UL channel type
        uint16_t rnti{0};                                    ///< Source UE RNTI (0 for PRACH)
        uint64_t imsi{0};                                    ///< Source UE IMSI
        double txPowerWatts{0.0};                            ///< Integrated UE TX PSD power (W)
    };

    /**
     * @brief Sweep-line summary of single-carrier UL concurrency and peak UE TX power.
     */
    struct UlOverlapSummary
    {
        uint32_t maxConcurrent{0};     ///< Peak number of simultaneous UL transmissions
        double peakTxPowerWatts{0.0};  ///< Peak summed instantaneous UE TX power (W)
        double peakTxPowerDbm{-200.0}; ///< Peak summed instantaneous UE TX power (dBm)
        uint32_t pucchCount{0};        ///< Number of captured UL_PUCCH subframes
        uint32_t puschCount{0};        ///< Number of captured UL_PUSCH subframes
        uint32_t prachCount{0};        ///< Number of captured UL_PRACH subframes
    };

    /**
     * @brief RAII guard connecting and disconnecting SpectrumChannel::TxSigParams on the UL
     *        channel to record exact UE TX intervals and unattenuated Power Class 3 TX power.
     */
    struct UlTxTraceGuard
    {
        Ptr<SpectrumChannel> channel;
        Callback<void, Ptr<SpectrumSignalParameters>> cb;

        /**
         * @brief Connect TxSigParams trace on @p ch into @p out.
         *
         * @param ch Uplink SpectrumChannel.
         * @param out Destination vector (must outlive this guard).
         */
        UlTxTraceGuard(Ptr<SpectrumChannel> ch, std::vector<CapturedUlTxWindow>* out)
            : channel(ch)
        {
            if (channel && out)
            {
                cb = MakeBoundCallback(&EmtcUnscheduledPucchDlPdschAndUlOverlapTestCase::OnUlTx,
                                       out);
                channel->TraceConnectWithoutContext("TxSigParams", cb);
            }
        }

        ~UlTxTraceGuard()
        {
            if (channel && !cb.IsNull())
            {
                channel->TraceDisconnectWithoutContext("TxSigParams", cb);
            }
            channel = nullptr;
        }

        UlTxTraceGuard(const UlTxTraceGuard&) = delete;
        UlTxTraceGuard& operator=(const UlTxTraceGuard&) = delete;
    };

    /**
     * @brief Trace sink recording unattenuated UE UL transmissions from SpectrumChannel::TxSigParams.
     *
     * @param dst Destination capture vector.
     * @param baseParams Transmitted signal parameters at UE RF output.
     */
    static void OnUlTx(std::vector<CapturedUlTxWindow>* dst,
                       Ptr<SpectrumSignalParameters> baseParams)
    {
        if (!dst || !baseParams)
        {
            return;
        }
        auto params = DynamicCast<EmtcSpectrumSignalParameters>(baseParams);
        if (!params)
        {
            return;
        }
        const Time startTime = Simulator::Now();
        const Time endTime = startTime + params->duration;
        double txWatts = 0.0;
        if (params->psd)
        {
            const std::size_t n = params->psd->GetValuesN();
            for (std::size_t i = 0; i < n; ++i)
            {
                txWatts += (*params->psd)[i] * EMTC_PRB_BANDWIDTH_HZ;
            }
        }
        dst->push_back(CapturedUlTxWindow{startTime,
                                          endTime,
                                          params->signalType,
                                          params->rnti,
                                          params->imsi,
                                          txWatts});
    }

    /**
     * @brief Create a BSR control message.
     *
     * @param rnti UE C-RNTI.
     * @param bytes Queued UL buffer bytes.
     * @return EmtcBsrMessage instance.
     */
    static Ptr<EmtcBsrMessage> MakeBsr(uint16_t rnti, uint32_t bytes = 128)
    {
        auto bsr = Create<EmtcBsrMessage>();
        bsr->rnti = rnti;
        bsr->bufferBytes = bytes;
        return bsr;
    }

    /**
     * @brief Create a CQI report control message.
     *
     * @param rnti UE C-RNTI.
     * @return EmtcCqiReportMessage instance.
     */
    static Ptr<EmtcCqiReportMessage> MakeCqi(uint16_t rnti)
    {
        auto cqi = Create<EmtcCqiReportMessage>();
        cqi->rnti = rnti;
        cqi->rsrpDbm = -95.0;
        cqi->sinrDb = 15.0;
        cqi->recommendedMcs = 9;
        cqi->recommendedReps = 1;
        return cqi;
    }

    /**
     * @brief Create a PRACH preamble message with configurable repetition count.
     *
     * @param imsi UE IMSI.
     * @param startAbsSf PRACH start absolute subframe.
     * @param reps Number of PRACH preamble repetitions.
     * @param ceLevel Active RACH CE level.
     * @return EmtcRachPreambleMessage instance.
     */
    static Ptr<EmtcRachPreambleMessage> MakePrach(uint64_t imsi,
                                                  uint64_t startAbsSf,
                                                  uint16_t reps,
                                                  EmtcCeLevel ceLevel = EmtcCeLevel::CE_LEVEL_2)
    {
        auto msg = Create<EmtcRachPreambleMessage>();
        msg->imsi = imsi;
        msg->preambleId = 1;
        msg->ceLevel = ceLevel;
        msg->ueCategory = EmtcUeCategory::CAT_M1;
        msg->duplexMode = EmtcDuplexMode::HD_FDD;
        msg->startAbsSf = startAbsSf;
        msg->repetitions = reps;
        return msg;
    }

    /**
     * @brief Evaluate peak simultaneous UL channel count and peak summed UE TX power via
     *        sweep-line (end events ordered before start events at equal timestamps so adjacent
     *        non-overlapping subframes are not flagged).
     *
     * @param windows Captured UL transmission intervals from a single UE.
     * @return Aggregated UlOverlapSummary.
     */
    static UlOverlapSummary AnalyzeUlWindows(const std::vector<CapturedUlTxWindow>& windows)
    {
        struct SweepEvent
        {
            Time t;
            int deltaCount{0};
            double deltaWatts{0.0};
        };

        UlOverlapSummary summary;
        std::vector<SweepEvent> events;
        events.reserve(windows.size() * 2);

        for (const auto& w : windows)
        {
            if (w.signalType == EmtcSignalType::UL_PUCCH)
            {
                ++summary.pucchCount;
            }
            else if (w.signalType == EmtcSignalType::UL_PUSCH)
            {
                ++summary.puschCount;
            }
            else if (w.signalType == EmtcSignalType::UL_PRACH)
            {
                ++summary.prachCount;
            }
            events.push_back(SweepEvent{w.startTime, +1, w.txPowerWatts});
            events.push_back(SweepEvent{w.endTime, -1, -w.txPowerWatts});
        }

        std::sort(events.begin(), events.end(), [](const SweepEvent& a, const SweepEvent& b) {
            if (a.t != b.t)
            {
                return a.t < b.t;
            }
            return a.deltaCount < b.deltaCount;
        });

        int active = 0;
        double activeWatts = 0.0;
        for (const auto& ev : events)
        {
            active += ev.deltaCount;
            activeWatts = std::max(0.0, activeWatts + ev.deltaWatts);
            if (active > static_cast<int>(summary.maxConcurrent))
            {
                summary.maxConcurrent = static_cast<uint32_t>(active);
            }
            if (activeWatts > summary.peakTxPowerWatts)
            {
                summary.peakTxPowerWatts = activeWatts;
            }
        }
        if (summary.peakTxPowerWatts > 0.0)
        {
            summary.peakTxPowerDbm = EmtcCommon::WattsToDbm(summary.peakTxPowerWatts);
        }
        return summary;
    }

    /**
     * @brief Count captured UL_PUCCH subframes whose [startTime, endTime) overlaps [winStart, winEnd).
     *
     * @param windows Captured UL transmission intervals.
     * @param winStart Window start (inclusive).
     * @param winEnd Window end (exclusive).
     * @return Number of overlapping UL_PUCCH subframes.
     */
    static uint32_t CountPucchOverlapping(const std::vector<CapturedUlTxWindow>& windows,
                                          Time winStart,
                                          Time winEnd)
    {
        uint32_t count = 0;
        for (const auto& w : windows)
        {
            if (w.signalType == EmtcSignalType::UL_PUCCH && w.startTime < winEnd &&
                w.endTime > winStart)
            {
                ++count;
            }
        }
        return count;
    }

    /**
     * @brief Schedule a DL MPDCCH bundle authorizing a DL PDSCH bundle on an EmtcPhyLoopbackRig.
     *
     * @param rig PHY loopback rig owning enbDlSpec.
     * @param mpdcchStartSf Starting subframe of DL MPDCCH.
     * @param mpdcchReps MPDCCH repetition count.
     * @param pdschStartSf Starting subframe of authorized DL PDSCH.
     * @param pdschReps PDSCH repetition count.
     * @param harqProcId HARQ process ID.
     * @param ceMode CE mode for the grant.
     * @param sendPdsch If true, also transmit all @p pdschReps DL PDSCH subframes.
     */
    static void ScheduleAuthorizedDlPair(EmtcPhyLoopbackRig& rig,
                                         uint64_t mpdcchStartSf,
                                         uint16_t mpdcchReps,
                                         uint64_t pdschStartSf,
                                         uint16_t pdschReps,
                                         uint8_t harqProcId,
                                         EmtcCeMode ceMode,
                                         bool sendPdsch = true)
    {
        const std::vector<uint16_t> prbs =
            EmtcCommon::GetAllocatedPrbs(0,
                                         1,
                                         EMTC_PRBS_PER_NARROWBAND,
                                         EmtcPhyLoopbackRig::kSystemPrbs);

        for (uint16_t r = 0; r < mpdcchReps; ++r)
        {
            auto sig = Create<EmtcSpectrumSignalParameters>();
            sig->signalType = EmtcSignalType::DL_MPDCCH;
            sig->cellId = EmtcPhyLoopbackRig::kCellId;
            sig->rnti = kRnti;
            sig->narrowbandIndex = 0;
            sig->activePrbs = prbs;
            sig->harqProcessId = harqProcId;
            sig->ndi = true;
            sig->mcs = 0;
            sig->tbsBytes = 19;
            sig->repetitionIndex = r;
            sig->totalRepetitions = mpdcchReps;
            sig->ceMode = ceMode;
            sig->ueCategory = EmtcUeCategory::CAT_M1;
            sig->logicalSubframe = mpdcchStartSf;
            sig->duration = MilliSeconds(EMTC_TTI_MS);
            sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(
                EmtcPhyLoopbackRig::kDlFreqHz,
                EmtcPhyLoopbackRig::kSystemPrbs,
                43.0,
                prbs);

            if (r + 1 == mpdcchReps)
            {
                auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                dci->grant.rnti = kRnti;
                dci->grant.direction = EmtcDirection::DOWNLINK;
                dci->grant.ceMode = ceMode;
                dci->grant.harqProcessId = harqProcId;
                dci->grant.ndi = true;
                dci->grant.mcs = 0;
                dci->grant.tbsBytes = 19;
                dci->grant.startNarrowband = 0;
                dci->grant.mpdcchStartNarrowband = 0;
                dci->grant.numNarrowbands = 1;
                dci->grant.numPrbs = EMTC_PRBS_PER_NARROWBAND;
                dci->grant.mpdcchRepetitions = mpdcchReps;
                dci->grant.dataRepetitions = pdschReps;
                dci->grant.mpdcchStartAbsSf = mpdcchStartSf;
                dci->grant.mpdcchEndAbsSf = mpdcchStartSf + mpdcchReps - 1;
                dci->grant.dataStartAbsSf = pdschStartSf;
                dci->grant.dataEndAbsSf = pdschStartSf + pdschReps - 1;
                sig->ctrlMsgList.push_back(dci);
            }

            Simulator::Schedule(MilliSeconds(mpdcchStartSf + r),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                sig);
        }

        if (!sendPdsch)
        {
            return;
        }

        for (uint16_t r = 0; r < pdschReps; ++r)
        {
            auto sig = Create<EmtcSpectrumSignalParameters>();
            sig->signalType = EmtcSignalType::DL_PDSCH;
            sig->cellId = EmtcPhyLoopbackRig::kCellId;
            sig->rnti = kRnti;
            sig->narrowbandIndex = 0;
            sig->activePrbs = prbs;
            sig->harqProcessId = harqProcId;
            sig->ndi = true;
            sig->mcs = 0;
            sig->tbsBytes = 19;
            sig->repetitionIndex = r;
            sig->totalRepetitions = pdschReps;
            sig->ceMode = ceMode;
            sig->ueCategory = EmtcUeCategory::CAT_M1;
            sig->logicalSubframe = pdschStartSf;
            sig->duration = MilliSeconds(EMTC_TTI_MS);
            sig->psd = EmtcSpectrumValueHelper::CreateDlTxPowerSpectralDensity(
                EmtcPhyLoopbackRig::kDlFreqHz,
                EmtcPhyLoopbackRig::kSystemPrbs,
                43.0,
                prbs);

            if (r + 1 == pdschReps)
            {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(19));
                sig->packetBurst = burst;
            }

            Simulator::Schedule(MilliSeconds(pdschStartSf + r),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                sig);
        }
    }

    /**
     * @brief Sub-test 1: Verify unscheduled UL PUCCH (targetEnbAbsSf == 0) defers for authorized
     *        HD-FDD DL PDSCH at exact S + d, during in-flight rep-0 [S + d, S + 1 + d) before
     *        EndRx, and when a pre-PDSCH UL transmission would violate the UL->DL switch guard;
     *        verify recovery after PDSCH completion, non-deadlock on missed PDSCH, and FD-FDD
     *        positive control (3GPP TS 36.213 Sec. 4.3).
     */
    void VerifyHdFddAuthorizedDlPdschProtectsExactStartAndMidRep0()
    {
        // 1a. 1-rep DL MPDCCH [8, 9) -> authorized 1-rep DL PDSCH [10, 11) (S = 10):
        //     at exact t = 10.0 ms, m_rxBusyUntil + 1 ms = 10.0 ms and m_dlAccumulators is empty,
        //     yet unscheduled BSR must defer until after PDSCH + 1 ms RX->TX guard (t = 12.0 ms).
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            uint32_t dataDecoded = 0;
            bool bsrAtExactStart = true;
            bool bsrDuringPostGuard = true;
            bool bsrAfterPostGuard = false;
            uint64_t hdDrops = 0;

            {
                EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt,
                        uint8_t /*harqId*/,
                        bool ok,
                        Ptr<PacketBurst> /*burst*/,
                        double /*sinr*/,
                        double /*bler*/,
                        uint16_t /*reps*/) {
                        if (cnt && ok)
                        {
                            ++(*cnt);
                        }
                    },
                    &dataDecoded));

                ScheduleAuthorizedDlPair(rig, 8, 1, 10, 1, 0, EmtcCeMode::CE_MODE_A, true);

                Simulator::Schedule(MilliSeconds(10), [&]() {
                    bsrAtExactStart =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });
                Simulator::Schedule(MilliSeconds(11) + MicroSeconds(500), [&]() {
                    bsrDuringPostGuard =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });
                Simulator::Schedule(MilliSeconds(12), [&]() {
                    bsrAfterPostGuard =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                Simulator::Stop(MilliSeconds(16));
                Simulator::Run();
                hdDrops = rig.uePhy->GetHdFddConflictDropCount();
            }

            NS_TEST_EXPECT_MSG_EQ(bsrAtExactStart,
                                  false,
                                  "1a: Unscheduled BSR at exact authorized PDSCH start S must defer");
            NS_TEST_EXPECT_MSG_EQ(bsrDuringPostGuard,
                                  false,
                                  "1a: Unscheduled BSR inside post-PDSCH 1 ms RX->TX guard must defer");
            NS_TEST_EXPECT_MSG_EQ(bsrAfterPostGuard,
                                  true,
                                  "1a: Unscheduled BSR at exact post-PDSCH 1 ms guard must succeed");
            NS_TEST_EXPECT_MSG_EQ(CountPucchOverlapping(ulWindows, MilliSeconds(10), MilliSeconds(12)),
                                  0u,
                                  "1a: Zero UL_PUCCH subframes during authorized PDSCH + guard");
            NS_TEST_EXPECT_MSG_EQ(hdDrops,
                                  0u,
                                  "1a: Zero self-inflicted HD-FDD conflict drops");
            NS_TEST_EXPECT_MSG_EQ(dataDecoded,
                                  1u,
                                  "1a: Authorized 1-rep DL PDSCH TB must decode cleanly");
        }

        // 1b. Independent checks for exact S (t = 20.0 ms, 4-rep CQI) and mid rep-0
        //     (t = 20.5 ms, 8-rep BSR while rep-0 EndRx has not yet fired) on a 4-rep CE Mode B
        //     DL MPDCCH [15, 19) -> authorized 8-rep DL PDSCH [20, 28) (S = 20).
        struct Rep0TimingCase
        {
            const char* label;
            Time triggerTime;
            uint16_t pucchReps;
            bool useCqi;
        };

        const std::array<Rep0TimingCase, 2> rep0Cases = {{
            {"1b-exactS", MilliSeconds(20), 4, true},
            {"1b-midRep0", MilliSeconds(20) + MicroSeconds(500), 8, false},
        }};

        for (const auto& tc : rep0Cases)
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            uint32_t dataDecoded = 0;
            bool ctrlDuringRep0 = true;
            bool cqiAfterPdsch = false;
            uint64_t hdDrops = 0;

            {
                EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt,
                        uint8_t /*harqId*/,
                        bool ok,
                        Ptr<PacketBurst> /*burst*/,
                        double /*sinr*/,
                        double /*bler*/,
                        uint16_t /*reps*/) {
                        if (cnt && ok)
                        {
                            ++(*cnt);
                        }
                    },
                    &dataDecoded));

                ScheduleAuthorizedDlPair(rig, 15, 4, 20, 8, 1, EmtcCeMode::CE_MODE_B, true);

                Simulator::Schedule(tc.triggerTime, [&]() {
                    Ptr<EmtcControlMessage> msg =
                        tc.useCqi ? Ptr<EmtcControlMessage>(MakeCqi(kRnti))
                                  : Ptr<EmtcControlMessage>(MakeBsr(kRnti));
                    ctrlDuringRep0 =
                        rig.uePhy->SendUlControl(msg, 0, tc.pucchReps, EmtcCeMode::CE_MODE_B);
                });
                Simulator::Schedule(MilliSeconds(29), [&]() {
                    cqiAfterPdsch =
                        rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 4, EmtcCeMode::CE_MODE_B);
                });

                Simulator::Stop(MilliSeconds(36));
                Simulator::Run();
                hdDrops = rig.uePhy->GetHdFddConflictDropCount();
            }

            NS_TEST_EXPECT_MSG_EQ(
                ctrlDuringRep0,
                false,
                tc.label << ": CE Mode B unscheduled PUCCH during authorized PDSCH rep-0 must defer");
            NS_TEST_EXPECT_MSG_EQ(
                cqiAfterPdsch,
                true,
                tc.label << ": CE Mode B unscheduled CQI after PDSCH + 1 ms guard must succeed");
            NS_TEST_EXPECT_MSG_EQ(CountPucchOverlapping(ulWindows, MilliSeconds(20), MilliSeconds(29)),
                                  0u,
                                  tc.label << ": Zero UL_PUCCH subframes during 8-rep PDSCH + guard");
            NS_TEST_EXPECT_MSG_EQ(hdDrops,
                                  0u,
                                  tc.label << ": Zero HD-FDD conflict drops on 8-rep DL PDSCH");
            NS_TEST_EXPECT_MSG_EQ(dataDecoded,
                                  1u,
                                  tc.label << ": Authorized 8-rep DL PDSCH TB must decode cleanly");
        }

        // 1c. Independent pre-PDSCH UL->DL guard conflict checks, positive control fitting before
        //     PDSCH, and missed-PDSCH non-deadlock:
        //     MPDCCH [4, 5) authorizes PDSCH [10, 14) with 1 ms HD-FDD guard.
        {
            // 1c-i: 4-rep PUCCH [7, 11) overlapping [10, 14) rejected; 1-rep [7, 8) allowed.
            std::vector<CapturedUlTxWindow> ulWindows;
            uint32_t dataDecoded = 0;
            bool modeBOverlapPre = true;
            bool modeAFitsBefore = false;
            bool blockedDuringMissed = true;
            bool recoveredAfterMissed = false;
            uint64_t hdDrops = 0;

            {
                EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt,
                        uint8_t /*harqId*/,
                        bool ok,
                        Ptr<PacketBurst> /*burst*/,
                        double /*sinr*/,
                        double /*bler*/,
                        uint16_t /*reps*/) {
                        if (cnt && ok)
                        {
                            ++(*cnt);
                        }
                    },
                    &dataDecoded));

                ScheduleAuthorizedDlPair(rig, 4, 1, 10, 4, 0, EmtcCeMode::CE_MODE_A, true);

                Simulator::Schedule(MilliSeconds(7), [&]() {
                    modeBOverlapPre =
                        rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 4, EmtcCeMode::CE_MODE_B);
                    modeAFitsBefore =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                // MPDCCH [24, 25) authorizes PDSCH [30, 34) that is NEVER transmitted:
                // must block during [30, 34) and recover cleanly after window + guard expires.
                ScheduleAuthorizedDlPair(rig, 24, 1, 30, 4, 1, EmtcCeMode::CE_MODE_A, false);
                Simulator::Schedule(MilliSeconds(31), [&]() {
                    blockedDuringMissed =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });
                Simulator::Schedule(MilliSeconds(36), [&]() {
                    recoveredAfterMissed =
                        rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                Simulator::Stop(MilliSeconds(40));
                Simulator::Run();
                hdDrops = rig.uePhy->GetHdFddConflictDropCount();
            }

            NS_TEST_EXPECT_MSG_EQ(
                modeBOverlapPre,
                false,
                "1c-i: 4-rep PUCCH [7,11) overlapping authorized PDSCH [10,14) must defer");
            NS_TEST_EXPECT_MSG_EQ(
                modeAFitsBefore,
                true,
                "1c-i: 1-rep PUCCH [7,8) with >= 1 ms guard before PDSCH [10,14) must succeed");
            NS_TEST_EXPECT_MSG_EQ(hdDrops,
                                  0u,
                                  "1c-i: Zero HD-FDD conflict drops on authorized PDSCH [10,14)");
            NS_TEST_EXPECT_MSG_EQ(dataDecoded,
                                  1u,
                                  "1c-i: Authorized PDSCH [10,14) must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(
                blockedDuringMissed,
                false,
                "1c-i: Unscheduled BSR during missed authorized PDSCH window [30,34) must defer");
            NS_TEST_EXPECT_MSG_EQ(
                recoveredAfterMissed,
                true,
                "1c-i: Unscheduled CQI must recover cleanly once missed PDSCH window expires");
        }

        {
            // 1c-ii: Independent 1-rep PUCCH at t=9.0 [9, 10) violating 1 ms UL->DL guard before
            // authorized PDSCH [10, 14) must defer.
            std::vector<CapturedUlTxWindow> ulWindows;
            uint32_t dataDecoded = 0;
            bool modeAGuardConflict = true;
            uint64_t hdDrops = 0;

            {
                EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt,
                        uint8_t /*harqId*/,
                        bool ok,
                        Ptr<PacketBurst> /*burst*/,
                        double /*sinr*/,
                        double /*bler*/,
                        uint16_t /*reps*/) {
                        if (cnt && ok)
                        {
                            ++(*cnt);
                        }
                    },
                    &dataDecoded));

                ScheduleAuthorizedDlPair(rig, 4, 1, 10, 4, 0, EmtcCeMode::CE_MODE_A, true);
                Simulator::Schedule(MilliSeconds(9), [&]() {
                    modeAGuardConflict =
                        rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                Simulator::Stop(MilliSeconds(18));
                Simulator::Run();
                hdDrops = rig.uePhy->GetHdFddConflictDropCount();
            }

            NS_TEST_EXPECT_MSG_EQ(
                modeAGuardConflict,
                false,
                "1c-ii: 1-rep PUCCH [9,10) violating 1 ms UL->DL guard before PDSCH [10,14) must defer");
            NS_TEST_EXPECT_MSG_EQ(hdDrops,
                                  0u,
                                  "1c-ii: Zero HD-FDD conflict drops on authorized PDSCH [10,14)");
            NS_TEST_EXPECT_MSG_EQ(dataDecoded,
                                  1u,
                                  "1c-ii: Authorized PDSCH [10,14) must decode cleanly");
        }

        // 1d. FD-FDD control case: simultaneous UL PUCCH at exact authorized DL PDSCH start S is
        //     permitted with zero HD-FDD conflict drops and full PDSCH decoding.
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            uint32_t dataDecoded = 0;
            bool bsrAtExactStart = false;
            uint64_t hdDrops = 0;

            {
                EmtcPhyLoopbackRig rig(EmtcDuplexMode::FD_FDD, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt,
                        uint8_t /*harqId*/,
                        bool ok,
                        Ptr<PacketBurst> /*burst*/,
                        double /*sinr*/,
                        double /*bler*/,
                        uint16_t /*reps*/) {
                        if (cnt && ok)
                        {
                            ++(*cnt);
                        }
                    },
                    &dataDecoded));

                ScheduleAuthorizedDlPair(rig, 8, 1, 10, 1, 0, EmtcCeMode::CE_MODE_A, true);

                Simulator::Schedule(MilliSeconds(10), [&]() {
                    bsrAtExactStart =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                Simulator::Stop(MilliSeconds(15));
                Simulator::Run();
                hdDrops = rig.uePhy->GetHdFddConflictDropCount();
            }

            NS_TEST_EXPECT_MSG_EQ(
                bsrAtExactStart,
                true,
                "1d: FD-FDD must still allow unscheduled UL PUCCH during authorized DL PDSCH");
            NS_TEST_EXPECT_MSG_EQ(hdDrops, 0u, "1d: FD-FDD incurs zero HD-FDD drops");
            NS_TEST_EXPECT_MSG_EQ(dataDecoded, 1u, "1d: FD-FDD DL PDSCH decodes cleanly");
            NS_TEST_EXPECT_MSG_EQ(CountPucchOverlapping(ulWindows, MilliSeconds(10), MilliSeconds(11)),
                                  1u,
                                  "1d: FD-FDD transmits the 1-rep UL_PUCCH BSR");
        }
    }

    /**
     * @brief Sub-test 2: Verify active and scheduled UL PUSCH (SendUlData) and UL PRACH
     *        (SendPrachPreamble) block overlapping unscheduled UL PUCCH in BOTH HD-FDD and FD-FDD,
     *        enforcing single-carrier UL exclusion (TS 36.213 Sec. 10.1.1) and UE Power Class 3
     *        max 23 dBm (TS 36.101 Sec. 6.2.2).
     */
    void VerifyActiveAndScheduledUlPuschAndPrachBlockUnscheduledPucch()
    {
        const std::array<std::pair<const char*, EmtcDuplexMode>, 2> duplexModes = {{
            {"HD-FDD", EmtcDuplexMode::HD_FDD},
            {"FD-FDD", EmtcDuplexMode::FD_FDD},
        }};

        // 2a. Active 16-rep UL PUSCH [20, 36): block unscheduled 1-rep, 4-rep, and 8-rep PUCCH
        //     throughout [20, 36), then allow immediately after PUSCH completes.
        for (const auto& dm : duplexModes)
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            bool bsrDuringEarly = true;
            bool cqiDuringMid = true;
            bool bsrDuringLate = true;
            bool cqiAfterPusch = false;

            {
                EmtcPhyLoopbackRig rig(dm.second, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                EmtcSchedulingGrant ulGrant = rig.MakeUlGrant(20, 16, 0);
                ulGrant.ceMode = EmtcCeMode::CE_MODE_B;
                Simulator::Schedule(MilliSeconds(16), [phy = rig.uePhy, ulGrant]() {
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(ulGrant.tbsBytes));
                    phy->SendUlData(ulGrant, burst);
                });

                Simulator::Schedule(MilliSeconds(22), [&]() {
                    bsrDuringEarly =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });
                Simulator::Schedule(MilliSeconds(28) + MicroSeconds(500), [&]() {
                    cqiDuringMid =
                        rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 4, EmtcCeMode::CE_MODE_B);
                });
                Simulator::Schedule(MilliSeconds(34), [&]() {
                    bsrDuringLate =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 8, EmtcCeMode::CE_MODE_B);
                });
                Simulator::Schedule(MilliSeconds(36) + MicroSeconds(500), [&]() {
                    cqiAfterPusch =
                        rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                Simulator::Stop(MilliSeconds(42));
                Simulator::Run();
            }

            const UlOverlapSummary sum = AnalyzeUlWindows(ulWindows);
            NS_TEST_EXPECT_MSG_EQ(bsrDuringEarly,
                                  false,
                                  "2a[" << dm.first << "]: 1-rep BSR during active PUSCH must defer");
            NS_TEST_EXPECT_MSG_EQ(cqiDuringMid,
                                  false,
                                  "2a[" << dm.first << "]: 4-rep CQI during active PUSCH must defer");
            NS_TEST_EXPECT_MSG_EQ(bsrDuringLate,
                                  false,
                                  "2a[" << dm.first << "]: 8-rep BSR near PUSCH end must defer");
            NS_TEST_EXPECT_MSG_EQ(cqiAfterPusch,
                                  true,
                                  "2a[" << dm.first << "]: CQI after PUSCH end must succeed");
            NS_TEST_EXPECT_MSG_EQ(sum.puschCount,
                                  16u,
                                  "2a[" << dm.first << "]: All 16 UL PUSCH subframes transmitted");
            NS_TEST_EXPECT_MSG_EQ(sum.pucchCount,
                                  1u,
                                  "2a[" << dm.first << "]: Only post-PUSCH UL_PUCCH transmitted");
            NS_TEST_EXPECT_MSG_EQ(
                sum.maxConcurrent,
                1u,
                "2a[" << dm.first << "]: Single-carrier UL exclusion (no PUSCH+PUCCH overlap)");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                sum.peakTxPowerDbm,
                kMaxClass3PowerDbm + 1e-3,
                "2a[" << dm.first << "]: Peak UE UL TX power must stay <= 23 dBm (never 26 dBm)");
        }

        // 2b. Scheduled future UL PUSCH [15, 23) queued at t=10 ms:
        //     4-rep PUCCH [12, 16) overlaps scheduled PUSCH -> reject;
        //     1-rep PUCCH [12, 13) finishes before t=15 ms -> allow.
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            bool overlappingFuturePucch = true;
            bool nonOverlappingBeforePusch = false;

            {
                EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                EmtcSchedulingGrant ulGrant = rig.MakeUlGrant(15, 8, 0);
                ulGrant.ceMode = EmtcCeMode::CE_MODE_B;
                Simulator::Schedule(MilliSeconds(10), [phy = rig.uePhy, ulGrant]() {
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(ulGrant.tbsBytes));
                    phy->SendUlData(ulGrant, burst);
                });

                Simulator::Schedule(MilliSeconds(12), [&]() {
                    overlappingFuturePucch =
                        rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 4, EmtcCeMode::CE_MODE_B);
                    nonOverlappingBeforePusch =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                Simulator::Stop(MilliSeconds(28));
                Simulator::Run();
            }

            const UlOverlapSummary sum = AnalyzeUlWindows(ulWindows);
            NS_TEST_EXPECT_MSG_EQ(
                overlappingFuturePucch,
                false,
                "2b: 4-rep PUCCH [12,16) overlapping future scheduled PUSCH [15,23) must defer");
            NS_TEST_EXPECT_MSG_EQ(
                nonOverlappingBeforePusch,
                true,
                "2b: 1-rep PUCCH [12,13) strictly before future scheduled PUSCH [15,23) must pass");
            NS_TEST_EXPECT_MSG_EQ(sum.puschCount, 8u, "2b: All 8 PUSCH subframes transmitted");
            NS_TEST_EXPECT_MSG_EQ(sum.pucchCount, 1u, "2b: Exactly 1 non-overlapping PUCCH sent");
            NS_TEST_EXPECT_MSG_EQ(sum.maxConcurrent,
                                  1u,
                                  "2b: Zero simultaneous UL PUSCH/PUCCH overlap");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(sum.peakTxPowerDbm,
                                        kMaxClass3PowerDbm + 1e-3,
                                        "2b: Peak UE UL TX power <= 23 dBm");
        }

        // 2c. Active 16-rep UL PRACH [10, 26) in BOTH HD-FDD and FD-FDD:
        //     block unscheduled PUCCH during [10, 26) and allow once PRACH completes.
        for (const auto& dm : duplexModes)
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            bool bsrDuringPrach = true;
            bool cqiNearPrachEnd = true;
            bool bsrAfterPrach = false;

            {
                EmtcPhyLoopbackRig rig(dm.second, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                Simulator::Schedule(MilliSeconds(10), [phy = rig.uePhy]() {
                    phy->SendPrachPreamble(MakePrach(1, 10, 16, EmtcCeLevel::CE_LEVEL_2), 0);
                });
                Simulator::Schedule(MilliSeconds(12), [&]() {
                    bsrDuringPrach =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });
                Simulator::Schedule(MilliSeconds(24), [&]() {
                    cqiNearPrachEnd =
                        rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 4, EmtcCeMode::CE_MODE_B);
                });
                Simulator::Schedule(MilliSeconds(26) + MicroSeconds(500), [&]() {
                    bsrAfterPrach =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                Simulator::Stop(MilliSeconds(32));
                Simulator::Run();
            }

            const UlOverlapSummary sum = AnalyzeUlWindows(ulWindows);
            NS_TEST_EXPECT_MSG_EQ(bsrDuringPrach,
                                  false,
                                  "2c[" << dm.first << "]: BSR during active PRACH must defer");
            NS_TEST_EXPECT_MSG_EQ(cqiNearPrachEnd,
                                  false,
                                  "2c[" << dm.first << "]: 4-rep CQI near PRACH end must defer");
            NS_TEST_EXPECT_MSG_EQ(bsrAfterPrach,
                                  true,
                                  "2c[" << dm.first << "]: BSR after PRACH end must succeed");
            NS_TEST_EXPECT_MSG_EQ(sum.prachCount,
                                  16u,
                                  "2c[" << dm.first << "]: All 16 PRACH subframes transmitted");
            NS_TEST_EXPECT_MSG_EQ(sum.pucchCount,
                                  1u,
                                  "2c[" << dm.first << "]: Only post-PRACH PUCCH transmitted");
            NS_TEST_EXPECT_MSG_EQ(
                sum.maxConcurrent,
                1u,
                "2c[" << dm.first << "]: Single-carrier UL exclusion (no PRACH+PUCCH overlap)");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(sum.peakTxPowerDbm,
                                        kMaxClass3PowerDbm + 1e-3,
                                        "2c[" << dm.first << "]: Peak UE UL TX power <= 23 dBm");
        }
    }

    /**
     * @brief Sub-test 3: Verify 4-rep and 8-rep CE Mode B unscheduled PUCCH triggered near the
     *        end of an active UL PUSCH [20, 28) is suppressed and therefore cannot extend
     *        m_txBusyUntil past scheduler-reserved uePuschEnd into the immediately following
     *        scheduler-valid HD-FDD DL MPDCCH [29, 33) and DL PDSCH [35, 43).
     */
    void VerifyPuschEndPucchDoesNotOverrunIntoNextSchedulerValidDl()
    {
        struct OverrunCase
        {
            const char* label;
            uint64_t triggerMs;
            uint16_t pucchReps;
            bool useCqi;
        };

        const std::array<OverrunCase, 2> cases = {{
            {"3a-4repCqi", 26, 4, true},
            {"3b-8repBsr", 27, 8, false},
        }};

        for (const auto& tc : cases)
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            bool ctrlNearEnd = true;
            uint32_t mpdcchDecoded = 0;
            uint32_t pdschDecoded = 0;
            uint64_t hdDrops = 0;

            {
                EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                rig.uePhy->SetDlCtrlRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt,
                        Ptr<EmtcControlMessage> msg,
                        double /*rsrp*/,
                        double /*sinr*/) {
                        if (cnt && msg &&
                            msg->GetMessageType() == EmtcControlMessage::MessageType::MPDCCH_DL_DCI)
                        {
                            ++(*cnt);
                        }
                    },
                    &mpdcchDecoded));
                rig.uePhy->SetDlDataRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt,
                        uint8_t /*harqId*/,
                        bool ok,
                        Ptr<PacketBurst> /*burst*/,
                        double /*sinr*/,
                        double /*bler*/,
                        uint16_t /*reps*/) {
                        if (cnt && ok)
                        {
                            ++(*cnt);
                        }
                    },
                    &pdschDecoded));

                // UL PUSCH occupies [20, 28) (uePuschEnd = 27); 1 ms HD-FDD UL->DL guard [28, 29);
                // next scheduler-valid DL MPDCCH starts at sf=29 [29, 33) -> DL PDSCH [35, 43).
                EmtcSchedulingGrant ulGrant = rig.MakeUlGrant(20, 8, 0);
                ulGrant.ceMode = EmtcCeMode::CE_MODE_B;
                Simulator::Schedule(MilliSeconds(16), [phy = rig.uePhy, ulGrant]() {
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(ulGrant.tbsBytes));
                    phy->SendUlData(ulGrant, burst);
                });

                Simulator::Schedule(MilliSeconds(tc.triggerMs), [&]() {
                    Ptr<EmtcControlMessage> msg =
                        tc.useCqi ? Ptr<EmtcControlMessage>(MakeCqi(kRnti))
                                  : Ptr<EmtcControlMessage>(MakeBsr(kRnti));
                    ctrlNearEnd =
                        rig.uePhy->SendUlControl(msg, 0, tc.pucchReps, EmtcCeMode::CE_MODE_B);
                });

                ScheduleAuthorizedDlPair(rig, 29, 4, 35, 8, 0, EmtcCeMode::CE_MODE_B, true);

                Simulator::Stop(MilliSeconds(48));
                Simulator::Run();
                hdDrops = rig.uePhy->GetHdFddConflictDropCount();
            }

            const UlOverlapSummary sum = AnalyzeUlWindows(ulWindows);
            NS_TEST_EXPECT_MSG_EQ(
                ctrlNearEnd,
                false,
                tc.label << ": CE Mode B unscheduled PUCCH near PUSCH [20,28) end must defer");
            NS_TEST_EXPECT_MSG_EQ(sum.maxConcurrent,
                                  1u,
                                  tc.label << ": Zero PUSCH+PUCCH overlap near PUSCH end");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(sum.peakTxPowerDbm,
                                        kMaxClass3PowerDbm + 1e-3,
                                        tc.label << ": Peak UE UL TX power <= 23 dBm");
            NS_TEST_EXPECT_MSG_EQ(
                hdDrops,
                0u,
                tc.label
                    << ": Zero HD-FDD conflict drops on scheduler-valid DL after uePuschEnd");
            NS_TEST_EXPECT_MSG_EQ(
                mpdcchDecoded,
                1u,
                tc.label << ": Scheduler-valid DL MPDCCH [29,33) must decode without overrun");
            NS_TEST_EXPECT_MSG_EQ(pdschDecoded,
                                  1u,
                                  tc.label << ": Following DL PDSCH [35,43) must decode cleanly");
        }
    }

    /**
     * @brief Sub-test 4: Verify Rel-17 NTN >256 ms segmented UL PUSCH busy window accounts for
     *        re-sync gap duration (blocking segment 2 past T + reps) and verify SetRnti(0)
     *        cancellation trims pending PUSCH/PRACH busy windows so BSR/CQI does not deadlock.
     */
    void VerifyNtnSegmentedPuschAndCancelCleanup()
    {
        // 4a. GEO NTN 280-rep UL PUSCH with maxUlContTxDurationMs=256 and ulResyncGapMs=8:
        //     total span is 288 ms (segment 1: 256 ms, gap: 8 ms, segment 2: 24 ms).
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            bool sentOk = false;
            bool bsrSeg1 = true;
            bool cqiSeg2PastReps = true;
            bool bsrAfterSeg2 = false;
            uint64_t resyncGaps = 0;

            {
                EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1), true);
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                // GEO regenerative zenith one-way delay ~119.37 ms; dataStartAbsSf=145 gives
                // causal txStartTime ~25.63 ms, T + 280 = ~305.63 ms, T + 288 = ~313.63 ms.
                EmtcSchedulingGrant ulGrant = rig.MakeUlGrant(145, 280, 0);
                ulGrant.ceMode = EmtcCeMode::CE_MODE_B;
                Simulator::Schedule(MilliSeconds(20), [&]() {
                    auto burst = CreateObject<PacketBurst>();
                    burst->AddPacket(Create<Packet>(ulGrant.tbsBytes));
                    sentOk = rig.uePhy->SendUlData(ulGrant, burst);
                });

                Simulator::Schedule(MilliSeconds(100), [&]() {
                    bsrSeg1 =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });
                Simulator::Schedule(MilliSeconds(308), [&]() {
                    cqiSeg2PastReps =
                        rig.uePhy->SendUlControl(MakeCqi(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });
                Simulator::Schedule(MilliSeconds(315), [&]() {
                    bsrAfterSeg2 =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                Simulator::Stop(MilliSeconds(325));
                Simulator::Run();
                resyncGaps = rig.uePhy->GetUlResyncGapCount();
            }

            const UlOverlapSummary sum = AnalyzeUlWindows(ulWindows);
            NS_TEST_EXPECT_MSG_EQ(sentOk, true, "4a: 280-rep GEO NTN PUSCH scheduled causally");
            NS_TEST_EXPECT_MSG_EQ(resyncGaps, 1u, "4a: Exactly 1 Rel-17 256 ms re-sync gap inserted");
            NS_TEST_EXPECT_MSG_EQ(bsrSeg1,
                                  false,
                                  "4a: Unscheduled BSR during PUSCH segment 1 must defer");
            NS_TEST_EXPECT_MSG_EQ(
                cqiSeg2PastReps,
                false,
                "4a: Unscheduled CQI during segment 2 past T+reps (in gap-extended span) must defer");
            NS_TEST_EXPECT_MSG_EQ(bsrAfterSeg2,
                                  true,
                                  "4a: Unscheduled BSR after segmented PUSCH end must succeed");
            NS_TEST_EXPECT_MSG_EQ(sum.puschCount, 280u, "4a: All 280 PUSCH subframes transmitted");
            NS_TEST_EXPECT_MSG_EQ(sum.pucchCount, 1u, "4a: Only post-PUSCH PUCCH transmitted");
            NS_TEST_EXPECT_MSG_EQ(sum.maxConcurrent,
                                  1u,
                                  "4a: Zero simultaneous UL overlap on segmented NTN PUSCH");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(sum.peakTxPowerDbm,
                                        kMaxClass3PowerDbm + 1e-3,
                                        "4a: Peak UE UL TX power <= 23 dBm");
        }

        // 4b. Cancelling active 32-rep PUSCH and 32-rep PRACH via SetRnti(0) trims busy windows so
        //     subsequent unscheduled BSR is not deadlocked for the cancelled duration.
        for (int mode = 0; mode < 2; ++mode)
        {
            const char* label = (mode == 0) ? "4b-PUSCH" : "4b-PRACH";
            std::vector<CapturedUlTxWindow> ulWindows;
            bool bsrAfterCancel = false;

            {
                EmtcPhyLoopbackRig rig(EmtcDuplexMode::HD_FDD, MilliSeconds(1));
                UlTxTraceGuard ulTrace(rig.ulCh, &ulWindows);

                if (mode == 0)
                {
                    EmtcSchedulingGrant ulGrant = rig.MakeUlGrant(10, 32, 0);
                    ulGrant.ceMode = EmtcCeMode::CE_MODE_B;
                    Simulator::Schedule(MilliSeconds(10), [phy = rig.uePhy, ulGrant]() {
                        auto burst = CreateObject<PacketBurst>();
                        burst->AddPacket(Create<Packet>(ulGrant.tbsBytes));
                        phy->SendUlData(ulGrant, burst);
                    });
                }
                else
                {
                    Simulator::Schedule(MilliSeconds(10), [phy = rig.uePhy]() {
                        phy->SendPrachPreamble(MakePrach(1, 10, 32, EmtcCeLevel::CE_LEVEL_3), 0);
                    });
                }

                Simulator::Schedule(MilliSeconds(12) + MicroSeconds(500), [&]() {
                    rig.uePhy->SetRnti(0);
                    rig.uePhy->SetRnti(kRnti);
                });
                Simulator::Schedule(MilliSeconds(15), [&]() {
                    bsrAfterCancel =
                        rig.uePhy->SendUlControl(MakeBsr(kRnti), 0, 1, EmtcCeMode::CE_MODE_A);
                });

                Simulator::Stop(MilliSeconds(20));
                Simulator::Run();
            }

            const UlOverlapSummary sum = AnalyzeUlWindows(ulWindows);
            NS_TEST_EXPECT_MSG_EQ(
                bsrAfterCancel,
                true,
                label << ": Unscheduled BSR must succeed promptly after SetRnti(0) cancels UL TX");
            NS_TEST_EXPECT_MSG_EQ(sum.pucchCount,
                                  1u,
                                  label << ": Post-cancel UL_PUCCH BSR transmitted on air");
            NS_TEST_EXPECT_MSG_EQ(sum.maxConcurrent, 1u, label << ": Zero UL overlap");
        }
    }

    /**
     * @brief Sub-test 5: End-to-end HD-FDD MAC+PHY+Scheduler verification in both TN (CE Mode A
     *        and CE Mode B via 4-step RACH) and NTN LEO-600 Transparent (d ~ 5 ms):
     *        RACH-phase-aligned SendPeriodicBsrAndCqi firing at exact S + d AND
     *        NotifyUlDataQueued firing mid rep-0 [S + d, S + 1 + d) must defer without causing
     *        self-inflicted HD-FDD conflict drops or TB loss (maxHarqRetx = 0).
     */
    void VerifyE2eRachPhaseAlignedPeriodicAndTriggeredBsrOverAuthorizedDlPdsch()
    {
        // 5a. TN HD-FDD CE Mode A (1-rep PDSCH) and CE Mode B (4-rep PDSCH, 4-rep PUCCH)
        //     with ConstantSpeedPropagationDelayModel.
        struct TnE2eCase
        {
            const char* label;
            EmtcCeLevel ceLevel;
            uint16_t fixedReps;
            uint64_t mpdcchOffset; ///< pdschStart - mpdcchStart = mpdcchReps + 1
            int64_t seed;
        };

        const std::array<TnE2eCase, 2> tnCases = {{
            {"5a-ModeA", EmtcCeLevel::CE_LEVEL_0, 1, 2, 9500},
            {"5a-ModeB", EmtcCeLevel::CE_LEVEL_2, 4, 3, 9550},
        }};

        for (const auto& tc : tnCases)
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            bool rachSucceeded = false;
            uint32_t dlRxCount = 0;
            uint32_t ulRxCount = 0;
            uint64_t hdDrops = 0;

            {
                struct TnCellGuard
                {
                    NodeContainer enbNodes;
                    NodeContainer ueNodes;
                    NetDeviceContainer enbDevs;
                    NetDeviceContainer ueDevs;
                    Ptr<MultiModelSpectrumChannel> dlCh;
                    Ptr<MultiModelSpectrumChannel> ulCh;
                    Ptr<EmtcHelper> helper;
                    Callback<void, uint64_t, bool, uint16_t, uint8_t, uint32_t, double> rachCb;
                    Callback<void, Ptr<SpectrumSignalParameters>> ulTxCb;

                    ~TnCellGuard()
                    {
                        if (ueDevs.GetN() > 0 && !rachCb.IsNull())
                        {
                            auto ue = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                            if (ue && ue->GetRrc())
                            {
                                ue->GetRrc()->TraceDisconnectWithoutContext("RachComplete", rachCb);
                            }
                        }
                        if (ulCh && !ulTxCb.IsNull())
                        {
                            ulCh->TraceDisconnectWithoutContext("TxSigParams", ulTxCb);
                        }
                        for (uint32_t i = 0; i < enbDevs.GetN(); ++i)
                        {
                            enbDevs.Get(i)->Dispose();
                        }
                        for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
                        {
                            ueDevs.Get(i)->Dispose();
                        }
                        if (dlCh)
                        {
                            dlCh->Dispose();
                            dlCh = nullptr;
                        }
                        if (ulCh)
                        {
                            ulCh->Dispose();
                            ulCh = nullptr;
                        }
                        helper = nullptr;
                        enbDevs = NetDeviceContainer();
                        ueDevs = NetDeviceContainer();
                        enbNodes = NodeContainer();
                        ueNodes = NodeContainer();
                        Simulator::Destroy();
                    }
                } cell;

                cell.enbNodes.Create(1);
                cell.ueNodes.Create(1);

                MobilityHelper mob;
                Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                pos->Add(Vector(0.0, 0.0, 25.0));
                pos->Add(Vector(300.0, 0.0, 1.5));
                mob.SetPositionAllocator(pos);
                mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                mob.Install(cell.enbNodes);
                mob.Install(cell.ueNodes);

                Ptr<MobilityModel> enbMob = cell.enbNodes.Get(0)->GetObject<MobilityModel>();
                Ptr<MobilityModel> ueMob = cell.ueNodes.Get(0)->GetObject<MobilityModel>();

                auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
                const Time propDelay = delayModel->GetDelay(enbMob, ueMob);

                cell.dlCh = CreateObject<MultiModelSpectrumChannel>();
                auto dlLoss = CreateObject<MatrixPropagationLossModel>();
                dlLoss->SetDefaultLoss(95.0);
                dlLoss->SetLoss(enbMob, ueMob, 95.0, true);
                cell.dlCh->AddPropagationLossModel(dlLoss);
                cell.dlCh->SetPropagationDelayModel(delayModel);

                cell.ulCh = CreateObject<MultiModelSpectrumChannel>();
                auto ulLoss = CreateObject<MatrixPropagationLossModel>();
                ulLoss->SetDefaultLoss(95.0);
                ulLoss->SetLoss(enbMob, ueMob, 95.0, true);
                cell.ulCh->AddPropagationLossModel(ulLoss);
                cell.ulCh->SetPropagationDelayModel(
                    CreateObject<ConstantSpeedPropagationDelayModel>());

                cell.ulTxCb = MakeBoundCallback(
                    &EmtcUnscheduledPucchDlPdschAndUlOverlapTestCase::OnUlTx,
                    &ulWindows);
                cell.ulCh->TraceConnectWithoutContext("TxSigParams", cell.ulTxCb);

                cell.helper = CreateObject<EmtcHelper>();
                cell.helper->SetCarrierConfiguration(EmtcPhyLoopbackRig::kDlFreqHz,
                                                     EmtcPhyLoopbackRig::kUlFreqHz,
                                                     EmtcPhyLoopbackRig::kSystemPrbs);
                cell.helper->SetSchedulerType("ns3::EmtcRrScheduler");
                cell.helper->SetChannels(cell.dlCh, cell.ulCh);
                cell.helper->SetEnbAntennaGainDbi(0.0);
                cell.helper->SetUeAntennaGainDbi(0.0);
                cell.helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);
                // maxHarqRetx = 0 ensures any self-inflicted HD-FDD PDSCH drop causes TB loss.
                cell.helper->SetHarqConfiguration(8, 0, true);

                cell.enbDevs = cell.helper->InstallEnbDevice(cell.enbNodes);
                cell.ueDevs = cell.helper->InstallUeDevice(cell.ueNodes);
                cell.helper->AssignStreams(cell.enbDevs, tc.seed);
                cell.helper->AssignStreams(cell.ueDevs, tc.seed + 25);

                auto enbDev = DynamicCast<EmtcEnbNetDevice>(cell.enbDevs.Get(0));
                auto ueDev = DynamicCast<EmtcUeNetDevice>(cell.ueDevs.Get(0));
                enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(100.0));
                ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(40)));

                ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &dlRxCount));
                enbDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/, uint16_t /*rnti*/) { ++(*cnt); },
                    &ulRxCount));

                cell.rachCb = MakeBoundCallback(
                    +[](bool* okOut,
                        Ptr<EmtcEnbNetDevice> enb,
                        Ptr<EmtcUeNetDevice> ue,
                        Time dlDelay,
                        uint16_t reps,
                        uint64_t mpdcchOffset,
                        uint64_t /*imsi*/,
                        bool success,
                        uint16_t rnti,
                        uint8_t /*ceLevel*/,
                        uint32_t /*attempts*/,
                        double /*delayMs*/) {
                        if (!success || rnti == 0)
                        {
                            return;
                        }
                        *okOut = true;
                        enb->GetMac()->SetUeLinkAdaptationOverride(rnti, uint8_t{0}, reps);

                        const Time now = Simulator::Now();
                        const uint64_t connSf =
                            static_cast<uint64_t>(std::llround((now - dlDelay).GetSeconds() * 1e3));

                        // Packet #1: PDSCH starts at S1 = connSf + 40, arriving at exact
                        // S1 + d = now + 40 ms when SendPeriodicBsrAndCqi fires.
                        const uint64_t s1 = connSf + 40;
                        const Time enq1 = MilliSeconds(s1 - mpdcchOffset) - MicroSeconds(500);
                        Simulator::Schedule(enq1 - now, [enb, rnti]() {
                            enb->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(8));
                        });

                        // Packet #2: PDSCH starts at S2 = connSf + 95; trigger NotifyUlDataQueued
                        // mid rep-0 at S2 + 0.5 ms + d while rep-0 EndRx has not yet fired.
                        const uint64_t s2 = connSf + 95;
                        const Time enq2 = MilliSeconds(s2 - mpdcchOffset) - MicroSeconds(500);
                        const Time ulTrig = MilliSeconds(s2) + dlDelay + MicroSeconds(500);
                        Simulator::Schedule(enq2 - now, [enb, rnti]() {
                            enb->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(8));
                        });
                        Simulator::Schedule(ulTrig - now, [ue]() {
                            ue->GetRrc()->SendUlData(Create<Packet>(8));
                        });
                    },
                    &rachSucceeded,
                    enbDev,
                    ueDev,
                    propDelay,
                    tc.fixedReps,
                    tc.mpdcchOffset);
                ueDev->GetRrc()->TraceConnectWithoutContext("RachComplete", cell.rachCb);

                cell.helper->AttachViaRach(cell.ueDevs,
                                           enbDev,
                                           MilliSeconds(20),
                                           Seconds(0.0),
                                           tc.ceLevel);

                Simulator::Stop(MilliSeconds(400));
                Simulator::Run();
                hdDrops = ueDev->GetPhy()->GetHdFddConflictDropCount();
            }

            const UlOverlapSummary sum = AnalyzeUlWindows(ulWindows);
            NS_TEST_EXPECT_MSG_EQ(rachSucceeded, true, tc.label << ": 4-step RACH must succeed");
            NS_TEST_EXPECT_MSG_EQ(hdDrops,
                                  0u,
                                  tc.label << ": Zero HD-FDD conflict drops on RACH-aligned "
                                              "periodic BSR/CQI and mid-rep-0 NotifyUlDataQueued");
            NS_TEST_EXPECT_MSG_EQ(dlRxCount,
                                  2u,
                                  tc.label << ": Both DL TBs must decode on first attempt "
                                              "(maxHarqRetx=0)");
            NS_TEST_EXPECT_MSG_EQ(ulRxCount,
                                  1u,
                                  tc.label << ": Triggered UL packet must subsequently deliver");
            NS_TEST_EXPECT_MSG_EQ(sum.maxConcurrent,
                                  1u,
                                  tc.label << ": Zero simultaneous UL overlaps");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(sum.peakTxPowerDbm,
                                        kMaxClass3PowerDbm + 1e-3,
                                        tc.label << ": Peak UE UL TX power <= 23 dBm");
        }

        // 5b. NTN LEO-600 Transparent HD-FDD (d ~ 5.0 ms service + feeder delay, maxHarqRetx = 0):
        //     verifies m_authorizedDlGrants protection converts eNB subframe S to UE-local S + d.
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            bool rachSucceeded = false;
            Time observedOneWayDelay = Seconds(0.0);
            uint32_t dlRxCount = 0;
            uint32_t ulRxCount = 0;
            uint64_t hdDrops = 0;

            {
                struct NtnCellGuard
                {
                    NodeContainer satNodes;
                    NodeContainer ueNodes;
                    NetDeviceContainer satDevs;
                    NetDeviceContainer ueDevs;
                    Ptr<MultiModelSpectrumChannel> dlCh;
                    Ptr<MultiModelSpectrumChannel> ulCh;
                    Ptr<EmtcHelper> helper;
                    Ptr<EmtcNtnHelper> ntnHelper;
                    Ptr<EmtcNtnModel> ntnModel;
                    Callback<void, uint64_t, bool, uint16_t, uint8_t, uint32_t, double> rachCb;
                    Callback<void, Ptr<SpectrumSignalParameters>> ulTxCb;

                    ~NtnCellGuard()
                    {
                        if (ueDevs.GetN() > 0 && !rachCb.IsNull())
                        {
                            auto ue = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(0));
                            if (ue && ue->GetRrc())
                            {
                                ue->GetRrc()->TraceDisconnectWithoutContext("RachComplete", rachCb);
                            }
                        }
                        if (ulCh && !ulTxCb.IsNull())
                        {
                            ulCh->TraceDisconnectWithoutContext("TxSigParams", ulTxCb);
                        }
                        for (uint32_t i = 0; i < satDevs.GetN(); ++i)
                        {
                            satDevs.Get(i)->Dispose();
                        }
                        for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
                        {
                            ueDevs.Get(i)->Dispose();
                        }
                        if (dlCh)
                        {
                            dlCh->Dispose();
                            dlCh = nullptr;
                        }
                        if (ulCh)
                        {
                            ulCh->Dispose();
                            ulCh = nullptr;
                        }
                        ntnModel = nullptr;
                        ntnHelper = nullptr;
                        helper = nullptr;
                        satDevs = NetDeviceContainer();
                        ueDevs = NetDeviceContainer();
                        satNodes = NodeContainer();
                        ueNodes = NodeContainer();
                        Simulator::Destroy();
                    }
                } cell;

                cell.satNodes.Create(1);
                cell.ueNodes.Create(1);

                EmtcNtnHelper::InstallLeoSatelliteMobility(cell.satNodes.Get(0),
                                                           600.0,
                                                           53.0,
                                                           0.0,
                                                           0.0,
                                                           false);
                EmtcNtnHelper::InstallGroundUeMobility(cell.ueNodes, 0.0, 0.0, 0.0);

                cell.helper = CreateObject<EmtcHelper>();
                cell.helper->SetSchedulerType("ns3::EmtcRrScheduler");
                cell.helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);

                cell.ntnHelper = CreateObject<EmtcNtnHelper>();
                cell.ntnModel = cell.ntnHelper->ConfigureNtnSystem(cell.helper,
                                                                   EmtcNtnScenario::NTN_RURAL,
                                                                   EmtcNtnOrbitType::LEO_600,
                                                                   EmtcNtnPayloadType::TRANSPARENT,
                                                                   2.0e9,
                                                                   1.98e9,
                                                                   25,
                                                                   false);
                cell.ntnModel->SetPreCompensationEnabled(true);
                cell.ntnModel->SetAttribute("GnssPositionErrorStdMeters", DoubleValue(0.0));
                cell.ntnModel->SetAttribute("GnssVelocityErrorStdMps", DoubleValue(0.0));
                cell.ntnModel->SetAttribute("OscillatorAccuracyPpm", DoubleValue(0.0));
                cell.ntnModel->AssignStreams(9600);

                // Replace stochastic LOS/NLOS loss with deterministic LOS pathloss while keeping
                // real speed-of-light service link delay + 3 ms transparent feeder delay (d ~ 5 ms).
                Ptr<MobilityModel> satMob = cell.satNodes.Get(0)->GetObject<MobilityModel>();
                Ptr<MobilityModel> ueMob = cell.ueNodes.Get(0)->GetObject<MobilityModel>();
                cell.dlCh = CreateObject<MultiModelSpectrumChannel>();
                auto dlLoss = CreateObject<MatrixPropagationLossModel>();
                dlLoss->SetDefaultLoss(130.0);
                dlLoss->SetLoss(satMob, ueMob, 130.0, true);
                cell.dlCh->AddPropagationLossModel(dlLoss);
                cell.dlCh->SetPropagationDelayModel(
                    CreateObject<ConstantSpeedPropagationDelayModel>());

                cell.ulCh = CreateObject<MultiModelSpectrumChannel>();
                auto ulLoss = CreateObject<MatrixPropagationLossModel>();
                ulLoss->SetDefaultLoss(130.0);
                ulLoss->SetLoss(satMob, ueMob, 130.0, true);
                cell.ulCh->AddPropagationLossModel(ulLoss);
                cell.ulCh->SetPropagationDelayModel(
                    CreateObject<ConstantSpeedPropagationDelayModel>());

                cell.helper->SetChannels(cell.dlCh, cell.ulCh);
                cell.helper->SetHarqConfiguration(8, 0, true);

                cell.satDevs = cell.helper->InstallEnbDevice(cell.satNodes);
                cell.ueDevs = cell.helper->InstallUeDevice(cell.ueNodes);
                cell.helper->AssignStreams(cell.satDevs, 9620);
                cell.helper->AssignStreams(cell.ueDevs, 9640);

                auto satDev = DynamicCast<EmtcEnbNetDevice>(cell.satDevs.Get(0));
                auto ueDev = DynamicCast<EmtcUeNetDevice>(cell.ueDevs.Get(0));
                satDev->GetPhy()->SetSibBroadcastInterval(Seconds(100.0));
                ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(50)));

                cell.ulTxCb = MakeBoundCallback(
                    &EmtcUnscheduledPucchDlPdschAndUlOverlapTestCase::OnUlTx,
                    &ulWindows);
                cell.ulCh->TraceConnectWithoutContext("TxSigParams", cell.ulTxCb);

                ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &dlRxCount));
                satDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/, uint16_t /*rnti*/) { ++(*cnt); },
                    &ulRxCount));

                cell.rachCb = MakeBoundCallback(
                    +[](bool* okOut,
                        Time* delayOut,
                        Ptr<EmtcEnbNetDevice> sat,
                        Ptr<EmtcUeNetDevice> ue,
                        uint64_t /*imsi*/,
                        bool success,
                        uint16_t rnti,
                        uint8_t /*ceLevel*/,
                        uint32_t /*attempts*/,
                        double /*delayMs*/) {
                        if (!success || rnti == 0)
                        {
                            return;
                        }
                        *okOut = true;
                        sat->GetMac()->SetUeLinkAdaptationOverride(rnti, uint8_t{0}, uint16_t{1});

                        const Time now = Simulator::Now();
                        const Time oneWay = ue->GetPhy()->GetCurrentNtnLinkState().totalOneWayDelay;
                        *delayOut = oneWay;
                        const uint64_t connSf =
                            static_cast<uint64_t>(std::llround((now - oneWay).GetSeconds() * 1e3));

                        // Packet #1: PDSCH at eNB sf S1 = connSf + 50 -> UE arrival at exact
                        // S1 + d = now + 50 ms when SendPeriodicBsrAndCqi fires.
                        const uint64_t s1 = connSf + 50;
                        const Time enq1 = MilliSeconds(s1 - 2) - MicroSeconds(500);
                        Simulator::Schedule(enq1 - now, [sat, rnti]() {
                            sat->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(8));
                        });

                        // Packet #2: PDSCH at eNB sf S2 = connSf + 120 -> NotifyUlDataQueued
                        // mid rep-0 at S2 + d + 0.5 ms.
                        const uint64_t s2 = connSf + 120;
                        const Time enq2 = MilliSeconds(s2 - 2) - MicroSeconds(500);
                        const Time ulTrig = MilliSeconds(s2) + oneWay + MicroSeconds(500);
                        Simulator::Schedule(enq2 - now, [sat, rnti]() {
                            sat->GetRrc()->SendDlDataToRnti(rnti, Create<Packet>(8));
                        });
                        Simulator::Schedule(ulTrig - now, [ue]() {
                            ue->GetRrc()->SendUlData(Create<Packet>(8));
                        });
                    },
                    &rachSucceeded,
                    &observedOneWayDelay,
                    satDev,
                    ueDev);
                ueDev->GetRrc()->TraceConnectWithoutContext("RachComplete", cell.rachCb);

                // Start RACH after initial t=0 SIB31 arrives at UE (~6 ms).
                cell.helper->AttachViaRach(cell.ueDevs,
                                           satDev,
                                           MilliSeconds(20),
                                           Seconds(0.0),
                                           EmtcCeLevel::CE_LEVEL_0);

                Simulator::Stop(MilliSeconds(450));
                Simulator::Run();
                hdDrops = ueDev->GetPhy()->GetHdFddConflictDropCount();
            }

            const UlOverlapSummary sum = AnalyzeUlWindows(ulWindows);
            NS_TEST_EXPECT_MSG_EQ(rachSucceeded, true, "5b-NTN: LEO-600 4-step RACH must succeed");
            NS_TEST_EXPECT_MSG_GT(observedOneWayDelay,
                                  MilliSeconds(4),
                                  "5b-NTN: Transparent LEO-600 one-way delay d must exceed 4 ms");
            NS_TEST_EXPECT_MSG_EQ(hdDrops,
                                  0u,
                                  "5b-NTN: Zero HD-FDD conflict drops at UE-local S + d");
            NS_TEST_EXPECT_MSG_EQ(dlRxCount,
                                  2u,
                                  "5b-NTN: Both DL TBs must decode on first attempt (maxHarqRetx=0)");
            NS_TEST_EXPECT_MSG_EQ(ulRxCount,
                                  1u,
                                  "5b-NTN: Triggered UL packet must subsequently deliver");
            NS_TEST_EXPECT_MSG_EQ(sum.maxConcurrent,
                                  1u,
                                  "5b-NTN: Zero simultaneous UL overlaps");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(sum.peakTxPowerDbm,
                                        kMaxClass3PowerDbm + 1e-3,
                                        "5b-NTN: Peak UE UL TX power <= 23 dBm");
        }
    }

    /**
     * @brief Sub-test 6: End-to-end HD-FDD CE Mode B cell (both CE2 4-rep and CE3 8-rep PUCCH)
     *        with an active 32-rep UL PUSCH during which SendPeriodicBsrAndCqi and
     *        NotifyUlDataQueued (near PUSCH end) both fire, immediately followed by a
     *        scheduler-valid DL MPDCCH/PDSCH at uePuschEnd + 2 (maxHarqRetx = 0).
     */
    void VerifyE2eActiveModeBPuschZeroUlOverlapAndNoDlClobber()
    {
        struct ModeBE2eCase
        {
            const char* label;
            EmtcCeLevel ceLevel;
            int64_t seed;
        };

        const std::array<ModeBE2eCase, 2> cases = {{
            {"6a-CE2-4repPucch", EmtcCeLevel::CE_LEVEL_2, 9700},
            {"6b-CE3-8repPucch", EmtcCeLevel::CE_LEVEL_3, 9750},
        }};

        for (const auto& tc : cases)
        {
            std::vector<CapturedUlTxWindow> ulWindows;
            uint32_t ulGrantsObserved = 0;
            uint32_t dlGrantsObserved = 0;
            uint64_t firstPuschEndSf = 0;
            uint64_t firstDlMpdcchSf = 0;
            uint32_t dlRxCount = 0;
            uint32_t ulRxCount = 0;
            uint64_t hdDrops = 0;

            {
                struct ModeBCellGuard
                {
                    NodeContainer enbNodes;
                    NodeContainer ueNodes;
                    NetDeviceContainer enbDevs;
                    NetDeviceContainer ueDevs;
                    Ptr<MultiModelSpectrumChannel> dlCh;
                    Ptr<MultiModelSpectrumChannel> ulCh;
                    Ptr<EmtcHelper> helper;
                    Callback<void, uint64_t, uint16_t, bool, uint8_t, uint16_t, uint16_t, uint8_t>
                        schedCb;
                    Callback<void, Ptr<SpectrumSignalParameters>> ulTxCb;

                    ~ModeBCellGuard()
                    {
                        if (enbDevs.GetN() > 0 && !schedCb.IsNull())
                        {
                            auto enb = DynamicCast<EmtcEnbNetDevice>(enbDevs.Get(0));
                            if (enb && enb->GetMac())
                            {
                                enb->GetMac()->TraceDisconnectWithoutContext("Scheduling", schedCb);
                            }
                        }
                        if (ulCh && !ulTxCb.IsNull())
                        {
                            ulCh->TraceDisconnectWithoutContext("TxSigParams", ulTxCb);
                        }
                        for (uint32_t i = 0; i < enbDevs.GetN(); ++i)
                        {
                            enbDevs.Get(i)->Dispose();
                        }
                        for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
                        {
                            ueDevs.Get(i)->Dispose();
                        }
                        if (dlCh)
                        {
                            dlCh->Dispose();
                            dlCh = nullptr;
                        }
                        if (ulCh)
                        {
                            ulCh->Dispose();
                            ulCh = nullptr;
                        }
                        helper = nullptr;
                        enbDevs = NetDeviceContainer();
                        ueDevs = NetDeviceContainer();
                        enbNodes = NodeContainer();
                        ueNodes = NodeContainer();
                        Simulator::Destroy();
                    }
                } cell;

                cell.enbNodes.Create(1);
                cell.ueNodes.Create(1);

                MobilityHelper mob;
                Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
                pos->Add(Vector(0.0, 0.0, 25.0));
                pos->Add(Vector(100.0, 0.0, 1.5));
                mob.SetPositionAllocator(pos);
                mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
                mob.Install(cell.enbNodes);
                mob.Install(cell.ueNodes);

                Ptr<MobilityModel> enbMob = cell.enbNodes.Get(0)->GetObject<MobilityModel>();
                Ptr<MobilityModel> ueMob = cell.ueNodes.Get(0)->GetObject<MobilityModel>();

                cell.dlCh = CreateObject<MultiModelSpectrumChannel>();
                auto dlLoss = CreateObject<MatrixPropagationLossModel>();
                dlLoss->SetDefaultLoss(100.0);
                dlLoss->SetLoss(enbMob, ueMob, 100.0, true);
                cell.dlCh->AddPropagationLossModel(dlLoss);

                cell.ulCh = CreateObject<MultiModelSpectrumChannel>();
                auto ulLoss = CreateObject<MatrixPropagationLossModel>();
                ulLoss->SetDefaultLoss(100.0);
                ulLoss->SetLoss(enbMob, ueMob, 100.0, true);
                cell.ulCh->AddPropagationLossModel(ulLoss);

                cell.ulTxCb = MakeBoundCallback(
                    &EmtcUnscheduledPucchDlPdschAndUlOverlapTestCase::OnUlTx,
                    &ulWindows);
                cell.ulCh->TraceConnectWithoutContext("TxSigParams", cell.ulTxCb);

                cell.helper = CreateObject<EmtcHelper>();
                cell.helper->SetCarrierConfiguration(EmtcPhyLoopbackRig::kDlFreqHz,
                                                     EmtcPhyLoopbackRig::kUlFreqHz,
                                                     EmtcPhyLoopbackRig::kSystemPrbs);
                cell.helper->SetSchedulerType("ns3::EmtcRrScheduler");
                cell.helper->SetChannels(cell.dlCh, cell.ulCh);
                cell.helper->SetEnbAntennaGainDbi(0.0);
                cell.helper->SetUeAntennaGainDbi(0.0);
                cell.helper->SetUeCapabilities(EmtcUeCategory::CAT_M1, EmtcDuplexMode::HD_FDD);
                // maxHarqRetx = 0 ensures any PUCCH overrun drop causes immediate DL TB loss.
                cell.helper->SetHarqConfiguration(2, 0, true);

                cell.enbDevs = cell.helper->InstallEnbDevice(cell.enbNodes);
                cell.ueDevs = cell.helper->InstallUeDevice(cell.ueNodes);
                cell.helper->AssignStreams(cell.enbDevs, tc.seed);
                cell.helper->AssignStreams(cell.ueDevs, tc.seed + 25);

                auto enbDev = DynamicCast<EmtcEnbNetDevice>(cell.enbDevs.Get(0));
                auto ueDev = DynamicCast<EmtcUeNetDevice>(cell.ueDevs.Get(0));
                enbDev->GetPhy()->SetSibBroadcastInterval(Seconds(100.0));
                ueDev->GetMac()->SetAttribute("BsrReportPeriod", TimeValue(MilliSeconds(20)));

                cell.helper->Attach(cell.ueDevs, enbDev, EmtcCeMode::CE_MODE_B, tc.ceLevel);
                const uint16_t rnti = ueDev->GetRrc()->GetRnti();
                // 32-rep PUSCH/PDSCH (16-rep MPDCCH) ensures periodic BSR/CQI (20 ms) fires mid-PUSCH.
                enbDev->GetMac()->SetUeLinkAdaptationOverride(rnti, uint8_t{0}, uint16_t{32});

                ueDev->GetRrc()->SetDlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/) { ++(*cnt); },
                    &dlRxCount));
                enbDev->GetRrc()->SetUlPacketRxCallback(MakeBoundCallback(
                    +[](uint32_t* cnt, Ptr<Packet> /*pkt*/, uint16_t /*rxRnti*/) { ++(*cnt); },
                    &ulRxCount));

                cell.schedCb = MakeBoundCallback(
                    +[](uint32_t* ulCnt,
                        uint32_t* dlCnt,
                        uint64_t* puschEndOut,
                        uint64_t* dlStartOut,
                        Ptr<EmtcEnbNetDevice> enb,
                        Ptr<EmtcUeNetDevice> ue,
                        uint16_t targetRnti,
                        uint64_t absSf,
                        uint16_t rxRnti,
                        bool isUl,
                        uint8_t /*mcs*/,
                        uint16_t /*tbsBytes*/,
                        uint16_t reps,
                        uint8_t /*harqId*/) {
                        if (rxRnti != targetRnti)
                        {
                            return;
                        }
                        if (isUl)
                        {
                            ++(*ulCnt);
                            if (*ulCnt == 1u)
                            {
                                // mpdcchReps = reps / 2 = 16; puschStart = absSf + 15 + 4 = absSf + 19;
                                // uePuschEnd = puschStart + reps - 1.
                                const uint16_t mpdcchReps =
                                    std::clamp<uint16_t>(static_cast<uint16_t>(reps / 2), 1, 64);
                                const uint64_t puschStart = absSf + mpdcchReps - 1 + 4;
                                const uint64_t puschEnd = puschStart + reps - 1;
                                *puschEndOut = puschEnd;

                                const Time now = Simulator::Now();
                                // Enqueue DL packet before puschEnd so scheduler picks exact
                                // uePuschEnd + 2 (1 ms HD-FDD UL->DL guard).
                                const Time dlEnqTime = MilliSeconds(puschEnd - 3);
                                Simulator::Schedule(dlEnqTime - now, [enb, targetRnti]() {
                                    enb->GetRrc()->SendDlDataToRnti(targetRnti, Create<Packet>(8));
                                });
                                // Fire NotifyUlDataQueued 2 ms before PUSCH completion so an
                                // unguarded 4-8 ms CE Mode B PUCCH would overrun uePuschEnd.
                                const Time ul2Time = MilliSeconds(puschEnd - 1);
                                Simulator::Schedule(ul2Time - now, [ue]() {
                                    ue->GetRrc()->SendUlData(Create<Packet>(8));
                                });
                            }
                        }
                        else
                        {
                            ++(*dlCnt);
                            if (*dlCnt == 1u)
                            {
                                *dlStartOut = absSf;
                            }
                        }
                    },
                    &ulGrantsObserved,
                    &dlGrantsObserved,
                    &firstPuschEndSf,
                    &firstDlMpdcchSf,
                    enbDev,
                    ueDev,
                    rnti);
                enbDev->GetMac()->TraceConnectWithoutContext("Scheduling", cell.schedCb);

                Simulator::Schedule(MilliSeconds(5), [ueDev]() {
                    ueDev->GetRrc()->SendUlData(Create<Packet>(8));
                });

                Simulator::Stop(MilliSeconds(350));
                Simulator::Run();
                hdDrops = ueDev->GetPhy()->GetHdFddConflictDropCount();
            }

            const UlOverlapSummary sum = AnalyzeUlWindows(ulWindows);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(ulGrantsObserved,
                                        2u,
                                        tc.label << ": Both UL packets must be scheduled");
            NS_TEST_EXPECT_MSG_EQ(dlGrantsObserved,
                                  1u,
                                  tc.label << ": Immediately following DL grant must be scheduled");
            NS_TEST_EXPECT_MSG_EQ(
                firstDlMpdcchSf,
                firstPuschEndSf + 2u,
                tc.label << ": Scheduler must place DL MPDCCH right after 1 ms HD-FDD guard");
            NS_TEST_EXPECT_MSG_EQ(
                sum.maxConcurrent,
                1u,
                tc.label << ": Zero simultaneous UL PUSCH+PUCCH transmissions");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                sum.peakTxPowerDbm,
                kMaxClass3PowerDbm + 1e-3,
                tc.label << ": Peak UE UL TX power must stay <= 23 dBm (Power Class 3)");
            NS_TEST_EXPECT_MSG_EQ(
                hdDrops,
                0u,
                tc.label << ": Zero HD-FDD conflict drops (no PUCCH overrun past uePuschEnd)");
            NS_TEST_EXPECT_MSG_EQ(
                dlRxCount,
                1u,
                tc.label << ": Following scheduler-valid DL packet must deliver on first attempt");
            NS_TEST_EXPECT_MSG_EQ(ulRxCount,
                                  2u,
                                  tc.label << ": Both UL packets must deliver cleanly");
        }
    }

    void DoRun() override
    {
        VerifyHdFddAuthorizedDlPdschProtectsExactStartAndMidRep0();
        VerifyActiveAndScheduledUlPuschAndPrachBlockUnscheduledPucch();
        VerifyPuschEndPucchDoesNotOverrunIntoNextSchedulerValidDl();
        VerifyNtnSegmentedPuschAndCancelCleanup();
        VerifyE2eRachPhaseAlignedPeriodicAndTriggeredBsrOverAuthorizedDlPdsch();
        VerifyE2eActiveModeBPuschZeroUlOverlapAndNoDlClobber();
    }
};

/**
 * @ingroup emtc-tests
 * @brief Main test suite for terrestrial (e)MTC functionality.
 */
class EmtcTestSuite : public TestSuite
{
  public:
    EmtcTestSuite()
        : TestSuite("emtc", Type::UNIT)
    {
        AddTestCase(new EmtcTbsUlMcsAndBlerAlignmentTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNarrowbandAndTbsTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcNarrowband1p4MhzTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcErrorModelRepetitionCombiningTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcRlcSegmentationReassemblyTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcPowerSavingPsmEdrxTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcRachCeLevelsAndCollisionTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcTnEndToEndUdpAndSchedulerTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcHdFddGuardAndUlDelaySlipTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcFdFddSimultaneousDlUlSchedulerTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcUlGrantMpdcchNarrowbandTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcRsrpPerReAndEnbTxPowerBudgetTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcSibBlerMpdcchGateAndDlCtrlHarqIsolationTestCase(),
                    TestCase::Duration::QUICK);
        AddTestCase(new EmtcPsmIdleRachAndOtaTauTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcCatM2SingleNarrowbandDlBlerTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcDlAccumulatorLeakAndHdFddBsrCqiTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcSimultaneousRachRarAndSchedulingTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcMsg3SinrAndModeBCqiPucchTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcCatM2CeModeBSingleNarrowbandTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new EmtcUnscheduledPucchDlPdschAndUlOverlapTestCase(),
                    TestCase::Duration::QUICK);
    }
};

static EmtcTestSuite g_emtcTestSuite; ///< Static registration
