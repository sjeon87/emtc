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
            sig->ctrlMsgList.push_back(dci);
        }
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
            uint32_t decodedMpdcchCount = 0;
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
                +[](uint32_t* count,
                    Ptr<EmtcControlMessage> /*msg*/,
                    double /*rsrp*/,
                    double /*sinr*/) { ++(*count); },
                &decodedMpdcchCount));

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

            auto recordDrops = [&](Time at, std::size_t idx) {
                Simulator::Schedule(at, [phy = rig.uePhy, &dropsAtCheckpoint, idx]() {
                    dropsAtCheckpoint[idx] = phy->GetHdFddConflictDropCount();
                });
            };

            // Probe 0: DL unicast at t=0 ms before any UL TX must NOT be falsely dropped.
            scheduleDl(MilliSeconds(0), EmtcSignalType::DL_PDSCH, 0, 0);
            recordDrops(MilliSeconds(2), 0);

            // Probe 1: Simultaneous UL [10, 11) and DL PDSCH [10, 11) -> conflict drop #1.
            scheduleUl(MilliSeconds(10), 10);
            scheduleDl(MilliSeconds(10), EmtcSignalType::DL_PDSCH, 10, 1);
            recordDrops(MilliSeconds(15), 1);

            // Probe 2: 0 ms UL->DL guard: UL [20, 21), DL PDSCH [21, 22) -> conflict drop #2.
            scheduleUl(MilliSeconds(20), 20);
            scheduleDl(MilliSeconds(21), EmtcSignalType::DL_PDSCH, 21, 2);
            recordDrops(MilliSeconds(25), 2);

            // Probe 3: 0 ms UL->DL guard on DL MPDCCH: UL [30, 31), DL MPDCCH [31, 32) -> drop #3.
            scheduleUl(MilliSeconds(30), 30);
            scheduleDl(MilliSeconds(31), EmtcSignalType::DL_MPDCCH, 31, 3);
            recordDrops(MilliSeconds(35), 3);

            // Probe 4: Partial 0.5 ms UL->DL guard: UL [40, 41), DL PDSCH [41.5, 42.5) -> drop #4.
            scheduleUl(MilliSeconds(40), 40);
            scheduleDl(MilliSeconds(41) + MicroSeconds(500), EmtcSignalType::DL_PDSCH, 41, 4);
            recordDrops(MilliSeconds(45), 4);

            // Probe 5: Exact 1.0 ms UL->DL guard: UL [50, 51), DL PDSCH [52, 53) -> accepted.
            scheduleUl(MilliSeconds(50), 50);
            scheduleDl(MilliSeconds(52), EmtcSignalType::DL_PDSCH, 52, 5);
            recordDrops(MilliSeconds(55), 5);

            // Probe 6: Multi-rep UL [60, 62), DL PDSCH [62, 63) (0 ms guard) -> conflict drop #5.
            scheduleUl(MilliSeconds(60), 60, 2);
            scheduleDl(MilliSeconds(62), EmtcSignalType::DL_PDSCH, 62, 6);
            recordDrops(MilliSeconds(65), 6);

            // Probe 7: Multi-rep UL [70, 72), DL PDSCH [73, 74) (1 ms guard) -> accepted.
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
            NS_TEST_EXPECT_MSG_EQ(decodedMpdcchCount,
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
            Simulator::Schedule(MilliSeconds(10), [phy = rig.uePhy, ul10]() {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(ul10.tbsBytes));
                phy->SendUlData(ul10, burst);
            });
            Simulator::Schedule(MilliSeconds(12),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 12, 1));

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
            Simulator::Schedule(MilliSeconds(10), [phy = rig.uePhy, ul10]() {
                auto burst = CreateObject<PacketBurst>();
                burst->AddPacket(Create<Packet>(ul10.tbsBytes));
                phy->SendUlData(ul10, burst);
            });
            Simulator::Schedule(MilliSeconds(10),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 10, 1));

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

            Simulator::Schedule(MilliSeconds(10),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 10, 0));
            Simulator::Schedule(MilliSeconds(20),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 20, 1));
            Simulator::Schedule(MilliSeconds(30) + MicroSeconds(20),
                                &EmtcSpectrumPhy::StartTx,
                                rig.enbDlSpec,
                                rig.MakeDlUnicastSignal(EmtcSignalType::DL_PDSCH, 30, 2));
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
    }
};

static EmtcTestSuite g_emtcTestSuite; ///< Static registration
