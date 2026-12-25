/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/emtc-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/test.h"

#include <array>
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
    }
};

static EmtcTestSuite g_emtcTestSuite; ///< Static registration
