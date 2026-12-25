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

#include <array>
#include <cmath>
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
    }
};

static EmtcTestSuite g_emtcTestSuite; ///< Static registration
