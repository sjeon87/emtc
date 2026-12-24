/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-stats-calculator.h"

#include "ns3/log.h"

#include <iomanip>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcStatsCalculator");

NS_OBJECT_ENSURE_REGISTERED(EmtcStatsCalculator);

TypeId
EmtcStatsCalculator::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcStatsCalculator")
                            .SetParent<Object>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcStatsCalculator>();
    return tid;
}

EmtcStatsCalculator::EmtcStatsCalculator()
{
    NS_LOG_FUNCTION(this);
}

EmtcStatsCalculator::~EmtcStatsCalculator()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcStatsCalculator::ConnectTraces(Ptr<NetDevice> enbDevBase, const NetDeviceContainer& ueDevs)
{
    if (auto enb = DynamicCast<EmtcEnbNetDevice>(enbDevBase))
    {
        enb->GetPhy()->TraceConnectWithoutContext(
            "UlPhyRx",
            MakeCallback(&EmtcStatsCalculator::OnUlPhyRx, this));
        enb->GetMac()->TraceConnectWithoutContext(
            "Scheduling",
            MakeCallback(&EmtcStatsCalculator::OnScheduling, this));
    }

    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
    {
        if (auto ue = DynamicCast<EmtcUeNetDevice>(ueDevs.Get(i)))
        {
            ue->GetPhy()->TraceConnectWithoutContext(
                "DlPhyRx",
                MakeCallback(&EmtcStatsCalculator::OnDlPhyRx, this));
            ue->GetRrc()->TraceConnectWithoutContext(
                "RachComplete",
                MakeCallback(&EmtcStatsCalculator::OnRachComplete, this));
        }
    }
}

void
EmtcStatsCalculator::OnDlPhyRx(uint16_t cellId,
                               uint16_t rnti,
                               uint8_t mcs,
                               uint16_t reps,
                               double sinrDb,
                               double bler,
                               bool ok)
{
    (void)cellId;
    (void)rnti;
    (void)mcs;
    (void)bler;
    ++m_dlTbTotal;
    if (ok)
    {
        ++m_dlTbSuccess;
    }
    m_dlSinrSumDb += sinrDb;
    m_dlRepsSum += reps;
}

void
EmtcStatsCalculator::OnUlPhyRx(uint16_t cellId,
                               uint16_t rnti,
                               uint8_t mcs,
                               uint16_t reps,
                               double sinrDb,
                               double bler,
                               bool ok)
{
    (void)cellId;
    (void)rnti;
    (void)mcs;
    (void)bler;
    ++m_ulTbTotal;
    if (ok)
    {
        ++m_ulTbSuccess;
    }
    m_ulSinrSumDb += sinrDb;
    m_ulRepsSum += reps;
}

void
EmtcStatsCalculator::OnScheduling(uint64_t absSf,
                                  uint16_t rnti,
                                  bool isUl,
                                  uint8_t mcs,
                                  uint16_t tbsBytes,
                                  uint16_t reps,
                                  uint8_t harqId)
{
    (void)absSf;
    (void)rnti;
    (void)mcs;
    (void)tbsBytes;
    (void)reps;
    (void)harqId;
    if (isUl)
    {
        ++m_ulGrants;
    }
    else
    {
        ++m_dlGrants;
    }
}

void
EmtcStatsCalculator::OnRachComplete(uint64_t imsi,
                                    bool ok,
                                    uint16_t rnti,
                                    uint8_t ceLevel,
                                    uint32_t attempts,
                                    double delayMs)
{
    (void)imsi;
    (void)rnti;
    (void)ceLevel;
    (void)attempts;
    ++m_rachTotal;
    if (ok)
    {
        ++m_rachSuccess;
        m_rachDelaySumMs += delayMs;
    }
}

EmtcSimulationKpis
EmtcStatsCalculator::GetKpis() const
{
    EmtcSimulationKpis kpis;
    kpis.dlTbTotal = m_dlTbTotal;
    kpis.dlTbSuccess = m_dlTbSuccess;
    kpis.dlBler = (m_dlTbTotal > 0)
                      ? (1.0 - static_cast<double>(m_dlTbSuccess) / static_cast<double>(m_dlTbTotal))
                      : 0.0;
    kpis.dlMeanSinrDb =
        (m_dlTbTotal > 0) ? (m_dlSinrSumDb / static_cast<double>(m_dlTbTotal)) : 0.0;
    kpis.dlMeanRepetitions =
        (m_dlTbTotal > 0) ? (static_cast<double>(m_dlRepsSum) / static_cast<double>(m_dlTbTotal))
                          : 0.0;

    kpis.ulTbTotal = m_ulTbTotal;
    kpis.ulTbSuccess = m_ulTbSuccess;
    kpis.ulBler = (m_ulTbTotal > 0)
                      ? (1.0 - static_cast<double>(m_ulTbSuccess) / static_cast<double>(m_ulTbTotal))
                      : 0.0;
    kpis.ulMeanSinrDb =
        (m_ulTbTotal > 0) ? (m_ulSinrSumDb / static_cast<double>(m_ulTbTotal)) : 0.0;
    kpis.ulMeanRepetitions =
        (m_ulTbTotal > 0) ? (static_cast<double>(m_ulRepsSum) / static_cast<double>(m_ulTbTotal))
                          : 0.0;

    kpis.dlGrants = m_dlGrants;
    kpis.ulGrants = m_ulGrants;
    kpis.rachAttemptsCompleted = m_rachTotal;
    kpis.rachSuccesses = m_rachSuccess;
    kpis.rachMeanDelayMs =
        (m_rachSuccess > 0) ? (m_rachDelaySumMs / static_cast<double>(m_rachSuccess)) : 0.0;
    return kpis;
}

void
EmtcStatsCalculator::PrintSummary(std::ostream& os, const std::string& title) const
{
    EmtcSimulationKpis k = GetKpis();
    os << "=== " << title << " ===\n"
       << std::fixed << std::setprecision(2) << "  DL TBs: " << k.dlTbSuccess << "/" << k.dlTbTotal
       << " (BLER=" << k.dlBler * 100.0 << "%, meanSINR=" << k.dlMeanSinrDb
       << " dB, meanReps=" << k.dlMeanRepetitions << ", grants=" << k.dlGrants << ")\n"
       << "  UL TBs: " << k.ulTbSuccess << "/" << k.ulTbTotal << " (BLER=" << k.ulBler * 100.0
       << "%, meanSINR=" << k.ulMeanSinrDb << " dB, meanReps=" << k.ulMeanRepetitions
       << ", grants=" << k.ulGrants << ")\n";
    if (k.rachAttemptsCompleted > 0)
    {
        os << "  RACH:   " << k.rachSuccesses << "/" << k.rachAttemptsCompleted
           << " succeeded (meanAccessDelay=" << k.rachMeanDelayMs << " ms)\n";
    }
}

} // namespace ns3
