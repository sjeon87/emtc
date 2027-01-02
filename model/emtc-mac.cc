/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-mac.h"

#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcMac");

NS_OBJECT_ENSURE_REGISTERED(EmtcEnbMac);
NS_OBJECT_ENSURE_REGISTERED(EmtcUeMac);

namespace
{

/**
 * @brief Compute effective Rel-17 NTN K_offset per 3GPP TS 36.213:
 *        K_offset = max(0, K_cell,offset - K_UE,offset).
 *
 * @param sib31 Active cell SIB31 NTN configuration.
 * @param kUeOffsetMs UE-specific K_UE,offset subtraction in ms.
 * @return Effective K_offset in ms (0 when NTN is disabled or K_UE,offset >= K_cell,offset).
 */
uint16_t
ComputeEffectiveKOffsetMs(const EmtcNtnSib31Config& sib31, uint16_t kUeOffsetMs)
{
    if (!sib31.ntnEnabled || sib31.kCellOffsetMs <= kUeOffsetMs)
    {
        return 0;
    }
    return static_cast<uint16_t>(sib31.kCellOffsetMs - kUeOffsetMs);
}

} // namespace

// =========================================================================
// EmtcEnbMac
// =========================================================================

TypeId
EmtcEnbMac::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::EmtcEnbMac")
            .SetParent<Object>()
            .SetGroupName("Emtc")
            .AddConstructor<EmtcEnbMac>()
            .AddAttribute("DefaultHarqProcesses",
                          "Default LTE eMTC HARQ process count per UE (1..10; CE Mode A: up to 10 "
                          "DL HD-FDD / 8 DL FD-FDD and UL, CE Mode B: 2)",
                          UintegerValue(8),
                          MakeUintegerAccessor(&EmtcEnbMac::m_defaultHarqProcesses),
                          MakeUintegerChecker<uint8_t>(1, EMTC_MAX_HARQ_PROCESSES))
            .AddAttribute("DefaultHarqMaxRetx",
                          "Default maximum HARQ retransmissions",
                          UintegerValue(3),
                          MakeUintegerAccessor(&EmtcEnbMac::m_defaultHarqMaxRetx),
                          MakeUintegerChecker<uint8_t>(0, 16))
            .AddTraceSource(
                "Scheduling",
                "Fired on every DL/UL grant (absSf, rnti, isUl, mcs, tbsBytes, reps, harqId)",
                MakeTraceSourceAccessor(&EmtcEnbMac::m_schedulingTrace),
                "ns3::TracedCallback::Uint64Uint16BoolUint8Uint16Uint16Uint8");
    return tid;
}

EmtcEnbMac::EmtcEnbMac()
    : m_scheduler(CreateObject<EmtcRrScheduler>())
{
    NS_LOG_FUNCTION(this);
    m_rachCeConfigs = EmtcCommon::GetDefaultRachCeConfigs(false);
}

EmtcEnbMac::~EmtcEnbMac()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcEnbMac::DoDispose()
{
    NS_LOG_FUNCTION(this);
    if (m_phy)
    {
        m_phy->SetSibBroadcastCallback(MakeNullCallback<void, uint64_t, uint16_t>());
    }
    m_phy = nullptr;
    m_scheduler = nullptr;
    m_ueSchedMap.clear();
    m_ueDlRlcMap.clear();
    m_ueUlRlcMap.clear();
    m_rntiToImsi.clear();
    m_ueKOffsetOverride.clear();
    m_pagingWindowRntis.clear();
    m_pendingRachUes.clear();
    m_pendingRarRequests.clear();
    m_pendingMsg4Requests.clear();
    m_rachCompleteCb.Nullify();
    Object::DoDispose();
}

void
EmtcEnbMac::SetPhy(Ptr<EmtcEnbPhy> phy)
{
    if (m_phy)
    {
        m_phy->SetSibBroadcastCallback(MakeNullCallback<void, uint64_t, uint16_t>());
    }
    m_phy = phy;
    if (m_phy)
    {
        m_phy->SetSubframeIndicationCallback(MakeCallback(&EmtcEnbMac::OnSubframeIndication, this));
        m_phy->SetUlDataRxWithSubframeCallback(MakeCallback(&EmtcEnbMac::OnUlDataRx, this));
        m_phy->SetUlCtrlRxCallback(MakeCallback(&EmtcEnbMac::OnUlCtrlRx, this));
        m_phy->SetSibBroadcastCallback(MakeCallback(&EmtcEnbMac::OnSibBroadcast, this));
        m_phy->SetRachCeConfigs(m_rachCeConfigs);
        if (m_scheduler)
        {
            const auto& sib31 = m_phy->GetSib31Config();
            m_scheduler->ConfigureCell(m_phy->GetSystemPrbs(),
                                       sib31.maxUlContTxDurationMs,
                                       sib31.ulResyncGapMs);
            SyncSibBroadcastReservations();
        }
    }
}

Ptr<EmtcEnbPhy>
EmtcEnbMac::GetPhy() const
{
    return m_phy;
}

void
EmtcEnbMac::SetScheduler(Ptr<EmtcScheduler> scheduler)
{
    m_scheduler = scheduler;
    if (m_scheduler && m_phy)
    {
        const auto& sib31 = m_phy->GetSib31Config();
        m_scheduler->ConfigureCell(m_phy->GetSystemPrbs(),
                                   sib31.maxUlContTxDurationMs,
                                   sib31.ulResyncGapMs);
        SyncSibBroadcastReservations();
    }
}

Ptr<EmtcScheduler>
EmtcEnbMac::GetScheduler() const
{
    return m_scheduler;
}

void
EmtcEnbMac::ConfigureHarqDefaults(uint8_t numProcesses, uint8_t maxRetx, bool feedbackEnabled)
{
    m_defaultHarqProcesses = std::clamp<uint8_t>(numProcesses, 1, EMTC_MAX_HARQ_PROCESSES);
    m_defaultHarqMaxRetx = maxRetx;
    m_defaultHarqFeedbackEnabled = feedbackEnabled;
}

uint8_t
EmtcEnbMac::GetDefaultHarqProcesses() const
{
    return m_defaultHarqProcesses;
}

uint8_t
EmtcEnbMac::GetDefaultHarqMaxRetx() const
{
    return m_defaultHarqMaxRetx;
}

bool
EmtcEnbMac::IsDefaultHarqFeedbackEnabled() const
{
    return m_defaultHarqFeedbackEnabled;
}

void
EmtcEnbMac::SetRachCeConfigs(const std::vector<EmtcRachCeLevelConfig>& configs)
{
    if (!configs.empty())
    {
        m_rachCeConfigs = configs;
        if (m_phy)
        {
            m_phy->SetRachCeConfigs(m_rachCeConfigs);
        }
    }
}

uint16_t
EmtcEnbMac::AllocateRnti()
{
    return m_nextRnti++;
}

void
EmtcEnbMac::RegisterUe(uint16_t rnti,
                       uint64_t imsi,
                       EmtcUeCategory cat,
                       EmtcDuplexMode duplex,
                       EmtcCeMode ceMode,
                       EmtcCeLevel ceLevel,
                       Ptr<EmtcRlc> dlRlc,
                       Ptr<EmtcRlc> ulRlc)
{
    NS_LOG_FUNCTION(this << rnti << imsi);

    EmtcSchedulerUeInfo info;
    info.rnti = rnti;
    info.ueCategory = cat;
    info.duplexMode = duplex;
    info.ceMode = ceMode;
    info.ceLevel = ceLevel;
    info.dlSinrDb = (ceMode == EmtcCeMode::CE_MODE_B) ? -8.0 : 12.0;
    info.ulSinrDb = (ceMode == EmtcCeMode::CE_MODE_B) ? -8.0 : 12.0;

    // 3GPP TS 36.212 Sec. 5.3.3.1.10 / TS 36.213 Sec. 7 & 8.0: cap DL and UL HARQ processes
    // separately (DL CE Mode A HD-FDD: up to 10, DL FD-FDD & UL CE Mode A: 8, CE Mode B: 2).
    const uint8_t maxDlHarq =
        EmtcCommon::GetMaxHarqProcesses(ceMode, duplex, EmtcDirection::DOWNLINK);
    const uint8_t maxUlHarq =
        EmtcCommon::GetMaxHarqProcesses(ceMode, duplex, EmtcDirection::UPLINK);
    uint8_t numDlHarq = std::clamp<uint8_t>(m_defaultHarqProcesses, 1, maxDlHarq);
    uint8_t numUlHarq = std::clamp<uint8_t>(m_defaultHarqProcesses, 1, maxUlHarq);
    bool fbEnabled = m_defaultHarqFeedbackEnabled;
    if (m_phy && m_phy->GetSib31Config().ntnEnabled)
    {
        const auto& sib31 = m_phy->GetSib31Config();
        uint16_t kUeOffset = 0;
        auto kIt = m_ueKOffsetOverride.find(rnti);
        if (kIt != m_ueKOffsetOverride.end())
        {
            kUeOffset = kIt->second;
        }
        info.kOffsetMs = ComputeEffectiveKOffsetMs(sib31, kUeOffset);
        info.oneWayPropDelayMs = sib31.commonTaSec * 500.0;
    }
    info.dlBufferBytes = dlRlc ? dlRlc->GetBufferBytes() : 0;

    auto dlHarq = CreateObject<EmtcHarqEntity>();
    dlHarq->Configure(numDlHarq, m_defaultHarqMaxRetx, fbEnabled);
    auto ulHarq = CreateObject<EmtcHarqEntity>();
    ulHarq->Configure(numUlHarq, m_defaultHarqMaxRetx, fbEnabled);

    info.dlHarq = dlHarq;
    info.ulHarq = ulHarq;

    m_ueSchedMap[rnti] = std::move(info);
    m_ueDlRlcMap[rnti] = dlRlc;
    m_ueUlRlcMap[rnti] = ulRlc;
    m_rntiToImsi[rnti] = imsi;
    m_pagingWindowRntis.erase(rnti);

    if (m_phy)
    {
        m_phy->RegisterUeUlHarq(rnti, ulHarq);
    }
}

void
EmtcEnbMac::UnregisterUe(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    m_ueSchedMap.erase(rnti);
    m_ueDlRlcMap.erase(rnti);
    m_ueUlRlcMap.erase(rnti);
    m_rntiToImsi.erase(rnti);
    m_ueKOffsetOverride.erase(rnti);
    m_pagingWindowRntis.erase(rnti);
    if (m_scheduler)
    {
        m_scheduler->RemoveUe(rnti);
    }
    if (m_phy)
    {
        m_phy->UnregisterUeUlHarq(rnti);
    }
}

void
EmtcEnbMac::SetUeDlReachability(uint16_t rnti, bool reachableForDl)
{
    auto it = m_ueSchedMap.find(rnti);
    if (it == m_ueSchedMap.end())
    {
        return;
    }

    if (!reachableForDl)
    {
        it->second.isReachableForDl = false;
        m_pagingWindowRntis.erase(rnti);
        return;
    }

    if (it->second.isReachableForDl)
    {
        return;
    }

    // 3GPP TS 36.331 Sec. 5.3.2 & 5.3.3: once a UE context has been marked unreachable for
    // PSM/eDRX sleep, keep the stale C-RNTI permanently unschedulable for unicast DL-SCH
    // (including pending DL HARQ retransmissions) until 4-step OTA RACH re-admission creates
    // a fresh connected context.
    auto rlcIt = m_ueDlRlcMap.find(rnti);
    const bool hasBufferedDl =
        (rlcIt != m_ueDlRlcMap.end() && rlcIt->second && rlcIt->second->GetBufferBytes() > 0);
    if (hasBufferedDl)
    {
        m_pagingWindowRntis.erase(rnti);
        auto imsiIt = m_rntiToImsi.find(rnti);
        if (imsiIt != m_rntiToImsi.end())
        {
            SendPaging(imsiIt->second, rnti);
        }
        return;
    }

    // Open PTW with an empty DL buffer: keep stale oldRnti unschedulable and trigger a single
    // OTA Paging automatically if MT DL data arrives while the PTW remains open.
    m_pagingWindowRntis.insert(rnti);
}

void
EmtcEnbMac::SetUeUlSyncStatus(uint16_t rnti, bool ulSynced)
{
    auto it = m_ueSchedMap.find(rnti);
    if (it != m_ueSchedMap.end())
    {
        it->second.isUlSynced = ulSynced;
    }
}

void
EmtcEnbMac::SetUeHarqFeedbackEnabled(uint16_t rnti, bool enabled)
{
    auto it = m_ueSchedMap.find(rnti);
    if (it != m_ueSchedMap.end())
    {
        if (it->second.dlHarq)
        {
            it->second.dlHarq->SetAllFeedbackEnabled(enabled);
        }
        if (it->second.ulHarq)
        {
            it->second.ulHarq->SetAllFeedbackEnabled(enabled);
        }
    }
}

void
EmtcEnbMac::SetUeLinkAdaptationOverride(uint16_t rnti,
                                        std::optional<uint8_t> fixedMcs,
                                        std::optional<uint16_t> fixedReps)
{
    auto it = m_ueSchedMap.find(rnti);
    if (it != m_ueSchedMap.end())
    {
        it->second.fixedMcs = fixedMcs;
        it->second.fixedReps = fixedReps;
    }
}

void
EmtcEnbMac::SetUeKOffsetMs(uint16_t rnti, uint16_t kUeOffsetMs)
{
    m_ueKOffsetOverride[rnti] = kUeOffsetMs;
    auto it = m_ueSchedMap.find(rnti);
    if (it != m_ueSchedMap.end() && m_phy)
    {
        it->second.kOffsetMs = ComputeEffectiveKOffsetMs(m_phy->GetSib31Config(), kUeOffsetMs);
    }
}

void
EmtcEnbMac::SetUeFrequencyHopping(uint16_t rnti,
                                  bool enabled,
                                  uint16_t intervalSf,
                                  uint8_t offsetNbs)
{
    auto it = m_ueSchedMap.find(rnti);
    if (it != m_ueSchedMap.end())
    {
        it->second.freqHoppingEnabled = enabled;
        it->second.hopIntervalSubframes = std::max<uint16_t>(1, intervalSf);
        it->second.hopOffsetNbs = std::max<uint8_t>(1, offsetNbs);
    }
}

void
EmtcEnbMac::SendTaCommand(uint16_t rnti, double taAdjustmentUs)
{
    if (!m_phy)
    {
        return;
    }
    auto taMsg = Create<EmtcTaCommandMessage>();
    taMsg->rnti = rnti;
    taMsg->taAdjustmentUs = taAdjustmentUs;
    uint16_t kMac = m_phy->GetSib31Config().ntnEnabled ? m_phy->GetSib31Config().kMacMs : 0;
    taMsg->activationAbsSf = m_phy->GetCurrentAbsSubframe() + 6 + kMac;
    m_phy->SendDlControl(rnti, taMsg, 1);
}

void
EmtcEnbMac::SendPaging(uint64_t imsi, uint16_t rnti)
{
    // 3GPP TS 36.331 Sec. 5.3.2 & 5.3.3: gate off unicast DL-SCH on any stale context matching
    // the paged UE until 4-step OTA RACH re-admission establishes a fresh C-RNTI.
    if (rnti != 0)
    {
        auto schedIt = m_ueSchedMap.find(rnti);
        if (schedIt != m_ueSchedMap.end())
        {
            schedIt->second.isReachableForDl = false;
        }
        m_pagingWindowRntis.erase(rnti);
    }
    if (imsi != 0)
    {
        for (const auto& kv : m_rntiToImsi)
        {
            if (kv.second == imsi)
            {
                auto schedIt = m_ueSchedMap.find(kv.first);
                if (schedIt != m_ueSchedMap.end())
                {
                    schedIt->second.isReachableForDl = false;
                }
                m_pagingWindowRntis.erase(kv.first);
            }
        }
    }

    if (!m_phy)
    {
        return;
    }
    auto paging = Create<EmtcPagingMessage>();
    paging->imsi = imsi;
    paging->rnti = rnti;
    m_phy->SendDlControl(0, paging, 1);
}

void
EmtcEnbMac::SetRachCompleteCallback(RachCompleteCallback cb)
{
    m_rachCompleteCb = cb;
}

EmtcHarqStats
EmtcEnbMac::GetUeDlHarqStats(uint16_t rnti) const
{
    auto it = m_ueSchedMap.find(rnti);
    if (it != m_ueSchedMap.end() && it->second.dlHarq)
    {
        return it->second.dlHarq->GetStats();
    }
    return EmtcHarqStats();
}

EmtcHarqStats
EmtcEnbMac::GetUeUlHarqStats(uint16_t rnti) const
{
    auto it = m_ueSchedMap.find(rnti);
    if (it != m_ueSchedMap.end() && it->second.ulHarq)
    {
        return it->second.ulHarq->GetStats();
    }
    return EmtcHarqStats();
}

uint64_t
EmtcEnbMac::GetTotalDlGrants() const
{
    return m_totalDlGrants;
}

uint64_t
EmtcEnbMac::GetTotalUlGrants() const
{
    return m_totalUlGrants;
}

uint64_t
EmtcEnbMac::GetRachSuccessCount() const
{
    return m_rachSuccessCount;
}

void
EmtcEnbMac::OnSibBroadcast(uint64_t startAbsSf, uint16_t repetitions)
{
    if (m_scheduler && repetitions > 0)
    {
        m_scheduler->ReserveNarrowbands(EmtcDirection::DOWNLINK,
                                        0,
                                        1,
                                        startAbsSf,
                                        startAbsSf + repetitions - 1);
    }
}

void
EmtcEnbMac::SyncSibBroadcastReservations()
{
    if (!m_phy || !m_scheduler)
    {
        return;
    }
    for (const auto& w : m_phy->GetActiveSibBroadcastWindows())
    {
        if (w.second >= w.first)
        {
            m_scheduler->ReserveNarrowbands(EmtcDirection::DOWNLINK, 0, 1, w.first, w.second);
        }
    }
    if (m_phy->IsRunning())
    {
        m_scheduler->ConfigureSibBroadcast(m_phy->GetNextPeriodicSibBroadcastSubframe(),
                                           m_phy->GetEffectiveSibBroadcastIntervalSubframes(),
                                           m_phy->GetSibBroadcastRepetitions());
    }
    else
    {
        m_scheduler->ConfigureSibBroadcast(0, 0, 0);
    }
}

void
EmtcEnbMac::OnSubframeIndication(uint64_t absSf)
{
    if (!m_phy)
    {
        return;
    }

    // Coordinate active and lookahead periodic DL_BROADCAST NB 0 occupancy with the scheduler
    // before RACH RAR/Msg4 and connected-UE scheduling so DL PRB self-collisions and eNB rated
    // TX power violations cannot occur on NB 0.
    SyncSibBroadcastReservations();

    const auto& sib31 = m_phy->GetSib31Config();
    std::vector<std::pair<uint64_t, uint16_t>> openWindowPagings;

    // Update HARQ timers, refresh DL RLC buffer status, and sync NTN K_offset from SIB31.
    for (auto& kv : m_ueSchedMap)
    {
        uint16_t rnti = kv.first;
        auto& ue = kv.second;

        if (ue.dlHarq)
        {
            ue.dlHarq->UpdateSubframe(absSf);
        }
        if (ue.ulHarq)
        {
            ue.ulHarq->UpdateSubframe(absSf);
        }

        auto rlcIt = m_ueDlRlcMap.find(rnti);
        ue.dlBufferBytes =
            (rlcIt != m_ueDlRlcMap.end() && rlcIt->second) ? rlcIt->second->GetBufferBytes() : 0;

        if (!ue.isReachableForDl && ue.dlBufferBytes > 0 && m_pagingWindowRntis.count(rnti) > 0)
        {
            m_pagingWindowRntis.erase(rnti);
            auto imsiIt = m_rntiToImsi.find(rnti);
            if (imsiIt != m_rntiToImsi.end())
            {
                openWindowPagings.emplace_back(imsiIt->second, rnti);
            }
        }

        if (sib31.ntnEnabled)
        {
            uint16_t kUeOffset = 0;
            auto kIt = m_ueKOffsetOverride.find(rnti);
            if (kIt != m_ueKOffsetOverride.end())
            {
                kUeOffset = kIt->second;
            }
            ue.kOffsetMs = ComputeEffectiveKOffsetMs(sib31, kUeOffset);
            ue.oneWayPropDelayMs = sib31.commonTaSec * 500.0;
        }
        else
        {
            ue.kOffsetMs = 0;
            ue.oneWayPropDelayMs = 0.0;
        }
    }

    for (const auto& target : openWindowPagings)
    {
        SendPaging(target.first, target.second);
    }

    // Schedule common RACH Msg2 RAR / Msg3 UL grants and Msg4 DL grants on exact subframe
    // boundaries before connected-UE scheduling so all narrowband reservations are mutually
    // respected.
    SchedulePendingRars(absSf);
    SchedulePendingMsg4s(absSf);

    if (!m_scheduler)
    {
        return;
    }

    std::vector<EmtcSchedulingGrant> dlGrants;
    std::vector<EmtcSchedulingGrant> ulGrants;
    m_scheduler->ScheduleSubframe(absSf, m_ueSchedMap, dlGrants, ulGrants);

    // Dispatch DL assignments: MPDCCH DCI + PDSCH data bundle.
    for (const auto& grant : dlGrants)
    {
        auto ueIt = m_ueSchedMap.find(grant.rnti);
        if (ueIt == m_ueSchedMap.end())
        {
            continue;
        }
        auto& ue = ueIt->second;
        bool isRetx =
            (ue.dlHarq->GetTxProcess(grant.harqProcessId).state == EmtcHarqTxState::RETX_REQUIRED);

        Ptr<PacketBurst> burst;
        if (isRetx)
        {
            burst = ue.dlHarq->StartRetransmission(grant.harqProcessId, grant);
        }
        else
        {
            auto rlcIt = m_ueDlRlcMap.find(grant.rnti);
            if (rlcIt != m_ueDlRlcMap.end() && rlcIt->second)
            {
                burst = rlcIt->second->BuildTransportBlock(grant.tbsBytes);
            }
            if (!burst)
            {
                continue;
            }
            ue.dlHarq->StartNewTransmission(grant.harqProcessId, grant, burst);
        }

        // Sync grant NDI with HARQ process state after StartNewTransmission/StartRetransmission.
        EmtcSchedulingGrant finalGrant = grant;
        finalGrant.ndi = ue.dlHarq->GetTxProcess(grant.harqProcessId).ndi;

        auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
        dci->grant = finalGrant;
        m_phy->SendMpdcchDci(dci);
        m_phy->SendDlData(finalGrant, burst);

        ++m_totalDlGrants;
        m_schedulingTrace(absSf,
                          finalGrant.rnti,
                          false,
                          finalGrant.mcs,
                          finalGrant.tbsBytes,
                          finalGrant.dataRepetitions,
                          finalGrant.harqProcessId);
    }

    // Dispatch UL grants via MPDCCH DCI.
    for (const auto& grant : ulGrants)
    {
        auto ueIt = m_ueSchedMap.find(grant.rnti);
        if (ueIt == m_ueSchedMap.end())
        {
            continue;
        }
        auto& ue = ueIt->second;
        bool isRetx =
            (ue.ulHarq->GetTxProcess(grant.harqProcessId).state == EmtcHarqTxState::RETX_REQUIRED);

        // Mark eNB UL HARQ tracker as transmitting (payload lives at UE side).
        if (isRetx)
        {
            ue.ulHarq->StartRetransmission(grant.harqProcessId, grant);
        }
        else
        {
            // Store a tiny placeholder burst for Mode A retx tracking; Mode B needs no retx buffer.
            Ptr<PacketBurst> placeholder;
            if (grant.harqFeedbackEnabled)
            {
                placeholder = CreateObject<PacketBurst>();
                placeholder->AddPacket(Create<Packet>(1));
            }
            ue.ulHarq->StartNewTransmission(grant.harqProcessId, grant, placeholder);

            // Optimistically decrement estimated UL buffer bytes by granted TBS.
            ue.ulBufferBytes =
                (ue.ulBufferBytes > grant.tbsBytes) ? (ue.ulBufferBytes - grant.tbsBytes) : 0;
        }

        EmtcSchedulingGrant finalGrant = grant;
        finalGrant.ndi = ue.ulHarq->GetTxProcess(grant.harqProcessId).ndi;

        auto dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::UPLINK);
        dci->grant = finalGrant;
        m_phy->SendMpdcchDci(dci);

        ++m_totalUlGrants;
        m_schedulingTrace(absSf,
                          finalGrant.rnti,
                          true,
                          finalGrant.mcs,
                          finalGrant.tbsBytes,
                          finalGrant.dataRepetitions,
                          finalGrant.harqProcessId);
    }
}

void
EmtcEnbMac::OnUlDataRx(uint16_t rnti,
                       uint8_t harqProcId,
                       bool decodedOk,
                       Ptr<PacketBurst> burst,
                       double combinedSinrDb,
                       double bler,
                       uint16_t repetitions,
                       uint64_t logicalSubframe)
{
    (void)bler;
    auto ueIt = m_ueSchedMap.find(rnti);
    if (ueIt == m_ueSchedMap.end())
    {
        return;
    }

    // Estimate per-subframe UL SINR from repetition-combined SINR for adaptive MCS/reps.
    double perSfSinrDb =
        combinedSinrDb -
        EmtcCommon::LinearToDb(static_cast<double>(std::max<uint16_t>(1, repetitions)));
    ueIt->second.ulSinrDb = 0.7 * ueIt->second.ulSinrDb + 0.3 * perSfSinrDb;

    if (ueIt->second.ulHarq &&
        ueIt->second.ulHarq->IsUlRxFeedbackEligible(harqProcId, logicalSubframe))
    {
        ueIt->second.ulHarq->ReceiveFeedback(harqProcId, decodedOk);
    }

    if (decodedOk && burst)
    {
        auto rlcIt = m_ueUlRlcMap.find(rnti);
        if (rlcIt != m_ueUlRlcMap.end() && rlcIt->second)
        {
            rlcIt->second->ReceiveTransportBlock(burst);
        }
    }
}

void
EmtcEnbMac::OnUlCtrlRx(Ptr<EmtcControlMessage> msg, double combinedSinrDb)
{
    if (!msg)
    {
        return;
    }

    switch (msg->GetMessageType())
    {
    case EmtcControlMessage::MessageType::RACH_PREAMBLE: {
        auto prach = DynamicCast<EmtcRachPreambleMessage>(msg);
        if (prach)
        {
            HandleRachPreamble(prach, combinedSinrDb);
        }
        break;
    }
    case EmtcControlMessage::MessageType::RRC_CONN_REQUEST: {
        auto req = DynamicCast<EmtcRrcConnRequestMessage>(msg);
        if (req)
        {
            HandleMsg3RrcRequest(req, combinedSinrDb);
        }
        break;
    }
    case EmtcControlMessage::MessageType::HARQ_FEEDBACK: {
        auto fb = DynamicCast<EmtcHarqFeedbackMessage>(msg);
        if (fb)
        {
            auto it = m_ueSchedMap.find(fb->rnti);
            if (it != m_ueSchedMap.end() && it->second.dlHarq &&
                fb->harqProcessId < it->second.dlHarq->GetNumProcesses() &&
                it->second.dlHarq->IsProcessFeedbackEnabled(fb->harqProcessId))
            {
                it->second.dlHarq->ReceiveFeedback(fb->harqProcessId, fb->ack);
            }
        }
        break;
    }
    case EmtcControlMessage::MessageType::BSR: {
        auto bsr = DynamicCast<EmtcBsrMessage>(msg);
        if (bsr)
        {
            auto it = m_ueSchedMap.find(bsr->rnti);
            if (it != m_ueSchedMap.end())
            {
                it->second.ulBufferBytes = bsr->bufferBytes;
            }
        }
        break;
    }
    case EmtcControlMessage::MessageType::CQI_REPORT: {
        auto cqi = DynamicCast<EmtcCqiReportMessage>(msg);
        if (cqi)
        {
            auto it = m_ueSchedMap.find(cqi->rnti);
            if (it != m_ueSchedMap.end())
            {
                it->second.dlSinrDb = cqi->sinrDb;
            }
        }
        break;
    }
    default:
        break;
    }
}

void
EmtcEnbMac::HandleRachPreamble(Ptr<EmtcRachPreambleMessage> msg, double combinedSinrDb)
{
    (void)combinedSinrDb;
    if (!m_phy || !msg)
    {
        return;
    }

    uint16_t tempRnti = AllocateRnti();
    uint8_t ceIdx = std::min<uint8_t>(static_cast<uint8_t>(msg->ceLevel),
                                      static_cast<uint8_t>(m_rachCeConfigs.size() - 1));
    const auto& ceCfg = m_rachCeConfigs[ceIdx];

    PendingRachUe pending;
    pending.imsi = msg->imsi;
    pending.tempCRnti = tempRnti;
    pending.ceLevel = msg->ceLevel;
    pending.ceMode = ceCfg.ceMode;
    pending.ueCategory = msg->ueCategory;
    pending.duplexMode = msg->duplexMode;
    m_pendingRachUes[tempRnti] = pending;

    PendingRarRequest req;
    req.imsi = msg->imsi;
    req.preambleId = msg->preambleId;
    req.tempCRnti = tempRnti;
    req.ceLevel = msg->ceLevel;
    req.prachStartAbsSf = msg->startAbsSf;
    req.earliestMpdcchSf = m_phy->GetCurrentAbsSubframe() + 1;
    m_pendingRarRequests.push_back(req);
}

void
EmtcEnbMac::SchedulePendingRars(uint64_t absSf)
{
    if (!m_phy || m_pendingRarRequests.empty())
    {
        return;
    }

    // Partition ready requests (earliestMpdcchSf <= absSf) from any future requests.
    std::vector<PendingRarRequest> ready;
    std::vector<PendingRarRequest> deferred;
    for (const auto& req : m_pendingRarRequests)
    {
        if (req.earliestMpdcchSf <= absSf)
        {
            ready.push_back(req);
        }
        else
        {
            deferred.push_back(req);
        }
    }
    if (ready.empty())
    {
        return;
    }
    m_pendingRarRequests = std::move(deferred);

    // 3GPP TS 36.321 Sec. 5.1.4 & TS 36.213 Sec. 9.1.5: group preambles sharing the same CE level
    // (Type2-CSS repetition config) and PRACH occasion (RA-RNTI) for MAC RAR multiplexing.
    // Order by CE level ascending so short-RAR-window CE0/CE1 UEs are scheduled before long CE2/CE3
    // bundles in narrow 1.4 MHz cells.
    std::map<std::pair<uint8_t, uint64_t>, std::vector<PendingRarRequest>> groups;
    for (const auto& req : ready)
    {
        groups[{static_cast<uint8_t>(req.ceLevel), req.prachStartAbsSf}].push_back(req);
    }

    // 3GPP TS 36.321 Sec. 6.2.2/6.2.3: 1-byte E/T/RAPID subheader + 6-byte MAC RAR = 7 bytes/subPDU.
    constexpr uint16_t kMacRarSubPduBytes = 7;
    const uint16_t kOffset =
        m_phy->GetSib31Config().ntnEnabled ? m_phy->GetSib31Config().kCellOffsetMs : 0;

    for (auto& kv : groups)
    {
        const uint8_t ceIdx = std::min<uint8_t>(kv.first.first,
                                                static_cast<uint8_t>(m_rachCeConfigs.size() - 1));
        const auto& ceCfg = m_rachCeConfigs[ceIdx];
        const uint16_t mpdcchReps = std::max<uint16_t>(1, ceCfg.mpdcchRepetitions);
        const uint16_t rarDataReps = std::max<uint16_t>(1, ceCfg.msg4Repetitions);
        const uint16_t msg3Reps = std::max<uint16_t>(1, ceCfg.msg3Repetitions);
        const uint16_t rarTbsBytes = EmtcCommon::GetTbsBytes(0,
                                                             EMTC_PRBS_PER_NARROWBAND,
                                                             EmtcUeCategory::CAT_M1,
                                                             ceCfg.ceMode,
                                                             EmtcDirection::DOWNLINK);
        const std::size_t maxRarsPerPdu =
            std::max<std::size_t>(1, static_cast<std::size_t>(rarTbsBytes / kMacRarSubPduBytes));

        const auto& groupReqs = kv.second;
        for (std::size_t offset = 0; offset < groupReqs.size(); offset += maxRarsPerPdu)
        {
            const std::size_t chunkEnd = std::min(groupReqs.size(), offset + maxRarsPerPdu);

            EmtcSchedulingGrant rarGrant;
            rarGrant.rnti = groupReqs[offset].tempCRnti;
            rarGrant.direction = EmtcDirection::DOWNLINK;
            rarGrant.ceMode = ceCfg.ceMode;
            rarGrant.ueCategory = EmtcUeCategory::CAT_M1;
            rarGrant.isRar = true;
            rarGrant.numNarrowbands = 1;
            rarGrant.numPrbs = EMTC_PRBS_PER_NARROWBAND;
            rarGrant.mcs = 0;
            rarGrant.tbsBytes = rarTbsBytes;
            rarGrant.mpdcchRepetitions = mpdcchReps;
            rarGrant.dataRepetitions = rarDataReps;
            rarGrant.kOffsetMs = kOffset;
            rarGrant.harqFeedbackEnabled = false;

            if (m_scheduler)
            {
                auto dlAlloc =
                    m_scheduler->AllocateAndReservePairedDl(absSf, mpdcchReps, rarDataReps, 2);
                if (!dlAlloc.has_value())
                {
                    for (std::size_t i = offset; i < chunkEnd; ++i)
                    {
                        m_pendingRachUes.erase(groupReqs[i].tempCRnti);
                    }
                    continue;
                }
                rarGrant.mpdcchStartNarrowband = dlAlloc->mpdcchNarrowband;
                rarGrant.mpdcchStartAbsSf = dlAlloc->mpdcchStartAbsSf;
                rarGrant.mpdcchEndAbsSf = dlAlloc->mpdcchEndAbsSf;
                rarGrant.startNarrowband = dlAlloc->dataNarrowband;
                rarGrant.dataStartAbsSf = dlAlloc->dataStartAbsSf;
                rarGrant.dataEndAbsSf = dlAlloc->dataEndAbsSf;
            }
            else
            {
                rarGrant.startNarrowband = 0;
                rarGrant.mpdcchStartNarrowband = 0;
                rarGrant.mpdcchStartAbsSf = absSf;
                rarGrant.mpdcchEndAbsSf = rarGrant.mpdcchStartAbsSf + mpdcchReps - 1;
                rarGrant.dataStartAbsSf = rarGrant.mpdcchEndAbsSf + 2;
                rarGrant.dataEndAbsSf = rarGrant.dataStartAbsSf + rarDataReps - 1;
            }

            // Allocate conflict-free Msg3 UL grant >= rarEnd + 6 + K_offset (TS 36.213 Sec. 6.1.1)
            // for each UE multiplexed into this MAC RAR PDU.
            const uint64_t earliestMsg3StartSf = rarGrant.dataEndAbsSf + 6 + kOffset;
            std::list<Ptr<EmtcControlMessage>> rarCtrlMsgs;
            for (std::size_t i = offset; i < chunkEnd; ++i)
            {
                const auto& req = groupReqs[i];

                EmtcSchedulingGrant msg3Grant;
                msg3Grant.rnti = req.tempCRnti;
                msg3Grant.direction = EmtcDirection::UPLINK;
                msg3Grant.ceMode = ceCfg.ceMode;
                msg3Grant.isMsg3 = true;
                msg3Grant.numNarrowbands = 1;
                msg3Grant.numPrbs = EMTC_PRBS_PER_NARROWBAND;
                msg3Grant.mcs = 0;
                msg3Grant.tbsBytes = 19;
                msg3Grant.dataRepetitions = msg3Reps;
                msg3Grant.kOffsetMs = kOffset;
                msg3Grant.harqFeedbackEnabled = false;

                if (m_scheduler)
                {
                    auto ulAlloc = m_scheduler->AllocateAndReserveNarrowbands(EmtcDirection::UPLINK,
                                                                              1,
                                                                              earliestMsg3StartSf,
                                                                              msg3Reps);
                    if (!ulAlloc.has_value())
                    {
                        m_pendingRachUes.erase(req.tempCRnti);
                        continue;
                    }
                    msg3Grant.startNarrowband = ulAlloc->startNarrowband;
                    msg3Grant.dataStartAbsSf = ulAlloc->startAbsSf;
                    msg3Grant.dataEndAbsSf = ulAlloc->endAbsSf;
                }
                else
                {
                    msg3Grant.startNarrowband = 0;
                    msg3Grant.dataStartAbsSf = earliestMsg3StartSf;
                    msg3Grant.dataEndAbsSf = msg3Grant.dataStartAbsSf + msg3Reps - 1;
                }

                auto pendingIt = m_pendingRachUes.find(req.tempCRnti);
                if (pendingIt != m_pendingRachUes.end())
                {
                    pendingIt->second.msg3EndAbsSf = msg3Grant.dataEndAbsSf;
                }

                auto rarMsg = Create<EmtcRachRarMessage>();
                rarMsg->preambleId = req.preambleId;
                rarMsg->targetImsi = req.imsi;
                rarMsg->tempCRnti = req.tempCRnti;
                rarMsg->ceLevel = req.ceLevel;
                rarMsg->timingAdvanceUs = 0.0;
                rarMsg->msg3Grant = msg3Grant;
                rarCtrlMsgs.push_back(rarMsg);
            }

            if (!rarCtrlMsgs.empty())
            {
                auto rarDci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
                rarDci->grant = rarGrant;
                m_phy->SendMpdcchDci(rarDci);
                m_phy->SendDlData(rarGrant, nullptr, rarCtrlMsgs);
            }
        }
    }
}

void
EmtcEnbMac::HandleMsg3RrcRequest(Ptr<EmtcRrcConnRequestMessage> msg, double combinedSinrDb)
{
    (void)combinedSinrDb;
    if (!m_phy || !msg)
    {
        return;
    }

    auto it = m_pendingRachUes.find(msg->tempCRnti);
    if (it == m_pendingRachUes.end())
    {
        return;
    }
    PendingRachUe ue = it->second;
    m_pendingRachUes.erase(it);

    uint64_t nowSf = m_phy->GetCurrentAbsSubframe();
    PendingMsg4Request req;
    req.ue = ue;
    req.imsi = msg->imsi;
    req.measuredSinrDb = msg->measuredSinrDb;
    // Allow at least 1 full HD-FDD Type B UL->DL guard subframe after Msg3 PUSCH ends.
    req.earliestMpdcchSf = std::max<uint64_t>(nowSf + 2, ue.msg3EndAbsSf + 2);
    m_pendingMsg4Requests.push_back(req);
}

void
EmtcEnbMac::SchedulePendingMsg4s(uint64_t absSf)
{
    if (!m_phy || m_pendingMsg4Requests.empty())
    {
        return;
    }

    std::vector<PendingMsg4Request> batch;
    batch.swap(m_pendingMsg4Requests);

    // Order by CE level ascending (shorter contention timers first), preserving arrival order
    // within the same CE level.
    std::stable_sort(batch.begin(),
                     batch.end(),
                     [](const PendingMsg4Request& a, const PendingMsg4Request& b) {
                         return static_cast<uint8_t>(a.ue.ceLevel) <
                                static_cast<uint8_t>(b.ue.ceLevel);
                     });

    for (const auto& req : batch)
    {
        const auto& ue = req.ue;
        const uint8_t ceIdx = std::min<uint8_t>(static_cast<uint8_t>(ue.ceLevel),
                                                static_cast<uint8_t>(m_rachCeConfigs.size() - 1));
        const auto& ceCfg = m_rachCeConfigs[ceIdx];
        const uint16_t mpdcchReps = std::max<uint16_t>(1, ceCfg.mpdcchRepetitions);
        const uint16_t msg4Reps = std::max<uint16_t>(1, ceCfg.msg4Repetitions);
        const uint64_t earliestMpdcchSf = std::max(absSf, req.earliestMpdcchSf);

        EmtcSchedulingGrant msg4Grant;
        msg4Grant.rnti = ue.tempCRnti;
        msg4Grant.direction = EmtcDirection::DOWNLINK;
        msg4Grant.ceMode = ue.ceMode;
        msg4Grant.ueCategory = ue.ueCategory;
        msg4Grant.isMsg4 = true;
        msg4Grant.numNarrowbands = 1;
        msg4Grant.numPrbs = EMTC_PRBS_PER_NARROWBAND;
        msg4Grant.mcs = 0;
        msg4Grant.tbsBytes = 32;
        msg4Grant.mpdcchRepetitions = mpdcchReps;
        msg4Grant.dataRepetitions = msg4Reps;
        msg4Grant.harqFeedbackEnabled = false;

        if (m_scheduler)
        {
            auto dlAlloc = m_scheduler->AllocateAndReservePairedDl(earliestMpdcchSf,
                                                                   mpdcchReps,
                                                                   msg4Reps,
                                                                   2);
            if (!dlAlloc.has_value())
            {
                continue;
            }
            msg4Grant.mpdcchStartNarrowband = dlAlloc->mpdcchNarrowband;
            msg4Grant.mpdcchStartAbsSf = dlAlloc->mpdcchStartAbsSf;
            msg4Grant.mpdcchEndAbsSf = dlAlloc->mpdcchEndAbsSf;
            msg4Grant.startNarrowband = dlAlloc->dataNarrowband;
            msg4Grant.dataStartAbsSf = dlAlloc->dataStartAbsSf;
            msg4Grant.dataEndAbsSf = dlAlloc->dataEndAbsSf;
        }
        else
        {
            msg4Grant.startNarrowband = 0;
            msg4Grant.mpdcchStartNarrowband = 0;
            msg4Grant.mpdcchStartAbsSf = earliestMpdcchSf;
            msg4Grant.mpdcchEndAbsSf = msg4Grant.mpdcchStartAbsSf + mpdcchReps - 1;
            msg4Grant.dataStartAbsSf = msg4Grant.mpdcchEndAbsSf + 2;
            msg4Grant.dataEndAbsSf = msg4Grant.dataStartAbsSf + msg4Reps - 1;
        }

        auto msg4 = Create<EmtcRrcConnSetupMessage>();
        msg4->imsi = req.imsi;
        msg4->rnti = ue.tempCRnti;
        msg4->ceMode = ue.ceMode;
        const uint8_t maxDlHarq =
            EmtcCommon::GetMaxHarqProcesses(ue.ceMode, ue.duplexMode, EmtcDirection::DOWNLINK);
        msg4->numHarqProcesses = std::clamp<uint8_t>(m_defaultHarqProcesses, 1, maxDlHarq);
        msg4->harqFeedbackEnabled = m_defaultHarqFeedbackEnabled;
        msg4->kUeOffsetMs = 0;

        auto msg4Dci = Create<EmtcMpdcchDciMessage>(EmtcDirection::DOWNLINK);
        msg4Dci->grant = msg4Grant;
        m_phy->SendMpdcchDci(msg4Dci);
        m_phy->SendDlData(msg4Grant, nullptr, {msg4});

        ++m_rachSuccessCount;
        if (!m_rachCompleteCb.IsNull())
        {
            m_rachCompleteCb(req.imsi,
                             ue.tempCRnti,
                             ue.ceLevel,
                             ue.ceMode,
                             ue.ueCategory,
                             ue.duplexMode);
        }

        // Seed initial DL SINR from Msg3 report and reserve UE-local DL timeline until Msg4 ends.
        auto schedIt = m_ueSchedMap.find(ue.tempCRnti);
        if (schedIt != m_ueSchedMap.end())
        {
            schedIt->second.dlSinrDb = req.measuredSinrDb;
            if (m_scheduler)
            {
                const double ueOneWayMs = schedIt->second.oneWayPropDelayMs;
                const uint64_t halfRttFloor =
                    (ueOneWayMs > 0.0) ? static_cast<uint64_t>(std::floor(ueOneWayMs))
                                       : static_cast<uint64_t>(schedIt->second.kOffsetMs / 2);
                const uint64_t halfRttCeil =
                    (ueOneWayMs > 0.0) ? static_cast<uint64_t>(std::ceil(ueOneWayMs))
                                       : static_cast<uint64_t>(schedIt->second.kOffsetMs / 2);
                m_scheduler->ReserveUeWindow(ue.tempCRnti,
                                             EmtcDirection::DOWNLINK,
                                             absSf + halfRttFloor,
                                             msg4Grant.dataEndAbsSf + halfRttCeil);
            }
        }
    }
}

// =========================================================================
// EmtcUeMac
// =========================================================================

TypeId
EmtcUeMac::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcUeMac")
                            .SetParent<Object>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcUeMac>()
                            .AddAttribute("BsrReportPeriod",
                                          "Periodicity for BSR and CQI control reports",
                                          TimeValue(MilliSeconds(20)),
                                          MakeTimeAccessor(&EmtcUeMac::m_bsrPeriod),
                                          MakeTimeChecker(MilliSeconds(5)));
    return tid;
}

EmtcUeMac::EmtcUeMac()
    : m_rng(CreateObject<UniformRandomVariable>())
{
    NS_LOG_FUNCTION(this);
    m_rachCeConfigs = EmtcCommon::GetDefaultRachCeConfigs(false);
}

EmtcUeMac::~EmtcUeMac()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcUeMac::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_rarTimeoutEvent.Cancel();
    m_contentionTimeoutEvent.Cancel();
    m_rachRetryEvent.Cancel();
    m_bsrEvent.Cancel();
    m_bsrRetryEvent.Cancel();
    CancelPendingTaCommands();
    m_phy = nullptr;
    m_dlRlc = nullptr;
    m_ulRlc = nullptr;
    m_dlHarq = nullptr;
    m_activeDlGrants.clear();
    m_ulHarqBuffers.clear();
    m_sendCqiOnNextPeriodicTick = false;
    m_pendingRegularBsr = false;
    m_rachResultCb.Nullify();
    m_pagingRxCb.Nullify();
    Object::DoDispose();
}

void
EmtcUeMac::SetPhy(Ptr<EmtcUePhy> phy)
{
    m_phy = phy;
    if (m_phy)
    {
        m_phy->SetDlDataRxCallback(MakeCallback(&EmtcUeMac::OnDlDataRx, this));
        m_phy->SetDlCtrlRxCallback(MakeCallback(&EmtcUeMac::OnDlCtrlRx, this));
    }
}

Ptr<EmtcUePhy>
EmtcUeMac::GetPhy() const
{
    return m_phy;
}

void
EmtcUeMac::SetRlcs(Ptr<EmtcRlc> dlRlc, Ptr<EmtcRlc> ulRlc)
{
    m_dlRlc = dlRlc;
    m_ulRlc = ulRlc;
}

void
EmtcUeMac::SetDlHarqEntity(Ptr<EmtcHarqEntity> harq)
{
    m_dlHarq = harq;
    if (m_phy)
    {
        m_phy->SetDlHarqEntity(harq);
    }
}

void
EmtcUeMac::SetImsi(uint64_t imsi)
{
    m_imsi = imsi;
}

void
EmtcUeMac::SetConnected(uint16_t rnti, EmtcCeMode ceMode, EmtcCeLevel ceLevel)
{
    m_rarTimeoutEvent.Cancel();
    m_contentionTimeoutEvent.Cancel();
    m_rachRetryEvent.Cancel();
    m_bsrRetryEvent.Cancel();
    m_rnti = rnti;
    m_ceMode = ceMode;
    m_ceLevel = ceLevel;
    m_rachState = RachState::CONNECTED;
    m_sendCqiOnNextPeriodicTick = false;
    m_pendingRegularBsr = false;
    if (m_phy)
    {
        m_phy->SetRnti(rnti);
    }
    if (!m_bsrEvent.IsPending())
    {
        m_bsrEvent = Simulator::Schedule(m_bsrPeriod, &EmtcUeMac::SendPeriodicBsrAndCqi, this);
    }
}

void
EmtcUeMac::SetIdle()
{
    ReleaseConnection();
}

void
EmtcUeMac::ReleaseConnection()
{
    m_rarTimeoutEvent.Cancel();
    m_contentionTimeoutEvent.Cancel();
    m_rachRetryEvent.Cancel();
    m_bsrEvent.Cancel();
    m_bsrRetryEvent.Cancel();
    CancelPendingTaCommands();
    m_activeDlGrants.clear();
    m_ulHarqBuffers.clear();
    if (m_dlHarq)
    {
        m_dlHarq->ClearAllRxSoftBuffers();
    }
    m_rnti = 0;
    m_tempCRnti = 0;
    m_rachState = RachState::IDLE;
    m_sendCqiOnNextPeriodicTick = false;
    m_pendingRegularBsr = false;
    if (m_phy)
    {
        m_phy->SetRnti(0);
    }
}

void
EmtcUeMac::StartRandomAccess(std::optional<EmtcCeLevel> forcedCeLevel)
{
    NS_LOG_FUNCTION(this);
    if (!m_phy || m_rachState == RachState::WAIT_RAR || m_rachState == RachState::WAIT_MSG4)
    {
        return;
    }

    ReleaseConnection();
    m_rachStartTime = Simulator::Now();
    m_procedureRachAttempts = 0;
    m_attemptsAtCurrentCe = 0;

    if (forcedCeLevel.has_value())
    {
        m_ceLevel = *forcedCeLevel;
    }
    else
    {
        // Select CE level from measured DL RSRP thresholds (CE0..CE3).
        double rsrpDbm = m_phy->GetLastRsrpDbm();
        m_ceLevel = EmtcCeLevel::CE_LEVEL_3;
        for (const auto& cfg : m_rachCeConfigs)
        {
            if (rsrpDbm >= cfg.rsrpThresholdDbm)
            {
                m_ceLevel = cfg.ceLevel;
                break;
            }
        }
    }

    uint8_t idx = std::min<uint8_t>(static_cast<uint8_t>(m_ceLevel),
                                    static_cast<uint8_t>(m_rachCeConfigs.size() - 1));
    m_ceMode = m_rachCeConfigs[idx].ceMode;
    SendNextRachPreamble();
}

void
EmtcUeMac::SendNextRachPreamble()
{
    if (!m_phy)
    {
        return;
    }

    uint8_t idx = std::min<uint8_t>(static_cast<uint8_t>(m_ceLevel),
                                    static_cast<uint8_t>(m_rachCeConfigs.size() - 1));
    const auto& cfg = m_rachCeConfigs[idx];
    m_ceMode = cfg.ceMode;

    ++m_attemptsAtCurrentCe;
    ++m_procedureRachAttempts;
    ++m_totalRachAttempts;

    uint32_t offset = m_rng->GetInteger(0, std::max<uint32_t>(1, cfg.numPreambles) - 1);
    m_pendingPreambleId = static_cast<uint8_t>(cfg.firstPreambleId + offset);

    auto msg1 = Create<EmtcRachPreambleMessage>();
    msg1->imsi = m_imsi;
    msg1->preambleId = m_pendingPreambleId;
    msg1->ceLevel = m_ceLevel;
    msg1->ueCategory = m_phy->GetUeCategory();
    msg1->duplexMode = m_phy->GetDuplexMode();
    msg1->startAbsSf = static_cast<uint64_t>(Simulator::Now().GetMilliSeconds());
    msg1->repetitions = cfg.preambleRepetitions;

    m_rachState = RachState::WAIT_RAR;
    m_phy->SendPrachPreamble(msg1, 0);

    // RAR timeout must accommodate preamble reps + NTN RTT + RAR MPDCCH/PDSCH reps + gap + base window.
    const auto& sib31 = m_phy->GetSib31Config();
    uint32_t ntnExtraMs = sib31.ntnEnabled ? (sib31.kCellOffsetMs + 20) : 0;
    uint32_t rarTimeoutMs = cfg.preambleRepetitions + cfg.rarWindowSubframes +
                            cfg.mpdcchRepetitions + 2 + cfg.msg4Repetitions + ntnExtraMs + 15;

    m_rarTimeoutEvent.Cancel();
    m_rarTimeoutEvent =
        Simulator::Schedule(MilliSeconds(rarTimeoutMs), &EmtcUeMac::OnRarWindowTimeout, this);
}

void
EmtcUeMac::OnRarWindowTimeout()
{
    if (m_rachState != RachState::WAIT_RAR)
    {
        return;
    }

    uint8_t idx = std::min<uint8_t>(static_cast<uint8_t>(m_ceLevel),
                                    static_cast<uint8_t>(m_rachCeConfigs.size() - 1));
    const auto& cfg = m_rachCeConfigs[idx];

    if (m_attemptsAtCurrentCe >= cfg.maxPreambleAttempts)
    {
        if (idx + 1 < m_rachCeConfigs.size())
        {
            // Escalate to next deeper CE level (e.g., CE0 -> CE1 -> CE2 -> CE3).
            m_ceLevel = static_cast<EmtcCeLevel>(idx + 1);
            m_attemptsAtCurrentCe = 0;
            NS_LOG_INFO("UE IMSI=" << m_imsi << " escalating RACH CE level to CE"
                                   << static_cast<uint32_t>(m_ceLevel));
        }
        else
        {
            // Exhausted max attempts at CE3 -> RACH failure.
            m_rachState = RachState::IDLE;
            if (!m_rachResultCb.IsNull())
            {
                m_rachResultCb(false,
                               0,
                               m_ceLevel,
                               m_ceMode,
                               m_procedureRachAttempts,
                               Simulator::Now() - m_rachStartTime);
            }
            return;
        }
    }

    // Random backoff before re-attempting preamble.
    uint32_t backoffMs = m_rng->GetInteger(5, 25);
    m_rachRetryEvent =
        Simulator::Schedule(MilliSeconds(backoffMs), &EmtcUeMac::SendNextRachPreamble, this);
}

void
EmtcUeMac::OnContentionResolutionTimeout()
{
    if (m_rachState != RachState::WAIT_MSG4)
    {
        return;
    }
    // 3GPP TS 36.321 Sec. 5.1.5: discard TC-RNTI and flush Msg4 DL HARQ soft buffer.
    if (m_dlHarq)
    {
        m_dlHarq->ClearAllRxSoftBuffers();
    }
    m_tempCRnti = 0;
    if (m_phy)
    {
        m_phy->SetRnti(0);
    }
    m_rachState = RachState::WAIT_RAR;
    OnRarWindowTimeout();
}

uint16_t
EmtcUeMac::GetPucchControlRepetitions() const
{
    // 3GPP TS 36.213 Sec. 10.1.2.2.1 / TS 36.331 Sec. 6.3.2:
    // pucch-NumRepetitionCE-ModeB-r13 in {4, 8, 16, 32} (minimum 4);
    // pucch-NumRepetitionCE-ModeA-r13 in {1, 2, 4, 8}.
    if (m_ceMode == EmtcCeMode::CE_MODE_B)
    {
        return (m_ceLevel == EmtcCeLevel::CE_LEVEL_3) ? 8 : 4;
    }
    return 1;
}

void
EmtcUeMac::NotifyUlDataQueued()
{
    if (!m_phy || m_rachState != RachState::CONNECTED || !m_ulRlc)
    {
        return;
    }
    uint32_t bufBytes = m_ulRlc->GetBufferBytes();
    if (bufBytes > 0)
    {
        auto bsr = Create<EmtcBsrMessage>();
        bsr->rnti = m_rnti;
        bsr->bufferBytes = bufBytes;
        if (m_phy->SendUlControl(bsr, 0, GetPucchControlRepetitions(), m_ceMode))
        {
            m_pendingRegularBsr = false;
            m_bsrRetryEvent.Cancel();
        }
        else
        {
            // 3GPP TS 36.321 Sec. 5.4.4 / 5.4.5: keep Scheduling Request pending when the
            // immediate PUCCH opportunity is blocked by HD-FDD DL or active UL TX.
            m_pendingRegularBsr = true;
            if (!m_bsrRetryEvent.IsPending())
            {
                SchedulePendingBsrRetry();
            }
        }
    }
}

void
EmtcUeMac::SchedulePendingBsrRetry()
{
    if (!m_phy)
    {
        return;
    }
    const Time now = Simulator::Now();
    const Time minRetryTime =
        now + (m_phy->IsUlSynchronized() ? MilliSeconds(5) : MilliSeconds(50));
    // 3GPP TS 36.211 Sec. 4.1 / TS 36.213 Sec. 10.1.5: align deferred PUCCH SR occasions
    // to integer 1 ms subframe boundaries so UL TX completion respects eNB TTI boundaries.
    const uint64_t baseMs = static_cast<uint64_t>(minRetryTime.GetMilliSeconds());
    const Time alignedRetryTime =
        (minRetryTime > MilliSeconds(baseMs)) ? MilliSeconds(baseMs + 1) : MilliSeconds(baseMs);
    m_bsrRetryEvent =
        Simulator::Schedule(alignedRetryTime - now, &EmtcUeMac::RetryPendingBsr, this);
}

void
EmtcUeMac::RetryPendingBsr()
{
    if (!m_pendingRegularBsr || !m_phy || m_rachState != RachState::CONNECTED || !m_ulRlc)
    {
        m_pendingRegularBsr = false;
        return;
    }

    const uint32_t bufBytes = m_ulRlc->GetBufferBytes();
    if (bufBytes == 0)
    {
        m_pendingRegularBsr = false;
        return;
    }

    auto bsr = Create<EmtcBsrMessage>();
    bsr->rnti = m_rnti;
    bsr->bufferBytes = bufBytes;
    if (m_phy->SendUlControl(bsr, 0, GetPucchControlRepetitions(), m_ceMode))
    {
        m_pendingRegularBsr = false;
        return;
    }

    SchedulePendingBsrRetry();
}

void
EmtcUeMac::SendPeriodicBsrAndCqi()
{
    if (!m_phy || m_rachState != RachState::CONNECTED)
    {
        return;
    }

    const uint16_t pucchReps = GetPucchControlRepetitions();
    const uint32_t ulBufBytes = m_ulRlc ? m_ulRlc->GetBufferBytes() : 0;

    if (ulBufBytes > 0 && !m_sendCqiOnNextPeriodicTick)
    {
        auto bsr = Create<EmtcBsrMessage>();
        bsr->rnti = m_rnti;
        bsr->bufferBytes = ulBufBytes;
        if (m_phy->SendUlControl(bsr, 0, pucchReps, m_ceMode))
        {
            m_sendCqiOnNextPeriodicTick = true;
            m_pendingRegularBsr = false;
            m_bsrRetryEvent.Cancel();
        }
    }
    else
    {
        // Transmit periodic CQI with CE-mode-compliant PUCCH repetitions (TS 36.213 Sec. 7.2 /
        // 10.1.2.2.1), alternating with periodic BSR under UL backlog so CQI is never starved
        // while preventing same-subframe UL_PUCCH self-collision.
        auto cqi = Create<EmtcCqiReportMessage>();
        cqi->rnti = m_rnti;
        cqi->rsrpDbm = m_phy->GetLastRsrpDbm();
        cqi->sinrDb = m_phy->GetLastSinrDb();
        EmtcCommon::SelectMcsAndRepetitions(cqi->sinrDb,
                                            m_phy->GetUeCategory(),
                                            m_ceMode,
                                            cqi->recommendedMcs,
                                            cqi->recommendedReps);
        if (m_phy->SendUlControl(cqi, 0, pucchReps, m_ceMode) || ulBufBytes == 0)
        {
            m_sendCqiOnNextPeriodicTick = false;
        }
    }

    Time nextPeriod = m_bsrPeriod;
    if (m_phy->GetSib31Config().ntnEnabled)
    {
        // Rel-17 NTN retxBSR-Timer extension: scale periodic BSR with K_offset to prevent
        // duplicate BSR over-granting during long LEO/GEO RTT.
        nextPeriod = std::max(m_bsrPeriod,
                              MilliSeconds(m_phy->GetSib31Config().kCellOffsetMs + 20));
    }
    m_bsrEvent = Simulator::Schedule(nextPeriod, &EmtcUeMac::SendPeriodicBsrAndCqi, this);
}

void
EmtcUeMac::CancelPendingTaCommands()
{
    if (m_pendingTaEvents.empty())
    {
        return;
    }
    std::map<uint64_t, EventId> pending;
    pending.swap(m_pendingTaEvents);
    for (auto& kv : pending)
    {
        kv.second.Cancel();
    }
}

void
EmtcUeMac::ApplyDeferredTaCommand(uint64_t seq, uint16_t expectedRnti, double taAdjustmentUs)
{
    m_pendingTaEvents.erase(seq);
    if (!m_phy || m_rachState != RachState::CONNECTED || m_rnti == 0 || m_rnti != expectedRnti)
    {
        return;
    }
    m_phy->ApplyClosedLoopTaAdjustment(taAdjustmentUs);
    ++m_appliedTaCommands;
}

void
EmtcUeMac::OnDlDataRx(uint8_t harqProcId,
                      bool decodedOk,
                      Ptr<PacketBurst> burst,
                      double combinedSinrDb,
                      double bler,
                      uint16_t repetitions)
{
    (void)bler;
    (void)repetitions;

    // 3GPP TS 36.321 Sec. 5.3.1: only process DL-SCH TB and transmit HARQ feedback
    // when a matching MPDCCH DL assignment was decoded for this HARQ process.
    auto it = m_activeDlGrants.find(harqProcId);
    if (it == m_activeDlGrants.end())
    {
        return;
    }

    EmtcSchedulingGrant grant = it->second;
    m_activeDlGrants.erase(it);

    if (decodedOk && burst && m_dlRlc)
    {
        m_dlRlc->ReceiveTransportBlock(burst);
    }

    // Send PUCCH HARQ-ACK/NACK if expected grant has HARQ feedback enabled (Rel-17 configurable).
    if (grant.harqFeedbackEnabled && m_phy && m_rachState == RachState::CONNECTED)
    {
        auto fb = Create<EmtcHarqFeedbackMessage>();
        fb->rnti = m_rnti;
        fb->harqProcessId = harqProcId;
        fb->ack = decodedOk;
        fb->measuredSinrDb = combinedSinrDb;
        m_phy->SendUlControl(fb, grant.harqFeedbackAbsSf, grant.pucchRepetitions, grant.ceMode);
    }
}

void
EmtcUeMac::OnDlCtrlRx(Ptr<EmtcControlMessage> msg, double rsrpDbm, double sinrDb)
{
    (void)sinrDb;
    if (!msg || !m_phy)
    {
        return;
    }

    switch (msg->GetMessageType())
    {
    case EmtcControlMessage::MessageType::SIB1_BR: {
        auto sib1 = DynamicCast<EmtcSib1BrMessage>(msg);
        if (sib1 && !sib1->rachCeLevels.empty())
        {
            m_rachCeConfigs = sib1->rachCeLevels;
        }
        break;
    }
    case EmtcControlMessage::MessageType::MPDCCH_DL_DCI: {
        auto dci = DynamicCast<EmtcMpdcchDciMessage>(msg);
        if (dci && !dci->grant.isRar && !dci->grant.isMsg4 &&
            m_rachState == RachState::CONNECTED && m_rnti != 0 && dci->grant.rnti == m_rnti)
        {
            if (m_dlHarq && dci->grant.harqProcessId < m_dlHarq->GetNumProcesses())
            {
                m_dlHarq->SetProcessFeedbackEnabled(dci->grant.harqProcessId,
                                                    dci->grant.harqFeedbackEnabled);
            }
            m_activeDlGrants[dci->grant.harqProcessId] = dci->grant;
        }
        break;
    }
    case EmtcControlMessage::MessageType::MPDCCH_UL_DCI: {
        auto dci = DynamicCast<EmtcMpdcchDciMessage>(msg);
        if (!dci || m_rachState != RachState::CONNECTED || m_rnti == 0 ||
            dci->grant.rnti != m_rnti)
        {
            return;
        }
        const auto& grant = dci->grant;
        if (!m_phy->IsUlSynchronized())
        {
            // 3GPP TS 36.321 Sec. 5.2 / Sec. 5.4.2.1 & TS 36.331 Sec. 5.2.2.25:
            // suspend UL-SCH transmission while NTN UL synchronization (T317) is invalid
            // without dequeuing UL RLC SDUs. Invalidate any pre-outage UL HARQ buffer
            // superseded by a Mode B grant or a toggled NDI so 1-bit NDI wrap after
            // OTA SIB31 recovery cannot retransmit a stale TB.
            if (!grant.harqFeedbackEnabled)
            {
                m_ulHarqBuffers.erase(grant.harqProcessId);
            }
            else
            {
                auto bufIt = m_ulHarqBuffers.find(grant.harqProcessId);
                if (bufIt != m_ulHarqBuffers.end() && bufIt->second.first != grant.ndi)
                {
                    m_ulHarqBuffers.erase(bufIt);
                }
            }
            NS_LOG_LOGIC("UE RNTI=" << m_rnti << " suspending UL grant (harq="
                                    << static_cast<uint32_t>(grant.harqProcessId)
                                    << ") while UL synchronization (T317) is invalid");
            return;
        }
        Ptr<PacketBurst> burst;

        if (!grant.harqFeedbackEnabled)
        {
            // 3GPP TS 36.321 Sec. 5.4.2.1 (Rel-17 UL HARQ Mode B): treat every UL grant as a
            // new transmission; never retransmit a stale buffered TB on wrapped 1-bit NDI.
            m_ulHarqBuffers.erase(grant.harqProcessId);
            if (m_ulRlc)
            {
                burst = m_ulRlc->BuildTransportBlock(grant.tbsBytes);
            }
        }
        else
        {
            auto bufIt = m_ulHarqBuffers.find(grant.harqProcessId);
            if (bufIt != m_ulHarqBuffers.end() && bufIt->second.first == grant.ndi &&
                bufIt->second.second)
            {
                // HARQ retransmission of previously buffered TB (UL HARQ Mode A).
                burst = bufIt->second.second->Copy();
            }
            else if (m_ulRlc)
            {
                burst = m_ulRlc->BuildTransportBlock(grant.tbsBytes);
                if (burst)
                {
                    m_ulHarqBuffers[grant.harqProcessId] = {grant.ndi, burst->Copy()};
                }
                else
                {
                    m_ulHarqBuffers.erase(grant.harqProcessId);
                }
            }
        }

        if (burst)
        {
            // Piggyback updated remaining BSR on UL PUSCH carrying real data.
            std::list<Ptr<EmtcControlMessage>> piggyback;
            if (m_ulRlc)
            {
                auto bsr = Create<EmtcBsrMessage>();
                bsr->rnti = m_rnti;
                bsr->bufferBytes = m_ulRlc->GetBufferBytes();
                piggyback.push_back(bsr);
            }
            if (m_phy->SendUlData(grant, burst, piggyback))
            {
                // 3GPP TS 36.321 Sec. 5.4.4: cancel pending SR once a MAC PDU carrying BSR
                // is transmitted on UL-SCH.
                m_pendingRegularBsr = false;
                m_bsrRetryEvent.Cancel();
            }
        }
        break;
    }
    case EmtcControlMessage::MessageType::RACH_RAR: {
        if (m_rachState != RachState::WAIT_RAR)
        {
            return;
        }
        auto rar = DynamicCast<EmtcRachRarMessage>(msg);
        if (!rar || rar->preambleId != m_pendingPreambleId)
        {
            return;
        }
        m_rarTimeoutEvent.Cancel();
        m_tempCRnti = rar->tempCRnti;
        m_phy->SetRnti(m_tempCRnti);
        m_phy->ApplyClosedLoopTaAdjustment(rar->timingAdvanceUs);

        // Transmit Msg3 RRCConnectionRequest on granted PUSCH resource.
        // 3GPP TS 36.213 Sec. 7.2: report per-subframe effective DL SINR for initial link
        // adaptation rather than the repetition-combined RAR decoding SINR passed in sinrDb.
        auto msg3 = Create<EmtcRrcConnRequestMessage>();
        msg3->imsi = m_imsi;
        msg3->tempCRnti = m_tempCRnti;
        msg3->ueCategory = m_phy->GetUeCategory();
        msg3->duplexMode = m_phy->GetDuplexMode();
        msg3->ceLevel = m_ceLevel;
        msg3->measuredRsrpDbm = rsrpDbm;
        msg3->measuredSinrDb = m_phy->GetLastSinrDb();

        m_rachState = RachState::WAIT_MSG4;
        m_phy->SendUlData(rar->msg3Grant, nullptr, {msg3});

        uint8_t idx = std::min<uint8_t>(static_cast<uint8_t>(m_ceLevel),
                                        static_cast<uint8_t>(m_rachCeConfigs.size() - 1));
        const auto& cfg = m_rachCeConfigs[idx];
        const auto& sib31 = m_phy->GetSib31Config();
        uint32_t contMs = cfg.contentionResolutionTimerMs + cfg.msg3Repetitions +
                          cfg.mpdcchRepetitions + 4 + cfg.msg4Repetitions +
                          (sib31.ntnEnabled ? (2 * sib31.kCellOffsetMs + 30) : 20);
        m_contentionTimeoutEvent.Cancel();
        m_contentionTimeoutEvent =
            Simulator::Schedule(MilliSeconds(contMs),
                                &EmtcUeMac::OnContentionResolutionTimeout,
                                this);
        break;
    }
    case EmtcControlMessage::MessageType::RRC_CONN_SETUP: {
        if (m_rachState != RachState::WAIT_MSG4)
        {
            return;
        }
        auto msg4 = DynamicCast<EmtcRrcConnSetupMessage>(msg);
        if (!msg4 || msg4->imsi != m_imsi)
        {
            return;
        }
        m_contentionTimeoutEvent.Cancel();
        m_bsrRetryEvent.Cancel();
        m_activeDlGrants.clear();
        m_rnti = msg4->rnti;
        m_ceMode = msg4->ceMode;
        m_rachState = RachState::CONNECTED;
        m_sendCqiOnNextPeriodicTick = false;
        m_pendingRegularBsr = false;
        m_phy->SetRnti(m_rnti);

        if (m_dlHarq)
        {
            EmtcDuplexMode duplex = m_phy ? m_phy->GetDuplexMode() : EmtcDuplexMode::HD_FDD;
            uint8_t maxDlHarq =
                EmtcCommon::GetMaxHarqProcesses(msg4->ceMode, duplex, EmtcDirection::DOWNLINK);
            uint8_t nHarq = std::clamp<uint8_t>(msg4->numHarqProcesses, 1, maxDlHarq);
            m_dlHarq->Configure(nHarq, 3, msg4->harqFeedbackEnabled);
        }
        if (!m_bsrEvent.IsPending())
        {
            m_bsrEvent = Simulator::Schedule(m_bsrPeriod, &EmtcUeMac::SendPeriodicBsrAndCqi, this);
        }

        if (!m_rachResultCb.IsNull())
        {
            m_rachResultCb(true,
                           m_rnti,
                           m_ceLevel,
                           m_ceMode,
                           m_procedureRachAttempts,
                           Simulator::Now() - m_rachStartTime);
        }
        break;
    }
    case EmtcControlMessage::MessageType::TA_COMMAND: {
        auto ta = DynamicCast<EmtcTaCommandMessage>(msg);
        if (ta && m_rachState == RachState::CONNECTED && m_rnti != 0 && ta->rnti == m_rnti)
        {
            uint64_t nowSf = static_cast<uint64_t>(Simulator::Now().GetMilliSeconds());
            uint64_t delaySf = (ta->activationAbsSf > nowSf) ? (ta->activationAbsSf - nowSf) : 0;
            const uint64_t seq = ++m_nextTaEventSeq;
            m_pendingTaEvents[seq] = Simulator::Schedule(MilliSeconds(delaySf),
                                                         &EmtcUeMac::ApplyDeferredTaCommand,
                                                         this,
                                                         seq,
                                                         m_rnti,
                                                         ta->taAdjustmentUs);
        }
        break;
    }
    case EmtcControlMessage::MessageType::PAGING: {
        auto paging = DynamicCast<EmtcPagingMessage>(msg);
        if (paging && (paging->imsi == m_imsi || (m_rnti != 0 && paging->rnti == m_rnti)))
        {
            if (!m_pagingRxCb.IsNull())
            {
                m_pagingRxCb();
            }
        }
        break;
    }
    default:
        break;
    }
}

int64_t
EmtcUeMac::AssignStreams(int64_t stream)
{
    m_rng->SetStream(stream);
    return 1;
}

void
EmtcUeMac::SetRachResultCallback(UeRachResultCallback cb)
{
    m_rachResultCb = cb;
}

void
EmtcUeMac::SetPagingRxCallback(PagingRxCallback cb)
{
    m_pagingRxCb = cb;
}

uint32_t
EmtcUeMac::GetRachAttempts() const
{
    return m_totalRachAttempts;
}

EmtcCeLevel
EmtcUeMac::GetCurrentCeLevel() const
{
    return m_ceLevel;
}

EmtcCeMode
EmtcUeMac::GetCurrentCeMode() const
{
    return m_ceMode;
}

uint64_t
EmtcUeMac::GetAppliedTaCommands() const
{
    return m_appliedTaCommands;
}

} // namespace ns3
