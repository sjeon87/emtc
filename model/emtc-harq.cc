/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-harq.h"

#include "ns3/abort.h"
#include "ns3/log.h"
#include "ns3/uinteger.h"

#include <algorithm>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcHarqEntity");

NS_OBJECT_ENSURE_REGISTERED(EmtcHarqEntity);

namespace
{

/**
 * @brief Compute the eNB-timeline release end subframe for a Rel-17 NTN UL HARQ Mode B grant
 *        (3GPP TR 36.763 Sec. 7.3.1.2 / TS 36.321 Sec. 5.4.2.1).
 *
 * In UL HARQ Mode B, the eNB reuses the HARQ process once MPDCCH UL grant dispatch completes,
 * without waiting for the K_offset-delayed UE PUSCH arrival or terrestrial +4 PUSCH offset.
 *
 * @param grant UL scheduling grant.
 * @return Last subframe of eNB UL grant dispatch (inclusive).
 */
uint64_t
ComputeModeBUlReleaseEndAbsSf(const EmtcSchedulingGrant& grant)
{
    if (grant.mpdcchEndAbsSf > 0 || grant.mpdcchStartAbsSf > 0 ||
        grant.dataStartAbsSf <= static_cast<uint64_t>(4) + grant.kOffsetMs)
    {
        return std::max(grant.mpdcchStartAbsSf, grant.mpdcchEndAbsSf);
    }
    return grant.dataStartAbsSf - static_cast<uint64_t>(4) - grant.kOffsetMs;
}

} // namespace

TypeId
EmtcHarqEntity::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcHarqEntity")
                            .SetParent<Object>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcHarqEntity>()
                            .AddAttribute(
                                "NumProcesses",
                                "Number of LTE eMTC HARQ processes (1..10; CE Mode A: up to 10 "
                                "DL HD-FDD / 8 DL FD-FDD and UL, CE Mode B: 2)",
                                UintegerValue(8),
                                MakeUintegerAccessor(&EmtcHarqEntity::m_numProcesses),
                                MakeUintegerChecker<uint8_t>(1, EMTC_MAX_HARQ_PROCESSES))
                            .AddAttribute("MaxRetx",
                                          "Maximum HARQ retransmissions before dropping TB",
                                          UintegerValue(3),
                                          MakeUintegerAccessor(&EmtcHarqEntity::m_maxRetx),
                                          MakeUintegerChecker<uint8_t>(0, 16));
    return tid;
}

EmtcHarqEntity::EmtcHarqEntity()
{
    NS_LOG_FUNCTION(this);
    Configure(m_numProcesses, m_maxRetx, true);
}

EmtcHarqEntity::~EmtcHarqEntity()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcHarqEntity::Configure(uint8_t numProcesses, uint8_t maxRetx, bool defaultFeedbackEnabled)
{
    NS_LOG_FUNCTION(this << static_cast<uint32_t>(numProcesses) << static_cast<uint32_t>(maxRetx)
                         << defaultFeedbackEnabled);
    m_numProcesses = std::clamp<uint8_t>(numProcesses, 1, EMTC_MAX_HARQ_PROCESSES);
    m_maxRetx = maxRetx;
    m_nextAllocCursor = 0;

    m_txProcesses.clear();
    m_rxProcesses.clear();
    m_disabledUlOccasions.clear();
    m_txProcesses.resize(m_numProcesses);
    m_rxProcesses.resize(m_numProcesses);
    m_disabledUlOccasions.resize(m_numProcesses);

    for (uint8_t i = 0; i < m_numProcesses; ++i)
    {
        m_txProcesses[i].processId = i;
        m_txProcesses[i].state = EmtcHarqTxState::IDLE;
        m_txProcesses[i].feedbackEnabled = defaultFeedbackEnabled;
        m_txProcesses[i].maxRetx = m_maxRetx;
        m_rxProcesses[i].processId = i;
    }
}

void
EmtcHarqEntity::SetProcessFeedbackEnabled(uint8_t processId, bool enabled)
{
    NS_ABORT_MSG_IF(processId >= m_numProcesses, "HARQ processId out of range");
    auto& proc = m_txProcesses[processId];
    proc.feedbackEnabled = enabled;

    if (!enabled)
    {
        ClearRxSoftBuffer(processId);
        if ((proc.state == EmtcHarqTxState::TRANSMITTING ||
             proc.state == EmtcHarqTxState::AWAITING_FEEDBACK) &&
            proc.lastGrant.direction == EmtcDirection::UPLINK &&
            proc.lastGrant.harqFeedbackEnabled)
        {
            RecordDisabledUlOccasion(processId,
                                     proc.lastGrant.dataStartAbsSf,
                                     proc.lastGrant.dataEndAbsSf);
        }

        if (proc.state == EmtcHarqTxState::AWAITING_FEEDBACK ||
            proc.state == EmtcHarqTxState::RETX_REQUIRED)
        {
            proc.lastGrant.harqFeedbackEnabled = false;
            proc.state = EmtcHarqTxState::IDLE;
            proc.payloadBurst = nullptr;
            proc.retxCount = 0;
        }
        else if (proc.state == EmtcHarqTxState::TRANSMITTING)
        {
            proc.lastGrant.harqFeedbackEnabled = false;
            proc.payloadBurst = nullptr;
            proc.retxCount = 0;
            if (proc.lastGrant.direction == EmtcDirection::UPLINK)
            {
                proc.txEndAbsSf = ComputeModeBUlReleaseEndAbsSf(proc.lastGrant);
                proc.feedbackDueAbsSf = proc.txEndAbsSf;
            }
        }
    }
}

void
EmtcHarqEntity::SetAllFeedbackEnabled(bool enabled)
{
    for (uint8_t i = 0; i < m_numProcesses; ++i)
    {
        SetProcessFeedbackEnabled(i, enabled);
    }
}

uint8_t
EmtcHarqEntity::GetNumProcesses() const
{
    return m_numProcesses;
}

bool
EmtcHarqEntity::IsProcessFeedbackEnabled(uint8_t processId) const
{
    NS_ABORT_MSG_IF(processId >= m_numProcesses, "HARQ processId out of range");
    return m_txProcesses[processId].feedbackEnabled;
}

void
EmtcHarqEntity::UpdateSubframe(uint64_t currentAbsSf)
{
    // Retain in-flight Mode B/downgraded UL PUSCH windows past dataEndAbsSf to cover
    // feeder/HD-FDD arrival slip before pruning unarrived occasions.
    constexpr uint64_t kDisabledUlOccasionRetentionSf = 64;
    for (auto& occasions : m_disabledUlOccasions)
    {
        occasions.erase(
            std::remove_if(occasions.begin(),
                           occasions.end(),
                           [currentAbsSf](const EmtcDisabledUlOccasion& occ) {
                               return currentAbsSf > occ.dataEndAbsSf &&
                                      (currentAbsSf - occ.dataEndAbsSf) >
                                          kDisabledUlOccasionRetentionSf;
                           }),
            occasions.end());
    }

    for (auto& proc : m_txProcesses)
    {
        const bool grantFeedbackEnabled =
            proc.feedbackEnabled && proc.lastGrant.harqFeedbackEnabled;
        if (proc.state == EmtcHarqTxState::TRANSMITTING && currentAbsSf > proc.txEndAbsSf)
        {
            if (!grantFeedbackEnabled)
            {
                // Rel-17 HARQ feedback disabled (Mode B): immediately release process once
                // eNB transmission (PDSCH for DL, MPDCCH grant dispatch for UL) completes.
                proc.state = EmtcHarqTxState::IDLE;
                proc.payloadBurst = nullptr;
                proc.retxCount = 0;
            }
            else
            {
                proc.state = EmtcHarqTxState::AWAITING_FEEDBACK;
            }
        }
        else if (proc.state == EmtcHarqTxState::AWAITING_FEEDBACK)
        {
            if (!grantFeedbackEnabled)
            {
                proc.state = EmtcHarqTxState::IDLE;
                proc.payloadBurst = nullptr;
                proc.retxCount = 0;
            }
            else if (currentAbsSf > proc.feedbackDueAbsSf + 4)
            {
                // Feedback missing / lost (e.g., PUCCH error or MPDCCH loss): treat as NACK.
                NS_LOG_LOGIC("HARQ proc " << static_cast<uint32_t>(proc.processId)
                                          << " feedback timeout at sf=" << currentAbsSf);
                ReceiveFeedback(proc.processId, false);
            }
        }
    }
}

std::optional<uint8_t>
EmtcHarqEntity::GetPendingRetxProcess() const
{
    for (const auto& proc : m_txProcesses)
    {
        if (proc.state == EmtcHarqTxState::RETX_REQUIRED && proc.feedbackEnabled)
        {
            return proc.processId;
        }
    }
    return std::nullopt;
}

std::optional<uint8_t>
EmtcHarqEntity::PeekIdleProcess() const
{
    for (uint8_t offset = 0; offset < m_numProcesses; ++offset)
    {
        uint8_t idx = static_cast<uint8_t>((m_nextAllocCursor + offset) % m_numProcesses);
        if (m_txProcesses[idx].state == EmtcHarqTxState::IDLE)
        {
            return idx;
        }
    }
    return std::nullopt;
}

std::optional<uint8_t>
EmtcHarqEntity::PeekIdleProcessWithFeedbackDisabled() const
{
    for (uint8_t offset = 0; offset < m_numProcesses; ++offset)
    {
        uint8_t idx = static_cast<uint8_t>((m_nextAllocCursor + offset) % m_numProcesses);
        if (m_txProcesses[idx].state == EmtcHarqTxState::IDLE &&
            !m_txProcesses[idx].feedbackEnabled)
        {
            return idx;
        }
    }
    return std::nullopt;
}

bool
EmtcHarqEntity::AllocateSpecificIdleProcess(uint8_t processId)
{
    if (processId >= m_numProcesses || m_txProcesses[processId].state != EmtcHarqTxState::IDLE)
    {
        return false;
    }
    m_nextAllocCursor = static_cast<uint8_t>((processId + 1) % m_numProcesses);
    return true;
}

std::optional<uint8_t>
EmtcHarqEntity::AllocateIdleProcess()
{
    auto idx = PeekIdleProcess();
    if (idx.has_value())
    {
        AllocateSpecificIdleProcess(*idx);
    }
    return idx;
}

void
EmtcHarqEntity::StartNewTransmission(uint8_t processId,
                                     const EmtcSchedulingGrant& grant,
                                     Ptr<PacketBurst> burst)
{
    NS_ABORT_MSG_IF(processId >= m_numProcesses, "HARQ processId out of range");
    auto& proc = m_txProcesses[processId];
    proc.state = EmtcHarqTxState::TRANSMITTING;
    proc.ndi = !proc.ndi;
    proc.retxCount = 0;
    proc.feedbackEnabled = grant.harqFeedbackEnabled;
    proc.txEndAbsSf = (!proc.feedbackEnabled && grant.direction == EmtcDirection::UPLINK)
                          ? ComputeModeBUlReleaseEndAbsSf(grant)
                          : grant.dataEndAbsSf;
    proc.feedbackDueAbsSf = proc.feedbackEnabled ? grant.harqFeedbackAbsSf : proc.txEndAbsSf;
    proc.lastGrant = grant;
    proc.payloadBurst = (proc.feedbackEnabled && burst) ? burst->Copy() : nullptr;

    ClearRxSoftBuffer(processId);
    ++m_stats.newTxCount;
    if (!proc.feedbackEnabled)
    {
        if (grant.direction == EmtcDirection::UPLINK)
        {
            RecordDisabledUlOccasion(processId, grant.dataStartAbsSf, grant.dataEndAbsSf);
        }
        ++m_stats.feedbackDisabledTxCount;
    }
}

Ptr<PacketBurst>
EmtcHarqEntity::StartRetransmission(uint8_t processId, const EmtcSchedulingGrant& grant)
{
    NS_ABORT_MSG_IF(processId >= m_numProcesses, "HARQ processId out of range");
    auto& proc = m_txProcesses[processId];
    NS_ABORT_MSG_IF(proc.state != EmtcHarqTxState::RETX_REQUIRED,
                    "HARQ process not in RETX_REQUIRED state");

    proc.state = EmtcHarqTxState::TRANSMITTING;
    ++proc.retxCount;
    proc.txEndAbsSf = grant.dataEndAbsSf;
    proc.feedbackDueAbsSf = grant.harqFeedbackAbsSf;
    proc.lastGrant = grant;
    proc.lastGrant.harqFeedbackEnabled = proc.feedbackEnabled;

    ++m_stats.retxCount;
    return proc.payloadBurst ? proc.payloadBurst->Copy() : nullptr;
}

void
EmtcHarqEntity::ReceiveFeedback(uint8_t processId, bool ack)
{
    if (processId >= m_numProcesses)
    {
        return;
    }
    auto& proc = m_txProcesses[processId];
    if (proc.state == EmtcHarqTxState::IDLE || !proc.feedbackEnabled ||
        !proc.lastGrant.harqFeedbackEnabled)
    {
        return;
    }

    if (ack)
    {
        ++m_stats.ackCount;
        proc.state = EmtcHarqTxState::IDLE;
        proc.payloadBurst = nullptr;
        proc.retxCount = 0;
    }
    else
    {
        ++m_stats.nackCount;
        if (proc.retxCount >= proc.maxRetx || !proc.payloadBurst)
        {
            ++m_stats.maxRetxDrops;
            proc.state = EmtcHarqTxState::IDLE;
            proc.payloadBurst = nullptr;
            proc.retxCount = 0;
            ClearRxSoftBuffer(processId);
        }
        else
        {
            proc.state = EmtcHarqTxState::RETX_REQUIRED;
        }
    }
}

bool
EmtcHarqEntity::IsStalled() const
{
    for (const auto& proc : m_txProcesses)
    {
        if (proc.state == EmtcHarqTxState::IDLE || proc.state == EmtcHarqTxState::RETX_REQUIRED)
        {
            return false;
        }
    }
    return true;
}

void
EmtcHarqEntity::RecordStallSubframe()
{
    ++m_stats.stallSubframes;
}

const EmtcHarqTxProcess&
EmtcHarqEntity::GetTxProcess(uint8_t processId) const
{
    NS_ABORT_MSG_IF(processId >= m_numProcesses, "HARQ processId out of range");
    return m_txProcesses[processId];
}

bool
EmtcHarqEntity::IsDisabledUlOccasion(uint8_t processId, uint64_t logicalSubframe) const
{
    if (processId >= m_numProcesses)
    {
        return false;
    }
    for (const auto& occ : m_disabledUlOccasions[processId])
    {
        if (occ.dataStartAbsSf == logicalSubframe)
        {
            return true;
        }
    }
    return false;
}

bool
EmtcHarqEntity::ShouldUseUlRxSoftBuffer(uint8_t processId, uint64_t logicalSubframe) const
{
    if (processId >= m_numProcesses)
    {
        return false;
    }
    if (IsDisabledUlOccasion(processId, logicalSubframe))
    {
        return false;
    }
    const auto& proc = m_txProcesses[processId];
    if (!proc.feedbackEnabled)
    {
        return false;
    }
    if (proc.state == EmtcHarqTxState::TRANSMITTING ||
        proc.state == EmtcHarqTxState::AWAITING_FEEDBACK)
    {
        return proc.lastGrant.harqFeedbackEnabled &&
               proc.lastGrant.direction == EmtcDirection::UPLINK &&
               proc.lastGrant.dataStartAbsSf == logicalSubframe;
    }
    if (proc.state == EmtcHarqTxState::RETX_REQUIRED)
    {
        return false;
    }
    // proc.state == IDLE, feedback enabled, and not a tracked disabled UL occasion:
    // preserve direct PHY Mode A soft-combining probes.
    return true;
}

bool
EmtcHarqEntity::IsUlRxFeedbackEligible(uint8_t processId, uint64_t logicalSubframe) const
{
    if (processId >= m_numProcesses)
    {
        return false;
    }
    if (IsDisabledUlOccasion(processId, logicalSubframe))
    {
        return false;
    }
    const auto& proc = m_txProcesses[processId];
    if (!proc.feedbackEnabled || !proc.lastGrant.harqFeedbackEnabled)
    {
        return false;
    }
    if (proc.state != EmtcHarqTxState::TRANSMITTING &&
        proc.state != EmtcHarqTxState::AWAITING_FEEDBACK)
    {
        return false;
    }
    return proc.lastGrant.direction == EmtcDirection::UPLINK &&
           proc.lastGrant.dataStartAbsSf == logicalSubframe;
}

void
EmtcHarqEntity::RecordDisabledUlOccasion(uint8_t processId,
                                         uint64_t dataStartAbsSf,
                                         uint64_t dataEndAbsSf)
{
    auto& list = m_disabledUlOccasions[processId];
    for (auto& occ : list)
    {
        if (occ.dataStartAbsSf == dataStartAbsSf)
        {
            occ.dataEndAbsSf = std::max(occ.dataEndAbsSf, dataEndAbsSf);
            return;
        }
    }
    list.push_back(EmtcDisabledUlOccasion{dataStartAbsSf, dataEndAbsSf});
}

std::pair<double, uint8_t>
EmtcHarqEntity::UpdateRxSoftBuffer(uint8_t processId, bool ndi, double bundleSinrLinear)
{
    NS_ABORT_MSG_IF(processId >= m_numProcesses, "HARQ processId out of range");
    auto& rx = m_rxProcesses[processId];

    if (!m_txProcesses[processId].feedbackEnabled)
    {
        // Rel-17 HARQ feedback disabled (Mode B): every TB is independent; never soft-combine
        // across TBs even if 1-bit NDI wraps to the same value.
        ClearRxSoftBuffer(processId);
        return {std::max(0.0, bundleSinrLinear), 0};
    }

    if (!rx.hasPendingSoftBuffer || rx.lastNdi != ndi)
    {
        rx.combinedSinrLinear = std::max(0.0, bundleSinrLinear);
        rx.retxCount = 0;
        rx.lastNdi = ndi;
        rx.hasPendingSoftBuffer = true;
    }
    else
    {
        rx.combinedSinrLinear += std::max(0.0, bundleSinrLinear);
        ++rx.retxCount;
    }

    return {rx.combinedSinrLinear, rx.retxCount};
}

void
EmtcHarqEntity::ClearRxSoftBuffer(uint8_t processId)
{
    if (processId >= m_numProcesses)
    {
        return;
    }
    m_rxProcesses[processId].combinedSinrLinear = 0.0;
    m_rxProcesses[processId].retxCount = 0;
    m_rxProcesses[processId].lastNdi = false;
    m_rxProcesses[processId].hasPendingSoftBuffer = false;
}

void
EmtcHarqEntity::ClearAllRxSoftBuffers()
{
    for (uint8_t i = 0; i < m_numProcesses; ++i)
    {
        ClearRxSoftBuffer(i);
    }
}

EmtcHarqStats
EmtcHarqEntity::GetStats() const
{
    return m_stats;
}

} // namespace ns3
