/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-scheduler.h"

#include "ns3/log.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcScheduler");

NS_OBJECT_ENSURE_REGISTERED(EmtcScheduler);
NS_OBJECT_ENSURE_REGISTERED(EmtcRrScheduler);
NS_OBJECT_ENSURE_REGISTERED(EmtcPfScheduler);
NS_OBJECT_ENSURE_REGISTERED(EmtcCeAwareScheduler);

namespace
{

/**
 * @brief Check whether any busy subframe for @p rnti falls within [startSf, endSf].
 *
 * @param busyMap Per-RNTI set of busy UE-local subframes.
 * @param rnti UE C-RNTI.
 * @param startSf First UE-local subframe (inclusive).
 * @param endSf Last UE-local subframe (inclusive).
 * @return True if at least one busy subframe overlaps [startSf, endSf].
 */
bool
HasUeBusyOverlap(const std::map<uint16_t, std::set<uint64_t>>& busyMap,
                 uint16_t rnti,
                 uint64_t startSf,
                 uint64_t endSf)
{
    auto it = busyMap.find(rnti);
    if (it == busyMap.end() || it->second.empty())
    {
        return false;
    }
    auto lb = it->second.lower_bound(startSf);
    return (lb != it->second.end() && *lb <= endSf);
}

} // namespace

TypeId
EmtcScheduler::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcScheduler").SetParent<Object>().SetGroupName("Emtc");
    return tid;
}

EmtcScheduler::EmtcScheduler()
{
    NS_LOG_FUNCTION(this);
}

EmtcScheduler::~EmtcScheduler()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcScheduler::ConfigureCell(uint16_t systemPrbs, uint16_t maxUlContTxMs, uint16_t ulResyncGapMs)
{
    m_systemPrbs = EmtcCommon::ValidateSystemPrbs(systemPrbs);
    m_numNarrowbands = EmtcCommon::GetNumNarrowbands(m_systemPrbs);
    m_maxUlContTxMs = maxUlContTxMs;
    m_ulResyncGapMs = ulResyncGapMs;
}

void
EmtcScheduler::PruneOldReservations(uint64_t currentAbsSf)
{
    while (!m_dlNbBitmap.empty() && m_dlNbBitmap.begin()->first < currentAbsSf)
    {
        m_dlNbBitmap.erase(m_dlNbBitmap.begin());
    }
    while (!m_ulNbBitmap.empty() && m_ulNbBitmap.begin()->first < currentAbsSf)
    {
        m_ulNbBitmap.erase(m_ulNbBitmap.begin());
    }
    uint64_t cutoff = (currentAbsSf > 1000) ? (currentAbsSf - 1000) : 0;
    for (auto* busyMap : {&m_ueLocalDlBusySf, &m_ueLocalUlBusySf})
    {
        for (auto& kv : *busyMap)
        {
            auto& s = kv.second;
            while (!s.empty() && *s.begin() < cutoff)
            {
                s.erase(s.begin());
            }
        }
    }
}

void
EmtcScheduler::ConfigureSibBroadcast(uint64_t nextStartAbsSf,
                                     uint64_t intervalSubframes,
                                     uint16_t repetitions)
{
    if (repetitions == 0 || intervalSubframes == 0)
    {
        m_sibPeriodicEnabled = false;
        m_nextPeriodicSibSf = 0;
        m_sibIntervalSf = 0;
        m_sibReps = 0;
        return;
    }
    m_sibPeriodicEnabled = true;
    m_nextPeriodicSibSf = nextStartAbsSf;
    m_sibIntervalSf = std::max<uint64_t>(intervalSubframes, repetitions);
    m_sibReps = repetitions;
}

bool
EmtcScheduler::IsPeriodicDlSibBusy(uint64_t sf) const
{
    if (!m_sibPeriodicEnabled || m_sibReps == 0 || m_sibIntervalSf == 0 || sf < m_nextPeriodicSibSf)
    {
        return false;
    }
    const uint64_t offsetInPeriod = (sf - m_nextPeriodicSibSf) % m_sibIntervalSf;
    return offsetInPeriod < m_sibReps;
}

uint64_t
EmtcScheduler::GetPeriodicSibFreeGapSubframes() const
{
    if (!m_sibPeriodicEnabled || m_sibReps == 0 || m_sibIntervalSf == 0)
    {
        return std::numeric_limits<uint64_t>::max();
    }
    return (m_sibIntervalSf > m_sibReps) ? (m_sibIntervalSf - m_sibReps) : 0;
}

bool
EmtcScheduler::AreNarrowbandsFree(EmtcDirection dir,
                                  uint8_t startNb,
                                  uint8_t numNbs,
                                  uint64_t startSf,
                                  uint64_t endSf,
                                  bool hoppingEnabled,
                                  uint16_t hopInterval,
                                  uint8_t hopOffset,
                                  bool ignorePeriodicSib) const
{
    const auto& bitmap = (dir == EmtcDirection::DOWNLINK) ? m_dlNbBitmap : m_ulNbBitmap;
    for (uint64_t sf = startSf; sf <= endSf; ++sf)
    {
        uint32_t busyMask = 0;
        auto it = bitmap.find(sf);
        if (it != bitmap.end())
        {
            busyMask = it->second;
        }
        if (dir == EmtcDirection::DOWNLINK && !ignorePeriodicSib && IsPeriodicDlSibBusy(sf))
        {
            busyMask |= 1U;
        }
        if (busyMask == 0)
        {
            continue;
        }
        uint16_t repIdx = static_cast<uint16_t>(sf - startSf);
        uint8_t activeBaseNb = EmtcCommon::ComputeHoppedNarrowband(startNb,
                                                                   repIdx,
                                                                   m_numNarrowbands,
                                                                   hopInterval,
                                                                   hopOffset,
                                                                   hoppingEnabled);
        uint8_t clampedStart =
            std::min<uint8_t>(activeBaseNb, static_cast<uint8_t>(m_numNarrowbands - numNbs));
        for (uint8_t k = 0; k < numNbs; ++k)
        {
            uint32_t mask = 1U << (clampedStart + k);
            if ((busyMask & mask) != 0)
            {
                return false;
            }
        }
    }
    return true;
}

void
EmtcScheduler::MarkNarrowbandsBusy(EmtcDirection dir,
                                   uint8_t startNb,
                                   uint8_t numNbs,
                                   uint64_t startSf,
                                   uint64_t endSf,
                                   bool hoppingEnabled,
                                   uint16_t hopInterval,
                                   uint8_t hopOffset)
{
    auto& bitmap = (dir == EmtcDirection::DOWNLINK) ? m_dlNbBitmap : m_ulNbBitmap;
    for (uint64_t sf = startSf; sf <= endSf; ++sf)
    {
        uint16_t repIdx = static_cast<uint16_t>(sf - startSf);
        uint8_t activeBaseNb = EmtcCommon::ComputeHoppedNarrowband(startNb,
                                                                   repIdx,
                                                                   m_numNarrowbands,
                                                                   hopInterval,
                                                                   hopOffset,
                                                                   hoppingEnabled);
        uint8_t clampedStart =
            std::min<uint8_t>(activeBaseNb, static_cast<uint8_t>(m_numNarrowbands - numNbs));
        uint32_t& bits = bitmap[sf];
        for (uint8_t k = 0; k < numNbs; ++k)
        {
            bits |= (1U << (clampedStart + k));
        }
    }
}

void
EmtcScheduler::ReserveNarrowbands(EmtcDirection dir,
                                  uint8_t startNb,
                                  uint8_t numNbs,
                                  uint64_t startSf,
                                  uint64_t endSf)
{
    MarkNarrowbandsBusy(dir, startNb, numNbs, startSf, endSf, false, 1, 1);
}

std::optional<EmtcNarrowbandWindowAllocation>
EmtcScheduler::AllocateAndReserveNarrowbands(EmtcDirection dir,
                                             uint8_t numNbs,
                                             uint64_t earliestStartSf,
                                             uint16_t durationSf,
                                             uint32_t maxSearchSf)
{
    if (numNbs == 0 || numNbs > m_numNarrowbands)
    {
        return std::nullopt;
    }

    const uint16_t dur = std::max<uint16_t>(1, durationSf);
    const uint8_t maxStartNb = static_cast<uint8_t>(m_numNarrowbands - numNbs);
    const uint64_t sibFreeGap = GetPeriodicSibFreeGapSubframes();
    const bool ignorePeriodicSib =
        (dir == EmtcDirection::DOWNLINK && numNbs == m_numNarrowbands && dur > sibFreeGap);

    for (uint32_t offset = 0; offset <= maxSearchSf; ++offset)
    {
        const uint64_t startSf = earliestStartSf + offset;
        const uint64_t endSf = startSf + dur - 1;
        for (uint8_t nb = 0; nb <= maxStartNb; ++nb)
        {
            if (AreNarrowbandsFree(dir, nb, numNbs, startSf, endSf, false, 1, 1, ignorePeriodicSib))
            {
                MarkNarrowbandsBusy(dir, nb, numNbs, startSf, endSf, false, 1, 1);
                return EmtcNarrowbandWindowAllocation{nb, startSf, endSf};
            }
        }
    }

    return std::nullopt;
}

std::optional<EmtcPairedDlAllocation>
EmtcScheduler::AllocateAndReservePairedDl(uint64_t earliestMpdcchStartSf,
                                          uint16_t mpdcchReps,
                                          uint16_t dataReps,
                                          uint16_t minGapSubframes,
                                          uint32_t maxSearchSf)
{
    if (m_numNarrowbands == 0)
    {
        return std::nullopt;
    }

    const uint16_t mReps = std::max<uint16_t>(1, mpdcchReps);
    const uint16_t dReps = std::max<uint16_t>(1, dataReps);
    const uint16_t gap = std::max<uint16_t>(2, minGapSubframes);
    const uint64_t sibFreeGap = GetPeriodicSibFreeGapSubframes();
    const bool ignoreSibForMpdcch = (m_numNarrowbands == 1 && mReps > sibFreeGap);
    const bool ignoreSibForData = (m_numNarrowbands == 1 && dReps > sibFreeGap);

    // Primary pass: keep tight cross-subframe delay (dataStart = mpdcchEnd + gap), preferring
    // the same narrowband for MPDCCH and PDSCH to avoid RF retuning loss.
    for (uint32_t offset = 0; offset <= maxSearchSf; ++offset)
    {
        const uint64_t mpdcchStart = earliestMpdcchStartSf + offset;
        const uint64_t mpdcchEnd = mpdcchStart + mReps - 1;
        const uint64_t dataStart = mpdcchEnd + gap;
        const uint64_t dataEnd = dataStart + dReps - 1;

        for (uint8_t nb = 0; nb < m_numNarrowbands; ++nb)
        {
            if (AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                   nb,
                                   1,
                                   mpdcchStart,
                                   mpdcchEnd,
                                   false,
                                   1,
                                   1,
                                   ignoreSibForMpdcch) &&
                AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                   nb,
                                   1,
                                   dataStart,
                                   dataEnd,
                                   false,
                                   1,
                                   1,
                                   ignoreSibForData))
            {
                MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                                    nb,
                                    1,
                                    mpdcchStart,
                                    mpdcchEnd,
                                    false,
                                    1,
                                    1);
                MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                                    nb,
                                    1,
                                    dataStart,
                                    dataEnd,
                                    false,
                                    1,
                                    1);
                return EmtcPairedDlAllocation{nb, mpdcchStart, mpdcchEnd, nb, dataStart, dataEnd};
            }
        }

        if (m_numNarrowbands > 1)
        {
            std::optional<uint8_t> mNb;
            std::optional<uint8_t> dNb;
            for (uint8_t nb = 0; nb < m_numNarrowbands; ++nb)
            {
                if (!mNb.has_value() && AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                                           nb,
                                                           1,
                                                           mpdcchStart,
                                                           mpdcchEnd,
                                                           false,
                                                           1,
                                                           1,
                                                           ignoreSibForMpdcch))
                {
                    mNb = nb;
                }
                if (!dNb.has_value() && AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                                           nb,
                                                           1,
                                                           dataStart,
                                                           dataEnd,
                                                           false,
                                                           1,
                                                           1,
                                                           ignoreSibForData))
                {
                    dNb = nb;
                }
                if (mNb.has_value() && dNb.has_value())
                {
                    break;
                }
            }
            if (mNb.has_value() && dNb.has_value())
            {
                MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                                    *mNb,
                                    1,
                                    mpdcchStart,
                                    mpdcchEnd,
                                    false,
                                    1,
                                    1);
                MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                                    *dNb,
                                    1,
                                    dataStart,
                                    dataEnd,
                                    false,
                                    1,
                                    1);
                return EmtcPairedDlAllocation{*mNb,
                                              mpdcchStart,
                                              mpdcchEnd,
                                              *dNb,
                                              dataStart,
                                              dataEnd};
            }
        }
    }

    // Fallback pass: allow extended MPDCCH-to-PDSCH delay (dataStart > mpdcchEnd + gap) when
    // dense reservations block every tight pair within maxSearchSf.
    for (uint32_t offset = 0; offset <= maxSearchSf; ++offset)
    {
        const uint64_t mpdcchStart = earliestMpdcchStartSf + offset;
        const uint64_t mpdcchEnd = mpdcchStart + mReps - 1;
        std::optional<uint8_t> mNb;
        for (uint8_t nb = 0; nb < m_numNarrowbands; ++nb)
        {
            if (AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                   nb,
                                   1,
                                   mpdcchStart,
                                   mpdcchEnd,
                                   false,
                                   1,
                                   1,
                                   ignoreSibForMpdcch))
            {
                mNb = nb;
                break;
            }
        }
        if (!mNb.has_value())
        {
            continue;
        }

        const uint64_t earliestDataStart = mpdcchEnd + gap;
        for (uint32_t dOffset = 0; dOffset <= maxSearchSf; ++dOffset)
        {
            const uint64_t dataStart = earliestDataStart + dOffset;
            const uint64_t dataEnd = dataStart + dReps - 1;
            if (AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                   *mNb,
                                   1,
                                   dataStart,
                                   dataEnd,
                                   false,
                                   1,
                                   1,
                                   ignoreSibForData))
            {
                MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                                    *mNb,
                                    1,
                                    mpdcchStart,
                                    mpdcchEnd,
                                    false,
                                    1,
                                    1);
                MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                                    *mNb,
                                    1,
                                    dataStart,
                                    dataEnd,
                                    false,
                                    1,
                                    1);
                return EmtcPairedDlAllocation{*mNb,
                                              mpdcchStart,
                                              mpdcchEnd,
                                              *mNb,
                                              dataStart,
                                              dataEnd};
            }
            for (uint8_t dNb = 0; dNb < m_numNarrowbands; ++dNb)
            {
                if (dNb == *mNb)
                {
                    continue;
                }
                if (AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                       dNb,
                                       1,
                                       dataStart,
                                       dataEnd,
                                       false,
                                       1,
                                       1,
                                       ignoreSibForData))
                {
                    MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                                        *mNb,
                                        1,
                                        mpdcchStart,
                                        mpdcchEnd,
                                        false,
                                        1,
                                        1);
                    MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                                        dNb,
                                        1,
                                        dataStart,
                                        dataEnd,
                                        false,
                                        1,
                                        1);
                    return EmtcPairedDlAllocation{*mNb,
                                                  mpdcchStart,
                                                  mpdcchEnd,
                                                  dNb,
                                                  dataStart,
                                                  dataEnd};
                }
            }
        }
    }

    return std::nullopt;
}

void
EmtcScheduler::ReserveUeWindow(uint16_t rnti, EmtcDirection dir, uint64_t startSf, uint64_t endSf)
{
    MarkUeBusyWindow(rnti, dir, startSf, endSf);
}

uint8_t
EmtcScheduler::GetNumNarrowbands() const
{
    return m_numNarrowbands;
}

void
EmtcScheduler::RemoveUe(uint16_t rnti)
{
    m_ueLocalDlBusySf.erase(rnti);
    m_ueLocalUlBusySf.erase(rnti);
    m_ueNextDir.erase(rnti);
}

EmtcDirection
EmtcScheduler::GetOppositeDirection(EmtcDirection dir)
{
    return (dir == EmtcDirection::DOWNLINK) ? EmtcDirection::UPLINK : EmtcDirection::DOWNLINK;
}

bool
EmtcScheduler::HasSchedulableDemand(const EmtcSchedulerUeInfo& ue, EmtcDirection dir)
{
    if (dir == EmtcDirection::DOWNLINK)
    {
        if (!ue.isReachableForDl || !ue.dlHarq)
        {
            return false;
        }
        if (ue.dlHarq->GetPendingRetxProcess().has_value())
        {
            return true;
        }
        return (ue.dlBufferBytes > 0) && ue.dlHarq->PeekIdleProcess().has_value();
    }

    if (!ue.isUlSynced || !ue.ulHarq)
    {
        return false;
    }
    if (ue.ulHarq->GetPendingRetxProcess().has_value())
    {
        return true;
    }
    return (ue.ulBufferBytes > 0) && ue.ulHarq->PeekIdleProcess().has_value();
}

EmtcDirection
EmtcScheduler::GetPreferredDirectionForUe(const EmtcSchedulerUeInfo& ue) const
{
    const bool dlRetx = ue.dlHarq && ue.dlHarq->GetPendingRetxProcess().has_value();
    const bool ulRetx = ue.ulHarq && ue.ulHarq->GetPendingRetxProcess().has_value();
    if (dlRetx != ulRetx)
    {
        return dlRetx ? EmtcDirection::DOWNLINK : EmtcDirection::UPLINK;
    }

    auto it = m_ueNextDir.find(ue.rnti);
    if (it != m_ueNextDir.end())
    {
        return it->second;
    }
    return EmtcDirection::DOWNLINK;
}

bool
EmtcScheduler::IsUeFreeForWindow(uint16_t rnti,
                                 EmtcDirection dir,
                                 EmtcDuplexMode duplexMode,
                                 uint64_t startSf,
                                 uint64_t endSf) const
{
    const auto& sameDirMap =
        (dir == EmtcDirection::DOWNLINK) ? m_ueLocalDlBusySf : m_ueLocalUlBusySf;
    if (HasUeBusyOverlap(sameDirMap, rnti, startSf, endSf))
    {
        return false;
    }

    if (duplexMode == EmtcDuplexMode::HD_FDD)
    {
        // 3GPP TS 36.211 / TS 36.213 HD-FDD Type B requires a 1-subframe TX/RX switching guard
        // between opposite-direction (DL <-> UL) windows on the UE local timeline.
        const auto& oppDirMap =
            (dir == EmtcDirection::DOWNLINK) ? m_ueLocalUlBusySf : m_ueLocalDlBusySf;
        uint64_t guardStart = (startSf > 0) ? (startSf - 1) : 0;
        uint64_t guardEnd =
            (endSf < std::numeric_limits<uint64_t>::max()) ? (endSf + 1) : endSf;
        if (HasUeBusyOverlap(oppDirMap, rnti, guardStart, guardEnd))
        {
            return false;
        }
    }

    return true;
}

void
EmtcScheduler::MarkUeBusyWindow(uint16_t rnti, EmtcDirection dir, uint64_t startSf, uint64_t endSf)
{
    auto& busyMap = (dir == EmtcDirection::DOWNLINK) ? m_ueLocalDlBusySf : m_ueLocalUlBusySf;
    auto& s = busyMap[rnti];
    for (uint64_t sf = startSf; sf <= endSf; ++sf)
    {
        s.insert(sf);
    }
}

void
EmtcScheduler::ScheduleSubframe(uint64_t currentAbsSf,
                                std::map<uint16_t, EmtcSchedulerUeInfo>& ues,
                                std::vector<EmtcSchedulingGrant>& outDlGrants,
                                std::vector<EmtcSchedulingGrant>& outUlGrants)
{
    PruneOldReservations(currentAbsSf);

    // Rank UEs once per direction so RR cursors and PF/CE-Aware metrics advance consistently
    // regardless of which direction runs first on this subframe.
    const std::vector<uint16_t> dlOrder = RankUes(EmtcDirection::DOWNLINK, ues);
    const std::vector<uint16_t> ulOrder = RankUes(EmtcDirection::UPLINK, ues);

    // Both DL assignments and UL grants require UE DL MPDCCH availability (3GPP TS 36.213
    // Sec. 7.1, 8.0, 9.1.5; TS 36.321 Sec. 5.4). For UEs with simultaneous schedulable DL+UL
    // demand, alternate turn preference per UE and hold the opposite direction when the preferred
    // direction is waiting on a transient UE-local timeline conflict (preventing phase-lock or
    // HD-FDD timeline fragmentation starvation).
    std::map<uint16_t, EmtcDirection> contendingPrefDir;
    for (const auto& kv : ues)
    {
        const uint16_t rnti = kv.first;
        const auto& ue = kv.second;
        if (HasSchedulableDemand(ue, EmtcDirection::DOWNLINK) &&
            HasSchedulableDemand(ue, EmtcDirection::UPLINK))
        {
            contendingPrefDir[rnti] = GetPreferredDirectionForUe(ue);
        }
    }

    std::set<uint16_t> dlFallbackRntis;
    std::set<uint16_t> ulFallbackRntis;

    auto runPrimaryPass = [&](EmtcDirection dir) -> bool {
        const auto& order = (dir == EmtcDirection::DOWNLINK) ? dlOrder : ulOrder;
        auto& outGrants = (dir == EmtcDirection::DOWNLINK) ? outDlGrants : outUlGrants;
        auto& oppFallback = (dir == EmtcDirection::DOWNLINK) ? ulFallbackRntis : dlFallbackRntis;
        bool scheduledAny = false;

        for (uint16_t rnti : order)
        {
            auto it = ues.find(rnti);
            if (it == ues.end())
            {
                continue;
            }
            auto prefIt = contendingPrefDir.find(rnti);
            if (prefIt != contendingPrefDir.end() && prefIt->second != dir)
            {
                continue;
            }

            SchedAttempt attempt = (dir == EmtcDirection::DOWNLINK)
                                       ? TryScheduleDlUe(currentAbsSf, it->second)
                                       : TryScheduleUlUe(currentAbsSf, it->second);
            if (attempt.grant.has_value())
            {
                outGrants.push_back(*attempt.grant);
                m_ueNextDir[rnti] = GetOppositeDirection(dir);
                scheduledAny = true;
            }
            else if (prefIt != contendingPrefDir.end() &&
                     attempt.result != SchedAttemptResult::UE_TIMELINE_BLOCKED)
            {
                oppFallback.insert(rnti);
            }
        }
        return scheduledAny;
    };

    auto runFallbackPass = [&](EmtcDirection dir) -> bool {
        const auto& fallbackRntis =
            (dir == EmtcDirection::DOWNLINK) ? dlFallbackRntis : ulFallbackRntis;
        if (fallbackRntis.empty())
        {
            return false;
        }
        const auto& order = (dir == EmtcDirection::DOWNLINK) ? dlOrder : ulOrder;
        auto& outGrants = (dir == EmtcDirection::DOWNLINK) ? outDlGrants : outUlGrants;
        bool scheduledAny = false;

        for (uint16_t rnti : order)
        {
            if (fallbackRntis.count(rnti) == 0)
            {
                continue;
            }
            auto it = ues.find(rnti);
            if (it == ues.end())
            {
                continue;
            }

            SchedAttempt attempt = (dir == EmtcDirection::DOWNLINK)
                                       ? TryScheduleDlUe(currentAbsSf, it->second)
                                       : TryScheduleUlUe(currentAbsSf, it->second);
            if (attempt.grant.has_value())
            {
                outGrants.push_back(*attempt.grant);
                // Keep m_ueNextDir[rnti] pointing at the deferred preferred direction
                // (Opposite(dir)) so it retains priority once narrowband congestion clears.
                m_ueNextDir[rnti] = GetOppositeDirection(dir);
                scheduledAny = true;
            }
        }
        return scheduledAny;
    };

    const EmtcDirection firstDir = m_cellNextDir;
    const EmtcDirection secondDir = GetOppositeDirection(firstDir);

    bool firstScheduled = runPrimaryPass(firstDir);
    runPrimaryPass(secondDir);

    firstScheduled = runFallbackPass(firstDir) || firstScheduled;
    runFallbackPass(secondDir);

    if (firstScheduled)
    {
        m_cellNextDir = secondDir;
    }
}

EmtcScheduler::SchedAttempt
EmtcScheduler::TryScheduleDlUe(uint64_t currentAbsSf, EmtcSchedulerUeInfo& ue)
{
    if (!ue.isReachableForDl || !ue.dlHarq)
    {
        return {std::nullopt, SchedAttemptResult::NO_DEMAND};
    }

    auto retxProc = ue.dlHarq->GetPendingRetxProcess();
    bool isRetx = retxProc.has_value();
    if (!isRetx && ue.dlBufferBytes == 0)
    {
        return {std::nullopt, SchedAttemptResult::NO_DEMAND};
    }

    uint8_t mcs = 0;
    uint16_t dataReps = 1;
    if (isRetx)
    {
        const auto& prev = ue.dlHarq->GetTxProcess(*retxProc).lastGrant;
        mcs = prev.mcs;
        dataReps = prev.dataRepetitions;
    }
    else
    {
        EmtcCommon::SelectMcsAndRepetitions(ue.dlSinrDb,
                                            ue.ueCategory,
                                            ue.ceMode,
                                            mcs,
                                            dataReps,
                                            EmtcDirection::DOWNLINK);
        if (ue.fixedMcs.has_value())
        {
            mcs = std::min(*ue.fixedMcs,
                           EmtcCommon::GetMaxMcs(ue.ueCategory,
                                                 ue.ceMode,
                                                 EmtcDirection::DOWNLINK));
        }
        if (ue.fixedReps.has_value())
        {
            dataReps = EmtcCommon::QuantizeRepetitions(*ue.fixedReps, ue.ceMode);
        }
    }

    uint16_t mpdcchReps =
        std::clamp<uint16_t>(static_cast<uint16_t>(std::max<uint16_t>(1, dataReps / 2)),
                             1,
                             (ue.ceMode == EmtcCeMode::CE_MODE_B) ? 64 : 8);
    if (dataReps == 1)
    {
        mpdcchReps = 1;
    }

    uint8_t allocNbs = std::min<uint8_t>(EmtcCommon::GetMaxNarrowbands(ue.ueCategory, ue.ceMode),
                                         m_numNarrowbands);
    uint8_t allocPrbs = static_cast<uint8_t>(allocNbs * EMTC_PRBS_PER_NARROWBAND);
    uint16_t tbsBytes =
        EmtcCommon::GetTbsBytes(mcs, allocPrbs, ue.ueCategory, ue.ceMode, EmtcDirection::DOWNLINK);

    // 3GPP TS 36.213 eMTC cross-subframe DL timing:
    // MPDCCH: [currentAbsSf, currentAbsSf + mpdcchReps - 1]
    // PDSCH:  starts at mpdcchEnd + 2 (retuning gap subframe at mpdcchEnd + 1)
    uint64_t mpdcchStart = currentAbsSf;
    uint64_t mpdcchEnd = mpdcchStart + mpdcchReps - 1;
    uint64_t pdschStart = mpdcchEnd + 2;
    uint64_t pdschEnd = pdschStart + dataReps - 1;

    uint16_t pucchReps = (ue.ceMode == EmtcCeMode::CE_MODE_B) ? 4 : 1;
    uint64_t harqFbSf = pdschEnd + 4 + ue.kOffsetMs;

    // Check UE local timeline DL busy/HD-FDD constraint using actual one-way NTN propagation
    // delay (from SIB31 Common TA / 2) when available so HD-FDD guards align with real UE RX/TX.
    const uint64_t halfRttFloor = (ue.oneWayPropDelayMs > 0.0)
                                      ? static_cast<uint64_t>(std::floor(ue.oneWayPropDelayMs))
                                      : static_cast<uint64_t>(ue.kOffsetMs / 2);
    const uint64_t halfRttCeil = (ue.oneWayPropDelayMs > 0.0)
                                     ? static_cast<uint64_t>(std::ceil(ue.oneWayPropDelayMs))
                                     : static_cast<uint64_t>(ue.kOffsetMs / 2);
    uint64_t ueMpdcchStart = mpdcchStart + halfRttFloor;
    uint64_t uePdschEnd = pdschEnd + halfRttCeil;
    if (!IsUeFreeForWindow(ue.rnti,
                           EmtcDirection::DOWNLINK,
                           ue.duplexMode,
                           ueMpdcchStart,
                           uePdschEnd))
    {
        return {std::nullopt, SchedAttemptResult::UE_TIMELINE_BLOCKED};
    }

    // Find a free narrowband for MPDCCH and PDSCH before claiming an idle HARQ process.
    const uint64_t sibFreeGap = GetPeriodicSibFreeGapSubframes();
    const bool fullCarrierAlloc = (allocNbs == m_numNarrowbands);
    const bool ignoreSibForMpdcch = fullCarrierAlloc && (mpdcchReps > sibFreeGap);
    const bool ignoreSibForPdsch = fullCarrierAlloc && (dataReps > sibFreeGap);

    bool hopping = ue.freqHoppingEnabled && (m_numNarrowbands > allocNbs) && (dataReps > 1);
    std::optional<uint8_t> chosenNb;
    uint8_t maxStartNb = static_cast<uint8_t>(m_numNarrowbands - allocNbs);
    auto findFreeDlNb = [&](bool useHopping,
                            uint64_t candPdschStart,
                            uint64_t candPdschEnd) -> std::optional<uint8_t> {
        for (uint8_t nb = 0; nb <= maxStartNb; ++nb)
        {
            bool mpdcchOk = AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                               nb,
                                               1,
                                               mpdcchStart,
                                               mpdcchEnd,
                                               useHopping,
                                               ue.hopIntervalSubframes,
                                               ue.hopOffsetNbs,
                                               ignoreSibForMpdcch);
            bool pdschOk = AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                              nb,
                                              allocNbs,
                                              candPdschStart,
                                              candPdschEnd,
                                              useHopping,
                                              ue.hopIntervalSubframes,
                                              ue.hopOffsetNbs,
                                              ignoreSibForPdsch);
            if (mpdcchOk && pdschOk)
            {
                return nb;
            }
        }
        return std::nullopt;
    };

    chosenNb = findFreeDlNb(hopping, pdschStart, pdschEnd);
    if (!chosenNb.has_value() && hopping)
    {
        // On narrow multi-NB cells (e.g., 15-PRB / 2-NB), 2-NB frequency hopping on long bundles
        // can hit periodic SIB NB 0 from any starting NB; fall back to non-hopping on a free NB.
        chosenNb = findFreeDlNb(false, pdschStart, pdschEnd);
        if (chosenNb.has_value())
        {
            hopping = false;
        }
    }

    if (!chosenNb.has_value() && fullCarrierAlloc && !ignoreSibForMpdcch && !ignoreSibForPdsch &&
        (static_cast<uint64_t>(mpdcchReps) + 1 + dataReps > sibFreeGap) && m_sibIntervalSf > 0 &&
        AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                           0,
                           1,
                           mpdcchStart,
                           mpdcchEnd,
                           false,
                           ue.hopIntervalSubframes,
                           ue.hopOffsetNbs,
                           false))
    {
        // DCI 6-1B extended MPDCCH-to-PDSCH scheduling delay (TS 36.213 Sec. 7.1) for full-carrier
        // allocations (e.g., 64-rep CE3 on 1-NB cell) whose MPDCCH and PDSCH each fit in a SIB gap.
        for (uint64_t shift = 1; shift <= m_sibIntervalSf; ++shift)
        {
            const uint64_t candStart = pdschStart + shift;
            const uint64_t candEnd = candStart + dataReps - 1;
            if (AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                   0,
                                   allocNbs,
                                   candStart,
                                   candEnd,
                                   false,
                                   ue.hopIntervalSubframes,
                                   ue.hopOffsetNbs,
                                   false))
            {
                const uint64_t candUePdschEnd = candEnd + halfRttCeil;
                if (!IsUeFreeForWindow(ue.rnti,
                                       EmtcDirection::DOWNLINK,
                                       ue.duplexMode,
                                       ueMpdcchStart,
                                       candUePdschEnd))
                {
                    return {std::nullopt, SchedAttemptResult::UE_TIMELINE_BLOCKED};
                }
                pdschStart = candStart;
                pdschEnd = candEnd;
                harqFbSf = pdschEnd + 4 + ue.kOffsetMs;
                uePdschEnd = candUePdschEnd;
                chosenNb = 0;
                hopping = false;
                break;
            }
        }
    }

    if (!chosenNb.has_value())
    {
        return {std::nullopt, SchedAttemptResult::NARROWBAND_BLOCKED};
    }

    std::optional<uint8_t> harqId = isRetx ? retxProc : ue.dlHarq->PeekIdleProcess();
    if (!harqId.has_value())
    {
        ue.dlHarq->RecordStallSubframe();
        return {std::nullopt, SchedAttemptResult::HARQ_STALLED};
    }

    bool fbEnabled = ue.dlHarq->IsProcessFeedbackEnabled(*harqId);

    // When HARQ feedback is enabled, ensure the UL PUCCH ACK window is free of same-direction UL
    // collisions (TS 36.213 single-carrier UL) and HD-FDD DL/UL guard conflicts.
    uint64_t uePucchStart = (harqFbSf > halfRttCeil) ? (harqFbSf - halfRttCeil) : 0;
    uint64_t uePucchEnd =
        (harqFbSf + pucchReps - 1 > halfRttFloor) ? (harqFbSf + pucchReps - 1 - halfRttFloor) : 0;
    if (fbEnabled && !IsUeFreeForWindow(ue.rnti,
                                        EmtcDirection::UPLINK,
                                        ue.duplexMode,
                                        uePucchStart,
                                        uePucchEnd))
    {
        if (isRetx)
        {
            return {std::nullopt, SchedAttemptResult::UE_TIMELINE_BLOCKED};
        }
        // Mixed DL Mode A/B fallback: when the UL PUCCH window is blocked (e.g., by pipelined
        // UL Mode B PUSCHs), fall back to an idle feedback-disabled DL process requiring no PUCCH.
        auto fallbackId = ue.dlHarq->PeekIdleProcessWithFeedbackDisabled();
        if (!fallbackId.has_value())
        {
            return {std::nullopt, SchedAttemptResult::UE_TIMELINE_BLOCKED};
        }
        harqId = fallbackId;
        fbEnabled = false;
    }

    if (!isRetx && !ue.dlHarq->AllocateSpecificIdleProcess(*harqId))
    {
        return {std::nullopt, SchedAttemptResult::HARQ_STALLED};
    }

    // Reserve DL narrowbands and UE busy window.
    MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                        *chosenNb,
                        1,
                        mpdcchStart,
                        mpdcchEnd,
                        hopping,
                        ue.hopIntervalSubframes,
                        ue.hopOffsetNbs);
    MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                        *chosenNb,
                        allocNbs,
                        pdschStart,
                        pdschEnd,
                        hopping,
                        ue.hopIntervalSubframes,
                        ue.hopOffsetNbs);

    MarkUeBusyWindow(ue.rnti, EmtcDirection::DOWNLINK, ueMpdcchStart, uePdschEnd);
    if (fbEnabled)
    {
        MarkUeBusyWindow(ue.rnti, EmtcDirection::UPLINK, uePucchStart, uePucchEnd);
    }

    EmtcSchedulingGrant grant;
    grant.rnti = ue.rnti;
    grant.direction = EmtcDirection::DOWNLINK;
    grant.ceMode = ue.ceMode;
    grant.ueCategory = ue.ueCategory;
    grant.harqProcessId = *harqId;
    grant.ndi = isRetx ? ue.dlHarq->GetTxProcess(*harqId).ndi : !ue.dlHarq->GetTxProcess(*harqId).ndi;
    grant.rv = isRetx ? static_cast<uint8_t>((ue.dlHarq->GetTxProcess(*harqId).retxCount + 1) % 4) : 0;
    grant.mcs = mcs;
    grant.tbsBytes = tbsBytes;
    grant.startNarrowband = *chosenNb;
    grant.mpdcchStartNarrowband = *chosenNb;
    grant.numNarrowbands = allocNbs;
    grant.numPrbs = allocPrbs;
    grant.mpdcchRepetitions = mpdcchReps;
    grant.dataRepetitions = dataReps;
    grant.pucchRepetitions = pucchReps;
    grant.freqHoppingEnabled = hopping;
    grant.hopIntervalSubframes = ue.hopIntervalSubframes;
    grant.hopOffsetNbs = ue.hopOffsetNbs;
    grant.mpdcchStartAbsSf = mpdcchStart;
    grant.mpdcchEndAbsSf = mpdcchEnd;
    grant.dataStartAbsSf = pdschStart;
    grant.dataEndAbsSf = pdschEnd;
    grant.harqFeedbackAbsSf = harqFbSf;
    grant.kOffsetMs = ue.kOffsetMs;
    grant.harqFeedbackEnabled = fbEnabled;

    // Update PF exponential moving average throughput (bps).
    double instBps =
        (static_cast<double>(tbsBytes) * 8.0) / (static_cast<double>(dataReps) * 1e-3);
    ue.avgDlThroughputBps = 0.9 * ue.avgDlThroughputBps + 0.1 * instBps;
    return {grant, SchedAttemptResult::SCHEDULED};
}

EmtcScheduler::SchedAttempt
EmtcScheduler::TryScheduleUlUe(uint64_t currentAbsSf, EmtcSchedulerUeInfo& ue)
{
    if (!ue.isUlSynced || !ue.ulHarq)
    {
        return {std::nullopt, SchedAttemptResult::NO_DEMAND};
    }

    auto retxProc = ue.ulHarq->GetPendingRetxProcess();
    bool isRetx = retxProc.has_value();
    if (!isRetx && ue.ulBufferBytes == 0)
    {
        return {std::nullopt, SchedAttemptResult::NO_DEMAND};
    }

    uint8_t mcs = 0;
    uint16_t dataReps = 1;
    if (isRetx)
    {
        const auto& prev = ue.ulHarq->GetTxProcess(*retxProc).lastGrant;
        mcs = prev.mcs;
        dataReps = prev.dataRepetitions;
    }
    else
    {
        EmtcCommon::SelectMcsAndRepetitions(ue.ulSinrDb,
                                            ue.ueCategory,
                                            ue.ceMode,
                                            mcs,
                                            dataReps,
                                            EmtcDirection::UPLINK);
        if (ue.fixedMcs.has_value())
        {
            mcs = std::min(*ue.fixedMcs,
                           EmtcCommon::GetMaxMcs(ue.ueCategory,
                                                 ue.ceMode,
                                                 EmtcDirection::UPLINK));
        }
        if (ue.fixedReps.has_value())
        {
            dataReps = EmtcCommon::QuantizeRepetitions(*ue.fixedReps, ue.ceMode);
        }
    }

    uint16_t mpdcchBasisReps = dataReps;
    if (!ue.fixedReps.has_value())
    {
        uint8_t dlMcsTmp = 0;
        uint16_t dlRepsTmp = 1;
        EmtcCommon::SelectMcsAndRepetitions(ue.dlSinrDb,
                                            ue.ueCategory,
                                            ue.ceMode,
                                            dlMcsTmp,
                                            dlRepsTmp,
                                            EmtcDirection::DOWNLINK);
        mpdcchBasisReps = std::max(mpdcchBasisReps, dlRepsTmp);
    }
    uint16_t mpdcchReps =
        std::clamp<uint16_t>(static_cast<uint16_t>(std::max<uint16_t>(1, mpdcchBasisReps / 2)),
                             1,
                             (ue.ceMode == EmtcCeMode::CE_MODE_B) ? 64 : 8);
    if (mpdcchBasisReps == 1)
    {
        mpdcchReps = 1;
    }

    uint8_t allocNbs = std::min<uint8_t>(EmtcCommon::GetMaxNarrowbands(ue.ueCategory, ue.ceMode),
                                         m_numNarrowbands);
    uint8_t allocPrbs = static_cast<uint8_t>(allocNbs * EMTC_PRBS_PER_NARROWBAND);
    uint16_t tbsBytes =
        EmtcCommon::GetTbsBytes(mcs, allocPrbs, ue.ueCategory, ue.ceMode, EmtcDirection::UPLINK);

    // 3GPP TS 36.213 eMTC + Rel-17 NTN UL timing:
    // MPDCCH UL grant: [currentAbsSf, currentAbsSf + mpdcchReps - 1]
    // PUSCH arrival at eNB: starts at mpdcchEnd + 4 + K_offset
    uint64_t mpdcchStart = currentAbsSf;
    uint64_t mpdcchEnd = mpdcchStart + mpdcchReps - 1;
    uint64_t puschStart = mpdcchEnd + 4 + ue.kOffsetMs;

    // Account for Rel-17 256 ms max continuous UL transmission re-sync gaps in NTN.
    uint16_t extraResyncGapSf = 0;
    if (ue.kOffsetMs > 0 && m_maxUlContTxMs > 0 && dataReps > m_maxUlContTxMs)
    {
        uint16_t numGaps = static_cast<uint16_t>((dataReps - 1) / m_maxUlContTxMs);
        extraResyncGapSf = static_cast<uint16_t>(numGaps * m_ulResyncGapMs);
    }
    uint64_t puschEnd = puschStart + dataReps + extraResyncGapSf - 1;

    // UE local timeline checks: DL MPDCCH at +oneWayDelay, UL PUSCH TX at -oneWayDelay.
    const uint64_t halfRttFloor = (ue.oneWayPropDelayMs > 0.0)
                                      ? static_cast<uint64_t>(std::floor(ue.oneWayPropDelayMs))
                                      : static_cast<uint64_t>(ue.kOffsetMs / 2);
    const uint64_t halfRttCeil = (ue.oneWayPropDelayMs > 0.0)
                                     ? static_cast<uint64_t>(std::ceil(ue.oneWayPropDelayMs))
                                     : static_cast<uint64_t>(ue.kOffsetMs / 2);
    uint64_t ueMpdcchStart = mpdcchStart + halfRttFloor;
    uint64_t ueMpdcchEnd = mpdcchEnd + halfRttCeil;
    uint64_t uePuschStart = (puschStart > halfRttCeil) ? (puschStart - halfRttCeil) : 0;
    uint64_t uePuschEnd = (puschEnd > halfRttFloor) ? (puschEnd - halfRttFloor) : 0;

    if (!IsUeFreeForWindow(ue.rnti,
                           EmtcDirection::DOWNLINK,
                           ue.duplexMode,
                           ueMpdcchStart,
                           ueMpdcchEnd) ||
        !IsUeFreeForWindow(ue.rnti,
                           EmtcDirection::UPLINK,
                           ue.duplexMode,
                           uePuschStart,
                           uePuschEnd))
    {
        return {std::nullopt, SchedAttemptResult::UE_TIMELINE_BLOCKED};
    }

    const uint64_t sibFreeGap = GetPeriodicSibFreeGapSubframes();
    const bool ignoreSibForMpdcch = (m_numNarrowbands == 1 && mpdcchReps > sibFreeGap);

    bool hopping = ue.freqHoppingEnabled && (m_numNarrowbands > allocNbs) && (dataReps > 1);
    auto findFreeUlGrantNbs =
        [&](bool useHopping) -> std::pair<std::optional<uint8_t>, std::optional<uint8_t>> {
        std::optional<uint8_t> dlNb;
        for (uint8_t nb = 0; nb < m_numNarrowbands; ++nb)
        {
            if (AreNarrowbandsFree(EmtcDirection::DOWNLINK,
                                   nb,
                                   1,
                                   mpdcchStart,
                                   mpdcchEnd,
                                   useHopping,
                                   ue.hopIntervalSubframes,
                                   ue.hopOffsetNbs,
                                   ignoreSibForMpdcch))
            {
                dlNb = nb;
                break;
            }
        }
        if (!dlNb.has_value())
        {
            return {std::nullopt, std::nullopt};
        }

        std::optional<uint8_t> ulNb;
        uint8_t maxStartNb = static_cast<uint8_t>(m_numNarrowbands - allocNbs);
        for (uint8_t nb = 0; nb <= maxStartNb; ++nb)
        {
            if (AreNarrowbandsFree(EmtcDirection::UPLINK,
                                   nb,
                                   allocNbs,
                                   puschStart,
                                   puschEnd,
                                   useHopping,
                                   ue.hopIntervalSubframes,
                                   ue.hopOffsetNbs))
            {
                ulNb = nb;
                break;
            }
        }
        return {dlNb, ulNb};
    };

    auto [chosenDlNb, chosenUlNb] = findFreeUlGrantNbs(hopping);
    if ((!chosenDlNb.has_value() || !chosenUlNb.has_value()) && hopping)
    {
        auto [fallbackDlNb, fallbackUlNb] = findFreeUlGrantNbs(false);
        if (fallbackDlNb.has_value() && fallbackUlNb.has_value())
        {
            chosenDlNb = fallbackDlNb;
            chosenUlNb = fallbackUlNb;
            hopping = false;
        }
    }
    if (!chosenDlNb.has_value() || !chosenUlNb.has_value())
    {
        return {std::nullopt, SchedAttemptResult::NARROWBAND_BLOCKED};
    }

    std::optional<uint8_t> harqId = isRetx ? retxProc : ue.ulHarq->AllocateIdleProcess();
    if (!harqId.has_value())
    {
        ue.ulHarq->RecordStallSubframe();
        return {std::nullopt, SchedAttemptResult::HARQ_STALLED};
    }

    MarkNarrowbandsBusy(EmtcDirection::DOWNLINK,
                        *chosenDlNb,
                        1,
                        mpdcchStart,
                        mpdcchEnd,
                        hopping,
                        ue.hopIntervalSubframes,
                        ue.hopOffsetNbs);
    MarkNarrowbandsBusy(EmtcDirection::UPLINK,
                        *chosenUlNb,
                        allocNbs,
                        puschStart,
                        puschEnd,
                        hopping,
                        ue.hopIntervalSubframes,
                        ue.hopOffsetNbs);

    MarkUeBusyWindow(ue.rnti, EmtcDirection::DOWNLINK, ueMpdcchStart, ueMpdcchEnd);
    MarkUeBusyWindow(ue.rnti, EmtcDirection::UPLINK, uePuschStart, uePuschEnd);

    bool fbEnabled = ue.ulHarq->IsProcessFeedbackEnabled(*harqId);

    EmtcSchedulingGrant grant;
    grant.rnti = ue.rnti;
    grant.direction = EmtcDirection::UPLINK;
    grant.ceMode = ue.ceMode;
    grant.ueCategory = ue.ueCategory;
    grant.harqProcessId = *harqId;
    grant.ndi = isRetx ? ue.ulHarq->GetTxProcess(*harqId).ndi : !ue.ulHarq->GetTxProcess(*harqId).ndi;
    grant.rv = isRetx ? static_cast<uint8_t>((ue.ulHarq->GetTxProcess(*harqId).retxCount + 1) % 4) : 0;
    grant.mcs = mcs;
    grant.tbsBytes = tbsBytes;
    grant.startNarrowband = *chosenUlNb;
    grant.mpdcchStartNarrowband = *chosenDlNb;
    grant.numNarrowbands = allocNbs;
    grant.numPrbs = allocPrbs;
    grant.mpdcchRepetitions = mpdcchReps;
    grant.dataRepetitions = dataReps;
    grant.freqHoppingEnabled = hopping;
    grant.hopIntervalSubframes = ue.hopIntervalSubframes;
    grant.hopOffsetNbs = ue.hopOffsetNbs;
    grant.mpdcchStartAbsSf = mpdcchStart;
    grant.mpdcchEndAbsSf = mpdcchEnd;
    grant.dataStartAbsSf = puschStart;
    grant.dataEndAbsSf = puschEnd;
    grant.harqFeedbackAbsSf = puschEnd + 2;
    grant.kOffsetMs = ue.kOffsetMs;
    grant.harqFeedbackEnabled = fbEnabled;

    double instBps =
        (static_cast<double>(tbsBytes) * 8.0) / (static_cast<double>(dataReps) * 1e-3);
    ue.avgUlThroughputBps = 0.9 * ue.avgUlThroughputBps + 0.1 * instBps;
    return {grant, SchedAttemptResult::SCHEDULED};
}

// =========================================================================
// EmtcRrScheduler
// =========================================================================

TypeId
EmtcRrScheduler::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcRrScheduler")
                            .SetParent<EmtcScheduler>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcRrScheduler>();
    return tid;
}

std::vector<uint16_t>
EmtcRrScheduler::RankUes(EmtcDirection dir, const std::map<uint16_t, EmtcSchedulerUeInfo>& ues)
{
    std::vector<uint16_t> rntis;
    rntis.reserve(ues.size());
    for (const auto& kv : ues)
    {
        rntis.push_back(kv.first);
    }
    if (rntis.empty())
    {
        return rntis;
    }

    uint32_t& cursor = (dir == EmtcDirection::DOWNLINK) ? m_rrCursorDl : m_rrCursorUl;
    std::size_t startIdx = cursor % rntis.size();
    std::rotate(rntis.begin(), rntis.begin() + static_cast<std::ptrdiff_t>(startIdx), rntis.end());
    cursor = (cursor + 1) % static_cast<uint32_t>(rntis.size());
    return rntis;
}

// =========================================================================
// EmtcPfScheduler
// =========================================================================

TypeId
EmtcPfScheduler::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcPfScheduler")
                            .SetParent<EmtcScheduler>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcPfScheduler>();
    return tid;
}

std::vector<uint16_t>
EmtcPfScheduler::RankUes(EmtcDirection dir, const std::map<uint16_t, EmtcSchedulerUeInfo>& ues)
{
    std::vector<std::pair<double, uint16_t>> scored;
    scored.reserve(ues.size());

    for (const auto& kv : ues)
    {
        const auto& ue = kv.second;
        double sinrDb = (dir == EmtcDirection::DOWNLINK) ? ue.dlSinrDb : ue.ulSinrDb;
        uint8_t mcs = 0;
        uint16_t reps = 1;
        EmtcCommon::SelectMcsAndRepetitions(sinrDb, ue.ueCategory, ue.ceMode, mcs, reps, dir);
        uint8_t allocNbs =
            std::min<uint8_t>(EmtcCommon::GetMaxNarrowbands(ue.ueCategory, ue.ceMode),
                              m_numNarrowbands);
        uint8_t prbs = static_cast<uint8_t>(allocNbs * EMTC_PRBS_PER_NARROWBAND);
        uint16_t tbsBytes = EmtcCommon::GetTbsBytes(mcs, prbs, ue.ueCategory, ue.ceMode, dir);
        double instRate = (static_cast<double>(tbsBytes) * 8.0) / (static_cast<double>(reps) * 1e-3);
        double avgRate =
            (dir == EmtcDirection::DOWNLINK) ? ue.avgDlThroughputBps : ue.avgUlThroughputBps;
        double metric = instRate / std::max(1.0, avgRate);

        // Give HARQ retransmissions slight priority boost.
        Ptr<EmtcHarqEntity> harq = (dir == EmtcDirection::DOWNLINK) ? ue.dlHarq : ue.ulHarq;
        if (harq && harq->GetPendingRetxProcess().has_value())
        {
            metric *= 2.0;
        }
        scored.emplace_back(metric, kv.first);
    }

    std::sort(scored.begin(), scored.end(), [](const auto& a, const auto& b) {
        return a.first > b.first;
    });

    std::vector<uint16_t> result;
    result.reserve(scored.size());
    for (const auto& s : scored)
    {
        result.push_back(s.second);
    }
    return result;
}

// =========================================================================
// EmtcCeAwareScheduler
// =========================================================================

TypeId
EmtcCeAwareScheduler::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcCeAwareScheduler")
                            .SetParent<EmtcScheduler>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcCeAwareScheduler>();
    return tid;
}

std::vector<uint16_t>
EmtcCeAwareScheduler::RankUes(EmtcDirection dir, const std::map<uint16_t, EmtcSchedulerUeInfo>& ues)
{
    std::vector<std::pair<double, uint16_t>> scored;
    scored.reserve(ues.size());

    for (const auto& kv : ues)
    {
        const auto& ue = kv.second;
        double score = 0.0;

        Ptr<EmtcHarqEntity> harq = (dir == EmtcDirection::DOWNLINK) ? ue.dlHarq : ue.ulHarq;
        if (harq && harq->GetPendingRetxProcess().has_value())
        {
            score += 1000.0; // Always prioritize HARQ retx to avoid head-of-line delay
        }

        // Balance queue backlog and CE level fairness (boost CE Mode B UEs whose avg throughput lags).
        uint32_t bufBytes = (dir == EmtcDirection::DOWNLINK) ? ue.dlBufferBytes : ue.ulBufferBytes;
        double avgRate =
            (dir == EmtcDirection::DOWNLINK) ? ue.avgDlThroughputBps : ue.avgUlThroughputBps;
        double ceBoost = (ue.ceMode == EmtcCeMode::CE_MODE_B) ? 3.0 : 1.0;
        score += ceBoost * (static_cast<double>(bufBytes) / std::max(100.0, avgRate * 0.01));

        scored.emplace_back(score, kv.first);
    }

    std::sort(scored.begin(), scored.end(), [](const auto& a, const auto& b) {
        return a.first > b.first;
    });

    std::vector<uint16_t> result;
    result.reserve(scored.size());
    for (const auto& s : scored)
    {
        result.push_back(s.second);
    }
    return result;
}

} // namespace ns3
