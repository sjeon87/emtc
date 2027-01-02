/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_SCHEDULER_H
#define EMTC_SCHEDULER_H

#include "emtc-common.h"
#include "emtc-harq.h"

#include "ns3/object.h"

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Per-UE scheduling state visible to eMTC schedulers.
 */
struct EmtcSchedulerUeInfo
{
    uint16_t rnti{0};
    EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1};
    EmtcDuplexMode duplexMode{EmtcDuplexMode::HD_FDD};
    EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A};
    EmtcCeLevel ceLevel{EmtcCeLevel::CE_LEVEL_0};
    uint32_t dlBufferBytes{0};
    uint32_t ulBufferBytes{0};
    double dlSinrDb{10.0};
    double ulSinrDb{10.0};
    double avgDlThroughputBps{1000.0};
    double avgUlThroughputBps{1000.0};
    Ptr<EmtcHarqEntity> dlHarq;
    Ptr<EmtcHarqEntity> ulHarq;
    uint16_t kOffsetMs{0};              ///< Effective NTN K_offset for this UE (ms)
    double oneWayPropDelayMs{0.0};      ///< One-way NTN propagation delay (ms, Common TA / 2)
    bool isReachableForDl{true};        ///< False during PSM / eDRX deep sleep
    bool isUlSynced{true};              ///< False during T317 expiry or out-of-coverage
    bool freqHoppingEnabled{true};      ///< Enable eMTC narrowband hopping
    uint16_t hopIntervalSubframes{2};   ///< N_ch hopping interval (subframes)
    uint8_t hopOffsetNbs{1};            ///< f_NB_hop offset in narrowbands
    std::optional<uint8_t> fixedMcs;    ///< Optional fixed MCS override (for controlled experiments)
    std::optional<uint16_t> fixedReps;  ///< Optional fixed repetition override
};

/**
 * @ingroup emtc
 * @brief Result of reserving a single contiguous narrowband time window on DL or UL.
 */
struct EmtcNarrowbandWindowAllocation
{
    uint8_t startNarrowband{0}; ///< Allocated starting narrowband index
    uint64_t startAbsSf{0};     ///< Allocated first subframe (inclusive)
    uint64_t endAbsSf{0};       ///< Allocated last subframe (inclusive)
};

/**
 * @ingroup emtc
 * @brief Result of reserving a paired DL MPDCCH + PDSCH cross-subframe allocation
 *        for RACH Msg2 RAR or Msg4 scheduling (3GPP TS 36.213 Sec. 9.1.5).
 */
struct EmtcPairedDlAllocation
{
    uint8_t mpdcchNarrowband{0};  ///< Allocated DL narrowband for MPDCCH
    uint64_t mpdcchStartAbsSf{0}; ///< MPDCCH first subframe (inclusive)
    uint64_t mpdcchEndAbsSf{0};   ///< MPDCCH last subframe (inclusive)
    uint8_t dataNarrowband{0};    ///< Allocated DL narrowband for PDSCH
    uint64_t dataStartAbsSf{0};   ///< PDSCH first subframe (inclusive)
    uint64_t dataEndAbsSf{0};     ///< PDSCH last subframe (inclusive)
};

/**
 * @ingroup emtc
 * @brief Base class for narrowband, repetition-aware, HD-FDD and NTN-aware eMTC MAC schedulers.
 *
 * Manages:
 * - Multi-subframe narrowband occupation grids for DL (MPDCCH + PDSCH) and UL (PUSCH + PUCCH)
 * - Cross-subframe scheduling delays:
 *   - DL: MPDCCH ends at n -> PDSCH starts at n + 2 -> HARQ-ACK at n_end + 4 + K_offset
 *   - UL: MPDCCH ends at n -> PUSCH starts at n + 4 + K_offset (plus Rel-17 256 ms UL re-sync gaps)
 * - Decoupled DL/UL UE local timeline conflict avoidance (allowing simultaneous DL+UL in FD-FDD
 *   while enforcing same-direction exclusion and HD-FDD Type B 1-subframe TX/RX switching guards)
 * - Cat-M1 / CE Mode B (1 narrowband / 6 PRBs) and Cat-M2 CE Mode A (up to 4 narrowbands /
 *   24 PRBs) allocation
 * - LTE eMTC HARQ (CE Mode A: up to 10 DL HD-FDD / 8 DL FD-FDD and UL, CE Mode B: 2) and Rel-17 feedback disabling
 */
class EmtcScheduler : public Object
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcScheduler();
    ~EmtcScheduler() override;

    /**
     * @brief Configure cell bandwidth and NTN re-sync segmentation parameters.
     * @param systemPrbs System bandwidth in PRBs (6, 15, 25, 50, 75, 100).
     * @param maxUlContTxMs Rel-17 max continuous UL tx duration before re-sync gap (ms).
     * @param ulResyncGapMs Rel-17 UL re-sync gap duration (ms).
     */
    void ConfigureCell(uint16_t systemPrbs, uint16_t maxUlContTxMs = 256, uint16_t ulResyncGapMs = 8);

    /**
     * @brief Run scheduling for the current eNB subframe.
     * @param currentAbsSf Current absolute subframe index (1 ms TTI).
     * @param ues Map of RNTI -> EmtcSchedulerUeInfo for all connected UEs.
     * @param outDlGrants Output list of newly scheduled DL assignments.
     * @param outUlGrants Output list of newly scheduled UL grants.
     */
    void ScheduleSubframe(uint64_t currentAbsSf,
                          std::map<uint16_t, EmtcSchedulerUeInfo>& ues,
                          std::vector<EmtcSchedulingGrant>& outDlGrants,
                          std::vector<EmtcSchedulingGrant>& outUlGrants);

    /**
     * @brief Reserve DL or UL narrowbands externally (e.g., for RACH Msg2 RAR / Msg3 / Msg4).
     * @param dir Downlink or Uplink.
     * @param startNb Starting narrowband.
     * @param numNbs Number of narrowbands.
     * @param startSf First subframe (inclusive).
     * @param endSf Last subframe (inclusive).
     */
    void ReserveNarrowbands(EmtcDirection dir,
                            uint8_t startNb,
                            uint8_t numNbs,
                            uint64_t startSf,
                            uint64_t endSf);

    /**
     * @brief Configure periodic DL_BROADCAST (SIB1-BR / SIB31) NB 0 lookahead reservations.
     *
     * Passing @p repetitions == 0 disables periodic SIB NB 0 lookahead reservations.
     *
     * @param nextStartAbsSf Next periodic DL_BROADCAST start subframe (inclusive).
     * @param intervalSubframes Effective broadcast periodicity in subframes (1 ms TTI).
     * @param repetitions Number of consecutive 1 ms broadcast subframes per period on NB 0.
     */
    void ConfigureSibBroadcast(uint64_t nextStartAbsSf,
                               uint64_t intervalSubframes,
                               uint16_t repetitions);

    /**
     * @brief Find and atomically reserve the earliest conflict-free contiguous narrowband window
     *        on @p dir starting at or after @p earliestStartSf.
     * @param dir Downlink or Uplink.
     * @param numNbs Number of contiguous narrowbands to reserve (>= 1).
     * @param earliestStartSf Earliest permitted start subframe (inclusive).
     * @param durationSf Number of consecutive subframes to reserve (>= 1).
     * @param maxSearchSf Maximum forward subframe search horizon.
     * @return Reserved narrowband window allocation, or std::nullopt if none fits within horizon.
     */
    std::optional<EmtcNarrowbandWindowAllocation> AllocateAndReserveNarrowbands(
        EmtcDirection dir,
        uint8_t numNbs,
        uint64_t earliestStartSf,
        uint16_t durationSf,
        uint32_t maxSearchSf = 2048);

    /**
     * @brief Find and atomically reserve the earliest conflict-free paired DL MPDCCH + PDSCH
     *        cross-subframe allocation (3GPP TS 36.213 Sec. 9.1.5).
     *
     * Guarantees dataStartAbsSf >= mpdcchEndAbsSf + minGapSubframes (at least 2 subframes for
     * the eMTC MPDCCH-to-PDSCH retuning gap). Prefers placing MPDCCH and PDSCH on the same
     * narrowband before falling back to cross-narrowband or later subframes.
     *
     * @param earliestMpdcchStartSf Earliest permitted MPDCCH start subframe (inclusive).
     * @param mpdcchReps Number of consecutive MPDCCH repetition subframes (>= 1).
     * @param dataReps Number of consecutive PDSCH repetition subframes (>= 1).
     * @param minGapSubframes Minimum offset from mpdcchEndAbsSf to dataStartAbsSf (>= 2).
     * @param maxSearchSf Maximum forward subframe search horizon.
     * @return Reserved paired DL allocation, or std::nullopt if none fits within horizon.
     */
    std::optional<EmtcPairedDlAllocation> AllocateAndReservePairedDl(
        uint64_t earliestMpdcchStartSf,
        uint16_t mpdcchReps,
        uint16_t dataReps,
        uint16_t minGapSubframes = 2,
        uint32_t maxSearchSf = 2048);

    /**
     * @brief Reserve a UE-local timeline busy window externally (e.g., for in-flight Msg4 RX).
     * @param rnti UE C-RNTI.
     * @param dir Link direction (DOWNLINK RX or UPLINK TX).
     * @param startSf First UE-local subframe (inclusive).
     * @param endSf Last UE-local subframe (inclusive).
     */
    void ReserveUeWindow(uint16_t rnti, EmtcDirection dir, uint64_t startSf, uint64_t endSf);

    /**
     * @brief Get the number of 6-PRB narrowbands configured for this cell.
     * @return Configured narrowband count.
     */
    uint8_t GetNumNarrowbands() const;

    /**
     * @brief Clear per-UE local timeline reservations when a C-RNTI is retired.
     * @param rnti Retired UE C-RNTI.
     */
    void RemoveUe(uint16_t rnti);

  protected:
    /**
     * @brief Order candidate UEs for scheduling priority (overridden by RR, PF, CE-Aware subclasses).
     * @param dir Downlink or Uplink.
     * @param ues Active UE map.
     * @return Ordered list of RNTIs to attempt scheduling.
     */
    virtual std::vector<uint16_t> RankUes(EmtcDirection dir,
                                          const std::map<uint16_t, EmtcSchedulerUeInfo>& ues) = 0;

    uint16_t m_systemPrbs{25};
    uint8_t m_numNarrowbands{4};
    uint16_t m_maxUlContTxMs{256};
    uint16_t m_ulResyncGapMs{8};
    uint32_t m_rrCursorDl{0};
    uint32_t m_rrCursorUl{0};

  private:
    bool AreNarrowbandsFree(EmtcDirection dir,
                            uint8_t startNb,
                            uint8_t numNbs,
                            uint64_t startSf,
                            uint64_t endSf,
                            bool hoppingEnabled,
                            uint16_t hopInterval,
                            uint8_t hopOffset,
                            bool ignorePeriodicSib = false) const;
    /**
     * @brief Check whether subframe @p sf falls inside a future periodic DL_BROADCAST window
     *        occupying DL narrowband 0.
     * @param sf Absolute subframe index (1 ms TTI).
     * @return True if DL NB 0 is reserved by a periodic SIB broadcast at @p sf.
     */
    bool IsPeriodicDlSibBusy(uint64_t sf) const;
    /**
     * @brief Get maximum contiguous DL NB 0 free gap (subframes) between periodic SIB windows.
     * @return Contiguous free subframes on DL NB 0 per period, or UINT64_MAX when disabled.
     */
    uint64_t GetPeriodicSibFreeGapSubframes() const;
    void MarkNarrowbandsBusy(EmtcDirection dir,
                             uint8_t startNb,
                             uint8_t numNbs,
                             uint64_t startSf,
                             uint64_t endSf,
                             bool hoppingEnabled,
                             uint16_t hopInterval,
                             uint8_t hopOffset);
    /**
     * @brief Check whether a UE local timeline window is free of same-direction collisions
     *        and (for HD-FDD Type B) opposite-direction TX/RX guard violations.
     * @param rnti UE C-RNTI.
     * @param dir Link direction of the candidate window (DOWNLINK RX or UPLINK TX).
     * @param duplexMode UE duplex mode (HD_FDD enforces 1-subframe guard against opposite dir).
     * @param startSf First UE-local subframe (inclusive).
     * @param endSf Last UE-local subframe (inclusive).
     * @return True if the window is free for scheduling, false otherwise.
     */
    bool IsUeFreeForWindow(uint16_t rnti,
                           EmtcDirection dir,
                           EmtcDuplexMode duplexMode,
                           uint64_t startSf,
                           uint64_t endSf) const;

    /**
     * @brief Mark a UE local timeline window as busy in the given direction.
     * @param rnti UE C-RNTI.
     * @param dir Link direction (DOWNLINK RX or UPLINK TX).
     * @param startSf First UE-local subframe (inclusive).
     * @param endSf Last UE-local subframe (inclusive).
     */
    void MarkUeBusyWindow(uint16_t rnti, EmtcDirection dir, uint64_t startSf, uint64_t endSf);
    void PruneOldReservations(uint64_t currentAbsSf);

    /**
     * @brief Outcome classification for a single-UE DL or UL scheduling attempt.
     */
    enum class SchedAttemptResult
    {
        SCHEDULED,           ///< Grant emitted and resources reserved
        NO_DEMAND,           ///< No pending buffer or HARQ retx, or UE unreachable/unsynced
        UE_TIMELINE_BLOCKED, ///< Blocked by UE-local DL/UL overlap or HD-FDD switching guard
        NARROWBAND_BLOCKED,  ///< Blocked by cell-wide DL or UL narrowband occupancy
        HARQ_STALLED         ///< All HARQ processes busy (stall recorded)
    };

    /**
     * @brief Result of a single-UE DL or UL scheduling attempt on the current subframe.
     */
    struct SchedAttempt
    {
        std::optional<EmtcSchedulingGrant> grant;                 ///< Emitted grant if scheduled
        SchedAttemptResult result{SchedAttemptResult::NO_DEMAND}; ///< Scheduling attempt outcome
    };

    /**
     * @brief Return the opposite link direction (DOWNLINK <-> UPLINK).
     * @param dir Input link direction.
     * @return Opposite link direction.
     */
    static EmtcDirection GetOppositeDirection(EmtcDirection dir);

    /**
     * @brief Check whether a UE has schedulable demand (pending HARQ retx or buffered data
     *        with an idle HARQ process) in the given direction.
     * @param ue Per-UE scheduling state.
     * @param dir Link direction to inspect.
     * @return True if the UE is eligible to be scheduled in @p dir.
     */
    static bool HasSchedulableDemand(const EmtcSchedulerUeInfo& ue, EmtcDirection dir);

    /**
     * @brief Determine the preferred direction for a UE with simultaneous DL and UL demand.
     *
     * Prioritizes a direction that has a pending HARQ retransmission when the other direction
     * does not; otherwise alternates turns per UE using @c m_ueNextDir.
     *
     * @param ue Per-UE scheduling state.
     * @return Preferred link direction for this subframe.
     */
    EmtcDirection GetPreferredDirectionForUe(const EmtcSchedulerUeInfo& ue) const;

    /**
     * @brief Attempt to schedule a DL MPDCCH + PDSCH assignment for a single UE.
     * @param currentAbsSf Current eNB absolute subframe index.
     * @param ue Per-UE scheduling state.
     * @return Scheduling attempt outcome containing the emitted grant on success.
     */
    SchedAttempt TryScheduleDlUe(uint64_t currentAbsSf, EmtcSchedulerUeInfo& ue);

    /**
     * @brief Attempt to schedule a UL MPDCCH grant + PUSCH transmission for a single UE.
     * @param currentAbsSf Current eNB absolute subframe index.
     * @param ue Per-UE scheduling state.
     * @return Scheduling attempt outcome containing the emitted grant on success.
     */
    SchedAttempt TryScheduleUlUe(uint64_t currentAbsSf, EmtcSchedulerUeInfo& ue);

    std::map<uint64_t, uint32_t> m_dlNbBitmap; ///< absSf -> occupied DL narrowband bitmask
    std::map<uint64_t, uint32_t> m_ulNbBitmap; ///< absSf -> occupied UL narrowband bitmask
    bool m_sibPeriodicEnabled{false};          ///< True when periodic DL NB 0 SIB lookahead is active
    uint64_t m_nextPeriodicSibSf{0};           ///< Next periodic DL_BROADCAST start subframe
    uint64_t m_sibIntervalSf{80};              ///< Effective DL_BROADCAST period (subframes)
    uint16_t m_sibReps{0};                     ///< DL_BROADCAST repetitions per period on NB 0
    std::map<uint16_t, std::set<uint64_t>>
        m_ueLocalDlBusySf; ///< RNTI -> UE local DL RX busy subframes
    std::map<uint16_t, std::set<uint64_t>>
        m_ueLocalUlBusySf; ///< RNTI -> UE local UL TX busy subframes
    EmtcDirection m_cellNextDir{
        EmtcDirection::DOWNLINK}; ///< Next preferred cell-level DL/UL pass direction
    std::map<uint16_t, EmtcDirection>
        m_ueNextDir; ///< RNTI -> next preferred direction for bidirectional DL/UL fairness
};

/**
 * @ingroup emtc
 * @brief Round-Robin eMTC scheduler.
 */
class EmtcRrScheduler : public EmtcScheduler
{
  public:
    static TypeId GetTypeId();
    EmtcRrScheduler() = default;
    ~EmtcRrScheduler() override = default;

  protected:
    std::vector<uint16_t> RankUes(EmtcDirection dir,
                                  const std::map<uint16_t, EmtcSchedulerUeInfo>& ues) override;
};

/**
 * @ingroup emtc
 * @brief Proportional Fair (PF) eMTC scheduler balancing instantaneous spectral efficiency
 *        (accounting for repetition overhead) against historical throughput.
 */
class EmtcPfScheduler : public EmtcScheduler
{
  public:
    static TypeId GetTypeId();
    EmtcPfScheduler() = default;
    ~EmtcPfScheduler() override = default;

  protected:
    std::vector<uint16_t> RankUes(EmtcDirection dir,
                                  const std::map<uint16_t, EmtcSchedulerUeInfo>& ues) override;
};

/**
 * @ingroup emtc
 * @brief CE-level and NTN-aware eMTC scheduler that prioritizes HARQ retransmissions,
 *        prevents CE Mode B starvation, and balances short/long repetition bundles.
 */
class EmtcCeAwareScheduler : public EmtcScheduler
{
  public:
    static TypeId GetTypeId();
    EmtcCeAwareScheduler() = default;
    ~EmtcCeAwareScheduler() override = default;

  protected:
    std::vector<uint16_t> RankUes(EmtcDirection dir,
                                  const std::map<uint16_t, EmtcSchedulerUeInfo>& ues) override;
};

} // namespace ns3

#endif // EMTC_SCHEDULER_H
