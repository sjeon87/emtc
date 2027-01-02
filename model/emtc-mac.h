/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_MAC_H
#define EMTC_MAC_H

#include "emtc-common.h"
#include "emtc-control-messages.h"
#include "emtc-enb-phy.h"
#include "emtc-harq.h"
#include "emtc-rlc.h"
#include "emtc-scheduler.h"
#include "emtc-ue-phy.h"

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/object.h"
#include "ns3/random-variable-stream.h"
#include "ns3/traced-callback.h"

#include <cstdint>
#include <map>
#include <set>
#include <vector>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief eNB MAC layer for 3GPP (e)MTC and Rel-17 eMTC NTN.
 *
 * Manages:
 * - 4-step CE-level RACH procedure (Msg1 reception -> Msg2 RAR -> Msg3 -> Msg4)
 * - Per-UE DL/UL HARQ entities (1..10 LTE eMTC processes, Rel-17 HARQ feedback disabling)
 * - Integration with pluggable EmtcScheduler (RR, PF, CE-Aware)
 * - BSR / CQI reception, link adaptation, and TA command scheduling (with K_mac)
 * - Paging delivery for IDLE / eDRX UEs
 */
class EmtcEnbMac : public Object
{
  public:
    /// Callback invoked when a UE completes 4-step RACH: (imsi, rnti, ceLevel, ceMode, cat, duplex)
    using RachCompleteCallback =
        Callback<void, uint64_t, uint16_t, EmtcCeLevel, EmtcCeMode, EmtcUeCategory, EmtcDuplexMode>;

    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcEnbMac();
    ~EmtcEnbMac() override;

    void DoDispose() override;

    void SetPhy(Ptr<EmtcEnbPhy> phy);
    Ptr<EmtcEnbPhy> GetPhy() const;

    void SetScheduler(Ptr<EmtcScheduler> scheduler);
    Ptr<EmtcScheduler> GetScheduler() const;

    /**
     * @brief Configure default HARQ parameters for newly admitted UEs.
     * @param numProcesses Number of HARQ processes (1..10; clamped per UE CE/duplex mode).
     * @param maxRetx Max HARQ retransmissions.
     * @param feedbackEnabled Default HARQ feedback enabled flag.
     */
    void ConfigureHarqDefaults(uint8_t numProcesses, uint8_t maxRetx, bool feedbackEnabled);

    /**
     * @brief Get configured default HARQ process count before per-UE CE/duplex clamping.
     * @return Default HARQ process count (1..10).
     */
    uint8_t GetDefaultHarqProcesses() const;

    /**
     * @brief Get configured default maximum HARQ retransmissions.
     * @return Default max retransmissions.
     */
    uint8_t GetDefaultHarqMaxRetx() const;

    /**
     * @brief Check if HARQ ACK/NACK feedback is enabled by default for newly admitted UEs.
     * @return True if HARQ feedback is enabled by default.
     */
    bool IsDefaultHarqFeedbackEnabled() const;

    /**
     * @brief Configure RACH CE0..CE3 levels at eNB MAC and PHY.
     * @param configs Vector of 4 EmtcRachCeLevelConfig entries.
     */
    void SetRachCeConfigs(const std::vector<EmtcRachCeLevelConfig>& configs);

    /**
     * @brief Register a UE directly (connected mode attach or after RACH completion).
     * @param rnti Assigned C-RNTI.
     * @param imsi UE IMSI.
     * @param cat UE category (Cat-M1 / Cat-M2).
     * @param duplex Duplex mode (HD-FDD / FD-FDD).
     * @param ceMode CE Mode A or B.
     * @param ceLevel RACH CE level.
     * @param dlRlc Per-UE DL RLC entity.
     * @param ulRlc Per-UE UL RLC entity.
     */
    void RegisterUe(uint16_t rnti,
                    uint64_t imsi,
                    EmtcUeCategory cat,
                    EmtcDuplexMode duplex,
                    EmtcCeMode ceMode,
                    EmtcCeLevel ceLevel,
                    Ptr<EmtcRlc> dlRlc,
                    Ptr<EmtcRlc> ulRlc);

    /**
     * @brief Unregister a retired UE context from eNB MAC, scheduler, and PHY UL HARQ maps.
     * @param rnti C-RNTI of the UE context to retire.
     */
    void UnregisterUe(uint16_t rnti);

    /**
     * @brief Update UE reachability (for PSM/eDRX DL buffering & paging).
     * @param rnti UE C-RNTI.
     * @param reachableForDl True if UE can receive DL.
     */
    void SetUeDlReachability(uint16_t rnti, bool reachableForDl);

    /**
     * @brief Update UE UL synchronization state (T317 / elevation visibility).
     * @param rnti UE C-RNTI.
     * @param ulSynced True if UL synchronized.
     */
    void SetUeUlSyncStatus(uint16_t rnti, bool ulSynced);

    /**
     * @brief Override per-UE HARQ feedback enabled/disabled (Rel-17 IoT-NTN).
     * @param rnti UE C-RNTI.
     * @param enabled True to enable HARQ-ACK/NACK, false to disable.
     */
    void SetUeHarqFeedbackEnabled(uint16_t rnti, bool enabled);

    /**
     * @brief Override per-UE MCS and/or repetition factor (for deterministic sweeps).
     * @param rnti UE C-RNTI.
     * @param fixedMcs Optional fixed MCS.
     * @param fixedReps Optional fixed repetitions.
     */
    void SetUeLinkAdaptationOverride(uint16_t rnti,
                                     std::optional<uint8_t> fixedMcs,
                                     std::optional<uint16_t> fixedReps);

    /**
     * @brief Configure UE-specific K_UE,offset (ms) subtracted from SIB31 K_cell,offset
     *        per 3GPP TS 36.213 Rel-17 NTN (K_offset = max(0, K_cell,offset - K_UE,offset)).
     * @param rnti UE C-RNTI.
     * @param kUeOffsetMs UE-specific K_UE,offset subtraction (ms).
     */
    void SetUeKOffsetMs(uint16_t rnti, uint16_t kUeOffsetMs);

    /**
     * @brief Configure frequency hopping parameters for a UE.
     * @param rnti UE C-RNTI.
     * @param enabled True to enable narrowband frequency hopping.
     * @param intervalSf Hopping interval in subframes.
     * @param offsetNbs Hopping offset in narrowbands.
     */
    void SetUeFrequencyHopping(uint16_t rnti, bool enabled, uint16_t intervalSf, uint8_t offsetNbs);

    /**
     * @brief Send a Timing Advance MAC CE to a UE with Rel-17 K_mac activation offset.
     * @param rnti Target UE C-RNTI.
     * @param taAdjustmentUs TA adjustment in microseconds.
     */
    void SendTaCommand(uint16_t rnti, double taAdjustmentUs);

    /**
     * @brief Send a Paging message to wake an IDLE / eDRX UE.
     * @param imsi Target UE IMSI.
     * @param rnti Target UE RNTI.
     */
    void SendPaging(uint64_t imsi, uint16_t rnti);

    /**
     * @brief Set callback invoked when a UE completes 4-step RACH.
     * @param cb RachCompleteCallback.
     */
    void SetRachCompleteCallback(RachCompleteCallback cb);

    /**
     * @brief Allocate next available C-RNTI.
     * @return Unique non-zero C-RNTI.
     */
    uint16_t AllocateRnti();

    /**
     * @brief Inspect DL HARQ statistics for a UE.
     * @param rnti UE C-RNTI.
     * @return EmtcHarqStats.
     */
    EmtcHarqStats GetUeDlHarqStats(uint16_t rnti) const;

    /**
     * @brief Inspect UL HARQ statistics for a UE.
     * @param rnti UE C-RNTI.
     * @return EmtcHarqStats.
     */
    EmtcHarqStats GetUeUlHarqStats(uint16_t rnti) const;

    uint64_t GetTotalDlGrants() const;
    uint64_t GetTotalUlGrants() const;
    uint64_t GetRachSuccessCount() const;

  private:
    struct PendingRachUe
    {
        uint64_t imsi{0};
        uint16_t tempCRnti{0};
        EmtcCeLevel ceLevel{EmtcCeLevel::CE_LEVEL_0};
        EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A};
        EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1};
        EmtcDuplexMode duplexMode{EmtcDuplexMode::HD_FDD};
        uint64_t msg3EndAbsSf{0}; ///< Last scheduled UL subframe of Msg3 PUSCH
    };

    /**
     * @brief Detected Msg1 preamble queued for subframe-aligned Msg2 RAR scheduling and
     *        same-RA-RNTI multiplexing (3GPP TS 36.321 Sec. 5.1.4).
     */
    struct PendingRarRequest
    {
        uint64_t imsi{0};                                  ///< UE IMSI
        uint8_t preambleId{0};                             ///< Detected RAPID
        uint16_t tempCRnti{0};                             ///< Assigned Temporary C-RNTI
        EmtcCeLevel ceLevel{EmtcCeLevel::CE_LEVEL_0};      ///< RACH CE level
        uint64_t prachStartAbsSf{0};                       ///< Msg1 PRACH occasion start sf
        uint64_t earliestMpdcchSf{0};                      ///< Earliest RAR MPDCCH start sf
    };

    /**
     * @brief Decoded Msg3 request queued for subframe-aligned conflict-free Msg4 scheduling.
     */
    struct PendingMsg4Request
    {
        PendingRachUe ue;               ///< Pending RACH UE context
        uint64_t imsi{0};               ///< Contention resolution UE identity
        double measuredSinrDb{10.0};    ///< DL SINR reported in Msg3
        uint64_t earliestMpdcchSf{0};   ///< Earliest Msg4 MPDCCH start sf (preserving HD-FDD guard)
    };

    void OnSubframeIndication(uint64_t absSf);
    /**
     * @brief Reserve an active DL_BROADCAST (SIB1-BR / SIB31) NB 0 window in the scheduler.
     * @param startAbsSf Broadcast bundle start subframe (inclusive).
     * @param repetitions Number of consecutive 1 ms broadcast subframes on NB 0.
     */
    void OnSibBroadcast(uint64_t startAbsSf, uint16_t repetitions);
    /**
     * @brief Synchronize active and periodic DL_BROADCAST NB 0 occupancy from PHY to scheduler.
     */
    void SyncSibBroadcastReservations();
    void OnUlDataRx(uint16_t rnti,
                    uint8_t harqProcId,
                    bool decodedOk,
                    Ptr<PacketBurst> burst,
                    double combinedSinrDb,
                    double bler,
                    uint16_t repetitions,
                    uint64_t logicalSubframe);
    void OnUlCtrlRx(Ptr<EmtcControlMessage> msg, double combinedSinrDb);
    void HandleRachPreamble(Ptr<EmtcRachPreambleMessage> msg, double combinedSinrDb);
    void HandleMsg3RrcRequest(Ptr<EmtcRrcConnRequestMessage> msg, double combinedSinrDb);
    /**
     * @brief Schedule and transmit pending Msg2 RARs (with TS 36.321 Sec. 5.1.4 same-occasion
     *        same-CE-level multiplexing) and conflict-free Msg3 UL grants at subframe @p absSf.
     * @param absSf Current eNB absolute subframe index.
     */
    void SchedulePendingRars(uint64_t absSf);
    /**
     * @brief Schedule and transmit pending Msg4 RRCConnectionSetup bundles on conflict-free DL
     *        narrowbands at subframe @p absSf.
     * @param absSf Current eNB absolute subframe index.
     */
    void SchedulePendingMsg4s(uint64_t absSf);

    Ptr<EmtcEnbPhy> m_phy;
    Ptr<EmtcScheduler> m_scheduler;
    uint16_t m_nextRnti{1};

    uint8_t m_defaultHarqProcesses{8};
    uint8_t m_defaultHarqMaxRetx{3};
    bool m_defaultHarqFeedbackEnabled{true};

    std::vector<EmtcRachCeLevelConfig> m_rachCeConfigs;
    std::map<uint16_t, PendingRachUe> m_pendingRachUes;   ///< tempCRnti -> pending RACH UE
    std::vector<PendingRarRequest> m_pendingRarRequests;  ///< Queued Msg2 RAR requests
    std::vector<PendingMsg4Request> m_pendingMsg4Requests; ///< Queued Msg4 requests

    std::map<uint16_t, EmtcSchedulerUeInfo> m_ueSchedMap; ///< RNTI -> scheduler info
    std::map<uint16_t, Ptr<EmtcRlc>> m_ueDlRlcMap;        ///< RNTI -> DL RLC
    std::map<uint16_t, Ptr<EmtcRlc>> m_ueUlRlcMap;        ///< RNTI -> UL RLC
    std::map<uint16_t, uint64_t> m_rntiToImsi;            ///< RNTI -> IMSI
    std::map<uint16_t, uint16_t> m_ueKOffsetOverride;     ///< RNTI -> UE-specific K_UE,offset (ms)
    std::set<uint16_t> m_pagingWindowRntis;               ///< Unreachable RNTIs with open PTW

    RachCompleteCallback m_rachCompleteCb;

    uint64_t m_totalDlGrants{0};
    uint64_t m_totalUlGrants{0};
    uint64_t m_rachSuccessCount{0};

    /// Scheduling trace: (absSf, rnti, isUplink, mcs, tbsBytes, repetitions, harqProcId)
    TracedCallback<uint64_t, uint16_t, bool, uint8_t, uint16_t, uint16_t, uint8_t>
        m_schedulingTrace;
};

/**
 * @ingroup emtc
 * @brief UE MAC layer for 3GPP (e)MTC and Rel-17 eMTC NTN.
 *
 * Implements:
 * - 4-step CE-level RACH procedure with RSRP-based CE0..CE3 selection, automatic CE escalation,
 *   preamble repetition, and NTN-scaled RAR & contention resolution timers
 * - MPDCCH DCI processing, DL PDSCH HARQ-ACK/NACK feedback (respecting Rel-17 feedback disabling)
 * - UL PUSCH transmission from UL RLC + UL HARQ retransmission buffering + periodic/piggybacked BSR
 * - Periodic CQI/RSRP reporting and K_mac-delayed TA command application
 */
class EmtcUeMac : public Object
{
  public:
    /// RACH completion callback: (success, rnti, ceLevel, ceMode, attempts, accessDelay)
    using UeRachResultCallback =
        Callback<void, bool, uint16_t, EmtcCeLevel, EmtcCeMode, uint32_t, Time>;
    /// Paging received callback
    using PagingRxCallback = Callback<void>;

    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcUeMac();
    ~EmtcUeMac() override;

    void DoDispose() override;

    void SetPhy(Ptr<EmtcUePhy> phy);
    Ptr<EmtcUePhy> GetPhy() const;

    void SetRlcs(Ptr<EmtcRlc> dlRlc, Ptr<EmtcRlc> ulRlc);
    void SetDlHarqEntity(Ptr<EmtcHarqEntity> harq);

    void SetImsi(uint64_t imsi);
    void SetConnected(uint16_t rnti, EmtcCeMode ceMode, EmtcCeLevel ceLevel);

    /**
     * @brief Transition UE MAC to RRC_IDLE by releasing C-RNTI, timers, HARQ buffers, and PHY
     *        RNTI via ReleaseConnection() per 3GPP TS 36.331 Sec. 5.3.8.
     */
    void SetIdle();

    /**
     * @brief Release the active RRC/MAC connection state (3GPP TS 36.331 Sec. 5.3.8.3 /
     *        TS 36.321 Sec. 5.9), clearing RNTI, cancelling RACH/BSR/TA timers, and flushing
     *        active DL/UL HARQ buffers.
     */
    void ReleaseConnection();

    /**
     * @brief Initiate 4-step random access using RSRP-based CE level selection (CE0..CE3).
     * @param forcedCeLevel Optional explicit CE level override (std::nullopt = select by RSRP).
     */
    void StartRandomAccess(std::optional<EmtcCeLevel> forcedCeLevel = std::nullopt);

    /**
     * @brief Trigger a BSR / Scheduling Request when UL RLC receives new upper-layer data.
     */
    void NotifyUlDataQueued();

    /**
     * @brief Assign random stream for RACH preamble selection and backoff.
     * @param stream Starting stream number.
     * @return Number of streams consumed.
     */
    int64_t AssignStreams(int64_t stream);

    void SetRachResultCallback(UeRachResultCallback cb);
    void SetPagingRxCallback(PagingRxCallback cb);

    uint32_t GetRachAttempts() const;
    EmtcCeLevel GetCurrentCeLevel() const;
    EmtcCeMode GetCurrentCeMode() const;
    uint64_t GetAppliedTaCommands() const;

  private:
    enum class RachState : uint8_t
    {
        IDLE = 0,
        WAIT_RAR = 1,
        WAIT_MSG4 = 2,
        CONNECTED = 3
    };

    void OnDlDataRx(uint8_t harqProcId,
                    bool decodedOk,
                    Ptr<PacketBurst> burst,
                    double combinedSinrDb,
                    double bler,
                    uint16_t repetitions);
    void OnDlCtrlRx(Ptr<EmtcControlMessage> msg, double rsrpDbm, double sinrDb);

    void SendNextRachPreamble();
    void OnRarWindowTimeout();
    void OnContentionResolutionTimeout();
    void SendPeriodicBsrAndCqi();
    /**
     * @brief Schedule the next subframe-aligned PUCCH Scheduling Request / Regular BSR retry
     *        opportunity per 3GPP TS 36.211 Sec. 4.1 and TS 36.321 Sec. 5.4.4.
     */
    void SchedulePendingBsrRetry();
    /**
     * @brief Retry a deferred Regular BSR / Scheduling Request on the next available PUCCH
     *        opportunity per 3GPP TS 36.321 Sec. 5.4.4 and Sec. 5.4.5.
     */
    void RetryPendingBsr();
    /**
     * @brief Get UL PUCCH repetition count for BSR/CQI control transmissions per 3GPP TS 36.213
     *        Sec. 10.1.2.2.1 and TS 36.331 Sec. 6.3.2 (pucch-NumRepetitionCE-ModeA-r13 in
     *        {1, 2, 4, 8}; pucch-NumRepetitionCE-ModeB-r13 in {4, 8, 16, 32}).
     *
     * @return Compliant PUCCH repetition count for the active CE mode and level.
     */
    uint16_t GetPucchControlRepetitions() const;
    /**
     * @brief Apply a deferred closed-loop TA command if the UE remains connected on expectedRnti.
     *
     * @param seq Monotonic event sequence ID in m_pendingTaEvents.
     * @param expectedRnti C-RNTI active when the TA command was received.
     * @param taAdjustmentUs Closed-loop timing advance adjustment in microseconds.
     */
    void ApplyDeferredTaCommand(uint64_t seq, uint16_t expectedRnti, double taAdjustmentUs);
    /**
     * @brief Cancel all pending deferred TA command activation events.
     */
    void CancelPendingTaCommands();

    Ptr<EmtcUePhy> m_phy;
    Ptr<EmtcRlc> m_dlRlc;
    Ptr<EmtcRlc> m_ulRlc;
    Ptr<EmtcHarqEntity> m_dlHarq;

    uint64_t m_imsi{0};
    uint16_t m_rnti{0};
    uint16_t m_tempCRnti{0};

    // RACH state
    RachState m_rachState{RachState::IDLE};
    std::vector<EmtcRachCeLevelConfig> m_rachCeConfigs;
    EmtcCeLevel m_ceLevel{EmtcCeLevel::CE_LEVEL_0};
    EmtcCeMode m_ceMode{EmtcCeMode::CE_MODE_A};
    uint8_t m_pendingPreambleId{0};
    uint8_t m_attemptsAtCurrentCe{0};
    uint32_t m_procedureRachAttempts{0}; ///< Preamble attempts within current RACH procedure
    uint32_t m_totalRachAttempts{0};     ///< Cumulative preamble attempts across all procedures
    Time m_rachStartTime{Seconds(0.0)};
    EventId m_rarTimeoutEvent;
    EventId m_contentionTimeoutEvent;
    EventId m_rachRetryEvent;

    // Active DL grant expectations keyed by harqProcessId (to know feedback settings & timing)
    std::map<uint8_t, EmtcSchedulingGrant> m_activeDlGrants;

    // UL HARQ retransmission buffers keyed by harqProcessId: (ndi, PacketBurst)
    std::map<uint8_t, std::pair<bool, Ptr<PacketBurst>>> m_ulHarqBuffers;

    // Periodic BSR / CQI reporting
    Time m_bsrPeriod{MilliSeconds(20)};
    EventId m_bsrEvent;
    bool m_sendCqiOnNextPeriodicTick{false}; ///< Alternate periodic BSR and CQI under UL backlog
    bool m_pendingRegularBsr{false};         ///< True while a deferred Regular BSR / SR is pending
    EventId m_bsrRetryEvent;                 ///< Scheduled retry for a deferred Regular BSR / SR
    uint64_t m_nextTaEventSeq{0};                  ///< Monotonic key for pending deferred TA events
    std::map<uint64_t, EventId> m_pendingTaEvents; ///< Tracked deferred TA command events
    uint64_t m_appliedTaCommands{0};

    Ptr<UniformRandomVariable> m_rng;
    UeRachResultCallback m_rachResultCb;
    PagingRxCallback m_pagingRxCb;
};

} // namespace ns3

#endif // EMTC_MAC_H
