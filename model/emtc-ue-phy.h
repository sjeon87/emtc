/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_UE_PHY_H
#define EMTC_UE_PHY_H

#include "emtc-control-messages.h"
#include "emtc-harq.h"
#include "emtc-phy.h"
#include "emtc-power-saving.h"

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/mobility-model.h"
#include "ns3/packet-burst.h"
#include "ns3/traced-callback.h"

#include <cstdint>
#include <list>
#include <map>
#include <tuple>
#include <utility>
#include <vector>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief UE physical layer for 3GPP (e)MTC (Cat-M1/Cat-M2, HD-FDD/FD-FDD, CE Mode A/B)
 *        and Rel-17 eMTC NTN.
 *
 * Implements:
 * - Single-narrowband (Cat-M1: 6 PRB) and wideband (Cat-M2: 24 PRB) RX/TX with RF retuning penalty
 * - Half-Duplex FDD (HD-FDD Type B) TX/RX guard enforcement (1 ms switching time)
 * - MPDCCH/PDSCH repetition accumulation and HARQ soft combining
 * - SIB1-BR and Rel-17 SIB31 reception and DL RSRP/SINR measurement
 * - NTN GNSS-assisted TA and Doppler pre-compensation with configurable residual errors
 * - Rel-17 TS 36.331 T317 UL synchronization validity timer & real OTA SIB31 re-acquisition
 * - Rel-17 256 ms maximum continuous UL transmission segmentation with re-sync gaps
 * - Elevation angle visibility check & radio link failure notification
 */
class EmtcUePhy : public EmtcPhy
{
  public:
    /// Callback invoked on decoded DL PDSCH TB:
    /// (harqProcId, decodedOk, burst, combinedSinrDb, bler, repetitions)
    using DlDataRxCallback =
        Callback<void, uint8_t, bool, Ptr<PacketBurst>, double, double, uint16_t>;
    /// Callback invoked on decoded DL control messages (SIB1-BR, SIB31, MPDCCH DCI, RAR, Msg4, TA, Paging)
    using DlCtrlRxCallback = Callback<void, Ptr<EmtcControlMessage>, double, double>;
    /// Callback invoked when NTN elevation visibility or T317 sync status changes: (isVisible, isUlSynced)
    using NtnSyncStatusCallback = Callback<void, bool, bool>;

    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcUePhy();
    ~EmtcUePhy() override;

    void DoInitialize() override;
    void DoDispose() override;

    // UE identity & capabilities
    void SetImsi(uint64_t imsi);
    uint64_t GetImsi() const;

    void SetRnti(uint16_t rnti);
    uint16_t GetRnti() const;

    void SetUeCategory(EmtcUeCategory cat);
    EmtcUeCategory GetUeCategory() const;

    void SetDuplexMode(EmtcDuplexMode mode);
    EmtcDuplexMode GetDuplexMode() const;

    /**
     * @brief Provide serving eNB mobility model so UE can compute NTN geometry/Doppler/TA.
     * @param enbMobility MobilityModel of the serving eNB (or satellite).
     */
    void SetServingEnbMobility(Ptr<MobilityModel> enbMobility);

    /**
     * @brief Attach DL RX HARQ entity for soft-combining across DL retransmissions.
     * @param harqEntity Pointer to DL EmtcHarqEntity.
     */
    void SetDlHarqEntity(Ptr<EmtcHarqEntity> harqEntity);

    /**
     * @brief Attach power-saving model so TX/RX bursts update UE energy consumption.
     * @param powerModel Pointer to EmtcPowerSavingModel.
     */
    void SetPowerSavingModel(Ptr<EmtcPowerSavingModel> powerModel);

    /**
     * @brief Update cached SIB31 NTN parameters (e.g., on SIB31 reception or initial attach).
     * @param sib31 Rel-17 SIB31 NTN config.
     */
    void ApplySib31Config(const EmtcNtnSib31Config& sib31);

    /**
     * @brief Get last received SIB31 configuration.
     * @return Const reference to EmtcNtnSib31Config.
     */
    const EmtcNtnSib31Config& GetSib31Config() const;

    /**
     * @brief Apply closed-loop Timing Advance adjustment (from RAR or TA Command MAC CE).
     * @param deltaTaUs Timing advance adjustment in microseconds.
     */
    void ApplyClosedLoopTaAdjustment(double deltaTaUs);

    /**
     * @brief Get accumulated closed-loop Timing Advance offset (N_TA) in microseconds.
     * @return Closed-loop TA adjustment in microseconds.
     */
    double GetClosedLoopTaUs() const;

    /**
     * @brief Transmit a Msg1 PRACH preamble repetition bundle on the UL channel.
     * @param preambleMsg PRACH preamble message.
     * @param narrowbandIndex Narrowband used for PRACH.
     */
    void SendPrachPreamble(Ptr<EmtcRachPreambleMessage> preambleMsg, uint8_t narrowbandIndex = 0);

    /**
     * @brief Transmit an UL PUSCH repetition bundle per scheduling grant (supports 256 ms NTN
     *        segmentation, frequency hopping, TA/Doppler pre-compensation, and HD-FDD tracking).
     * @param grant UL scheduling grant (in eNB reference timeline).
     * @param burst Data packet burst (may be null for Msg3-only PUSCH).
     * @param ctrlMsgs Optional control messages carried on PUSCH (e.g., Msg3, BSR).
     * @return True if scheduled causally, false if dropped due to visibility/T317/non-causal K_offset.
     */
    bool SendUlData(const EmtcSchedulingGrant& grant,
                    Ptr<PacketBurst> burst,
                    const std::list<Ptr<EmtcControlMessage>>& ctrlMsgs = {});

    /**
     * @brief Transmit an UL PUCCH control bundle (HARQ-ACK/NACK, BSR, CQI).
     * @param msg Control message.
     * @param targetEnbAbsSf Scheduled eNB arrival subframe (0 to transmit immediately).
     * @param repetitions PUCCH repetition count.
     * @param ceMode Active CE mode.
     * @return True if scheduled, false if dropped.
     */
    bool SendUlControl(Ptr<EmtcControlMessage> msg,
                       uint64_t targetEnbAbsSf,
                       uint16_t repetitions = 1,
                       EmtcCeMode ceMode = EmtcCeMode::CE_MODE_A);

    /**
     * @brief Compute current NTN link state (if NTN enabled).
     * @return EmtcNtnLinkState snapshot.
     */
    EmtcNtnLinkState GetCurrentNtnLinkState() const;

    /**
     * @brief Get last computed GNSS pre-compensation result.
     * @return EmtcNtnPrecompResult snapshot.
     */
    EmtcNtnPrecompResult GetLastPrecompResult() const;

    /**
     * @brief Check if UE currently has valid UL synchronization (T317 not expired and satellite visible).
     * @return True if UL synchronized.
     */
    bool IsUlSynchronized() const;

    /**
     * @brief Get last measured DL RSRP in dBm.
     * @return RSRP in dBm.
     */
    double GetLastRsrpDbm() const;

    /**
     * @brief Get last measured per-subframe DL SINR in dB.
     * @return SINR in dB.
     */
    double GetLastSinrDb() const;

    // Diagnostic counters
    uint64_t GetNonCausalDropCount() const;
    uint64_t GetHdFddConflictDropCount() const;
    /**
     * @brief Get count of TS 36.331 T317 UL synchronization validity timer expirations.
     * @return Number of T317 expirations.
     */
    uint64_t GetT317ExpiryCount() const;
    uint64_t GetUlResyncGapCount() const;

    // Upper-layer callback setters
    void SetDlDataRxCallback(DlDataRxCallback cb);
    void SetDlCtrlRxCallback(DlCtrlRxCallback cb);
    void SetNtnSyncStatusCallback(NtnSyncStatusCallback cb);

  private:
    struct DlRepAccumulator
    {
        uint8_t harqProcessId{0};
        bool ndi{true};
        uint8_t mcs{0};
        uint16_t tbsBytes{0};
        uint8_t numPrbs{0};           ///< Allocated PRB count
        uint8_t narrowbandIndex{0};   ///< Narrowband index (for RAR authorization release)
        uint16_t totalRepetitions{1}; ///< Total repetition count R
        bool isRar{false};            ///< True if bundle carries non-HARQ Msg2 RAR (RA-RNTI)
        EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A};
        EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1};
        Time expiryTime{Seconds(0.0)}; ///< Absolute time after which an incomplete bundle expires
        std::vector<double> subframeSinrs;
        std::vector<double> rsrpDbmSamples;
        Ptr<PacketBurst> packetBurst;
        std::list<Ptr<EmtcControlMessage>> ctrlMsgs;
    };

    /**
     * @brief MPDCCH-authorized unicast DL PDSCH grant paired with its UE-local reception window.
     */
    struct AuthorizedDlGrantEntry
    {
        EmtcSchedulingGrant grant;          ///< Decoded MPDCCH DL scheduling grant
        Time expectedRxStart{Seconds(0.0)}; ///< UE-local expected PDSCH reception start (S + d)
        Time expectedRxEnd{Seconds(0.0)};   ///< UE-local expected PDSCH reception end (S + R + d)
    };

    /**
     * @brief Tracked pending deferred UL RF subframe transmission event.
     */
    struct PendingUlTxEvent
    {
        EventId event;                  ///< Scheduled Simulator event
        uint64_t bundleId{0};           ///< Owning UL bundle identifier
        bool isUnscheduledPucch{false}; ///< True for unscheduled BSR/CQI PUCCH (preemptible)
    };

    /**
     * @brief Active or scheduled UL RF transmission busy window [start, end).
     */
    struct UlTxWindow
    {
        uint64_t bundleId{0};           ///< Owning UL bundle identifier
        Time start{Seconds(0.0)};       ///< Window start time (inclusive)
        Time end{Seconds(0.0)};         ///< Window end time (exclusive)
        bool isUnscheduledPucch{false}; ///< True for unscheduled BSR/CQI PUCCH (preemptible)
    };

    void HandleDlSpectrumRxEnd(Ptr<const EmtcSpectrumSignalParameters> params,
                               double rawSinrLinear,
                               double rxPowerDbm);
    /**
     * @brief Schedule or immediately execute an UL RF subframe transmission while tracking its
     *        pending EventId so T317 expiry, visibility loss, or higher-priority UL preemption
     *        can abort in-flight bundles.
     *
     * @param delay Delay from Simulator::Now() until RF transmission start.
     * @param params UL spectrum signal parameters.
     * @param bundleId Owning UL bundle identifier.
     * @param isUnscheduledPucch True for preemptible unscheduled BSR/CQI PUCCH bundles.
     */
    void ScheduleUlTransmission(Time delay,
                                Ptr<EmtcSpectrumSignalParameters> params,
                                uint64_t bundleId,
                                bool isUnscheduledPucch);
    /**
     * @brief Trampoline invoked when a tracked deferred UL transmission event fires.
     *
     * @param seq Monotonic sequence ID in m_pendingUlTxEvents.
     * @param params UL spectrum signal parameters.
     */
    void OnScheduledUlTransmission(uint64_t seq, Ptr<EmtcSpectrumSignalParameters> params);
    /**
     * @brief Cancel all pending scheduled UL RF transmissions (e.g., on T317 expiry or RLF).
     */
    void CancelPendingUlTransmissions();
    void TransmitOnUlChannel(Ptr<EmtcSpectrumSignalParameters> params);
    /**
     * @brief Verify NTN satellite visibility and TS 36.331 T317 UL sync validity before UL TX.
     * @param outLinkState Populated with instantaneous NTN link state.
     * @return True if UL transmission is permitted, false if blocked by visibility or T317 expiry.
     */
    bool CheckT317AndVisibility(EmtcNtnLinkState& outLinkState);
    /**
     * @brief Proactive handler invoked when TS 36.331 T317 UL sync validity timer expires.
     */
    void OnT317Expiry();

    /**
     * @brief Remove expired unconsumed MPDCCH DL grant authorizations.
     *
     * @param currentLogicalSf Current eNB-reference logical subframe.
     */
    void PruneStaleAuthorizedGrants(uint64_t currentLogicalSf);

    /**
     * @brief Handle power-saving state transitions and clear in-flight DL accumulators on deep
     *        sleep (eDRX/PSM).
     *
     * @param oldState Previous EmtcPowerState value.
     * @param newState New EmtcPowerState value.
     * @param totalEnergyJoules Cumulative energy consumed in Joules.
     */
    void OnPowerStateChange(uint8_t oldState, uint8_t newState, double totalEnergyJoules);

    /**
     * @brief Clear all in-flight DL repetition accumulators and pending MPDCCH DL/RAR grant
     *        authorizations.
     */
    void ClearDlAccumulatorsAndGrants();

    /**
     * @brief Discard expired incomplete DL repetition accumulators and release their single-use
     *        PDSCH grant authorizations.
     *
     * @param now Current simulation time.
     */
    void PruneExpiredDlAccumulators(Time now);

    /**
     * @brief Remove completed UL transmission busy windows ending at or before @p now.
     *
     * @param now Current simulation time.
     */
    void PruneExpiredUlTxWindows(Time now);

    /**
     * @brief Record a scheduled or active UL RF transmission window [start, end) to enforce
     *        single-carrier UL exclusion across PUSCH, PRACH, and PUCCH.
     *
     * @param now Current simulation time for pruning completed windows.
     * @param bundleId Owning UL bundle identifier.
     * @param start UL transmission start time.
     * @param end UL transmission end time (exclusive).
     * @param isUnscheduledPucch True for preemptible unscheduled BSR/CQI PUCCH bundles.
     */
    void RecordUlTxWindow(Time now,
                          uint64_t bundleId,
                          Time start,
                          Time end,
                          bool isUnscheduledPucch);

    /**
     * @brief Preempt and cancel pending subframes of any lower-priority unscheduled UL PUCCH
     *        bundle whose window overlaps a higher-priority scheduled UL window [txStart, txEnd).
     *
     * @param now Current simulation time.
     * @param txStart Higher-priority UL transmission start time.
     * @param txEnd Higher-priority UL transmission end time (exclusive).
     */
    void PreemptOverlappingUnscheduledPucch(Time now, Time txStart, Time txEnd);

    /**
     * @brief Check whether a candidate UL transmission [txStart, txEnd) overlaps any active or
     *        scheduled UL transmission window (PUSCH, PRACH, or PUCCH).
     *
     * @param txStart Candidate UL transmission start time.
     * @param txEnd Candidate UL transmission end time (exclusive).
     * @return True if [txStart, txEnd) conflicts with an existing UL transmission.
     */
    bool HasUlTxOverlap(Time txStart, Time txEnd) const;

    /**
     * @brief Check whether a candidate HD-FDD UL transmission [txStart, txEnd) conflicts with any
     *        MPDCCH-authorized unicast DL PDSCH reception window or its HD-FDD switching guard.
     *
     * @param txStart Candidate UL transmission start time.
     * @param txEnd Candidate UL transmission end time (exclusive).
     * @return True if [txStart, txEnd) conflicts with an authorized DL PDSCH window.
     */
    bool HasAuthorizedDlConflict(Time txStart, Time txEnd) const;

    /**
     * @brief Check whether any valid DL signal destined for this UE is currently in flight on
     *        m_dlSpectrumPhy with EndRx not yet executed (including at t == EndRx before EndRx).
     *
     * @return True if an active in-flight DL reception is in progress for this UE.
     */
    bool HasActiveInFlightDlRx() const;

    uint64_t m_imsi{0};
    uint16_t m_rnti{0};
    EmtcUeCategory m_ueCategory{EmtcUeCategory::CAT_M1};
    EmtcDuplexMode m_duplexMode{EmtcDuplexMode::HD_FDD};
    Time m_hdFddSwitchGuard{MilliSeconds(1)}; ///< HD-FDD TX/RX switching guard (1 ms)

    Ptr<MobilityModel> m_servingEnbMobility; ///< Serving eNB/satellite mobility
    Ptr<EmtcHarqEntity> m_dlHarqEntity;      ///< DL RX HARQ soft buffer
    Ptr<EmtcPowerSavingModel> m_powerModel;  ///< Power saving & energy tracker

    EmtcNtnSib31Config m_sib31;           ///< Last received Rel-17 SIB31 NTN config
    mutable EmtcNtnPrecompResult m_lastPrecomp;
    Time m_t317ExpiryTime{Seconds(0.0)};  ///< Absolute expiry time of TS 36.331 T317 timer
    bool m_t317Expired{false};            ///< True after T317 expiry until fresh OTA SIB31 decode
    EventId m_t317ExpiryEvent;            ///< Proactive T317 expiry event
    bool m_lastVisible{true};
    double m_closedLoopTaUs{0.0};         ///< Closed-loop TA command offset (us)
    uint64_t m_nextUlBundleId{0};   ///< Monotonic bundle ID for UL TX windows and events
    uint64_t m_nextUlTxEventSeq{0}; ///< Monotonic key generator for pending UL TX events
    std::map<uint64_t, PendingUlTxEvent> m_pendingUlTxEvents; ///< Tracked deferred UL RF TX events
    /// Active and scheduled UL TX windows [start, end) across PUSCH, PRACH, and PUCCH
    std::vector<UlTxWindow> m_ulTxWindows;

    // HD-FDD active TX/RX window tracking
    Time m_txBusyUntil{Seconds(0.0)};
    Time m_rxBusyUntil{Seconds(0.0)};
    uint8_t m_lastRxNarrowband{0};
    bool m_hasLastRxNb{false};
    uint8_t m_lastBroadcastRxNarrowband{0}; ///< Last DL_BROADCAST narrowband (isolated from unicast)
    bool m_hasLastBroadcastRxNb{false};     ///< True after receiving a DL_BROADCAST subframe

    // Measurements
    double m_lastRsrpDbm{-100.0};
    double m_lastSinrDb{10.0};

    // Counters
    uint64_t m_nonCausalDrops{0};
    uint64_t m_hdFddConflictDrops{0};
    uint64_t m_t317ExpiryCount{0}; ///< Number of TS 36.331 T317 expirations
    uint64_t m_ulResyncGapCount{0};

    /// Key: (signalType, rnti, harqProcId, logicalSubframe, isRar, rarNarrowband)
    /// For non-HARQ Msg2 RAR (isRar=true, rnti=0), rarNarrowband carries narrowbandIndex to
    /// isolate concurrent RAR bundles across narrowbands; for unicast/broadcast bundles it is 0
    /// so frequency-hopped repetitions accumulate into one bundle.
    using DlAccKey = std::tuple<uint8_t, uint16_t, uint8_t, uint64_t, bool, uint8_t>;
    std::map<DlAccKey, DlRepAccumulator> m_dlAccumulators;

    /// Key: (harqProcId, dataStartAbsSf) for MPDCCH-authorized unicast DL PDSCH grants
    using AuthorizedDlGrantKey = std::pair<uint8_t, uint64_t>;
    std::map<AuthorizedDlGrantKey, AuthorizedDlGrantEntry> m_authorizedDlGrants;

    /// Key: (dataStartAbsSf, startNarrowband) for MPDCCH-authorized non-HARQ Msg2 RAR grants
    using AuthorizedRarGrantKey = std::pair<uint64_t, uint8_t>;
    /// Count of MPDCCH-authorized non-HARQ Msg2 RAR PDSCH assignments keyed by (sf, narrowband)
    std::map<AuthorizedRarGrantKey, uint32_t> m_authorizedRarGrants;

    DlDataRxCallback m_dlDataRxCb;
    DlCtrlRxCallback m_dlCtrlRxCb;
    NtnSyncStatusCallback m_ntnSyncStatusCb;

    /// Trace fired on every DL TB decode: (cellId, rnti, mcs, reps, combinedSinrDb, bler, ok)
    TracedCallback<uint16_t, uint16_t, uint8_t, uint16_t, double, double, bool> m_dlPhyRxTrace;
};

} // namespace ns3

#endif // EMTC_UE_PHY_H
