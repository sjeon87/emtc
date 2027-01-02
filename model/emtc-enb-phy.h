/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_ENB_PHY_H
#define EMTC_ENB_PHY_H

#include "emtc-control-messages.h"
#include "emtc-harq.h"
#include "emtc-phy.h"

#include "ns3/callback.h"
#include "ns3/event-id.h"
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
 * @brief eNB physical layer for 3GPP (e)MTC and eMTC NTN.
 *
 * Drives the 1 ms TTI subframe clock, broadcasts SIB1-BR and Rel-17 SIB31 (NTN),
 * transmits MPDCCH and PDSCH repetition bundles with narrowband frequency hopping,
 * applies transparent-payload feeder link delay when configured, and receives/soft-combines
 * UL PRACH preambles (with collision detection), PUSCH data, and PUCCH HARQ/BSR/CQI messages.
 */
class EmtcEnbPhy : public EmtcPhy
{
  public:
    /// Callback invoked on every 1 ms eNB subframe tick: (absSubframe)
    using SubframeIndicationCallback = Callback<void, uint64_t>;
    /// Callback invoked when UL PUSCH TB decoding finishes:
    /// (rnti, harqProcId, decodedOk, burst, combinedSinrDb, bler, repetitions)
    using UlDataRxCallback =
        Callback<void, uint16_t, uint8_t, bool, Ptr<PacketBurst>, double, double, uint16_t>;
    /// Extended callback invoked when UL PUSCH TB decoding finishes, including the scheduled
    /// PUSCH start subframe (logicalSubframe / grant.dataStartAbsSf):
    /// (rnti, harqProcId, decodedOk, burst, combinedSinrDb, bler, repetitions, logicalSubframe)
    using UlDataRxWithSubframeCallback = Callback<void,
                                                  uint16_t,
                                                  uint8_t,
                                                  bool,
                                                  Ptr<PacketBurst>,
                                                  double,
                                                  double,
                                                  uint16_t,
                                                  uint64_t>;
    /// Callback invoked when UL control message (PRACH, HARQ-ACK, BSR, CQI, Msg3) is decoded
    using UlCtrlRxCallback = Callback<void, Ptr<EmtcControlMessage>, double>;
    /// Callback invoked when DL_BROADCAST (SIB1-BR / SIB31) transmits a repetition bundle:
    /// (startAbsSf, repetitions)
    using SibBroadcastCallback = Callback<void, uint64_t, uint16_t>;

    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcEnbPhy();
    ~EmtcEnbPhy() override;

    void DoInitialize() override;
    void DoDispose() override;

    /**
     * @brief Start the 1 ms subframe clock (idempotent).
     */
    void Start();

    /**
     * @brief Stop the 1 ms subframe clock.
     */
    void Stop();

    /**
     * @brief Check whether the 1 ms subframe clock is currently running.
     * @return True if periodic subframe ticking is active.
     */
    bool IsRunning() const;

    /**
     * @brief Get current absolute subframe index (1 ms TTI).
     * @return Current absolute subframe number.
     */
    uint64_t GetCurrentAbsSubframe() const;

    /**
     * @brief Configure SIB1-BR parameters broadcast periodically by the cell.
     * @param rachConfigs RACH CE0..CE3 configurations.
     */
    void SetRachCeConfigs(const std::vector<EmtcRachCeLevelConfig>& rachConfigs);

    /**
     * @brief Update and broadcast Rel-17 SIB31 NTN parameters.
     * @param sib31 Active SIB31 NTN configuration.
     */
    void SetSib31Config(const EmtcNtnSib31Config& sib31);

    /**
     * @brief Get active SIB31 configuration.
     * @return Const reference to EmtcNtnSib31Config.
     */
    const EmtcNtnSib31Config& GetSib31Config() const;

    /**
     * @brief Set periodic SIB broadcast interval (default 80 ms per SIB1-BR).
     * @param interval Broadcast interval.
     */
    void SetSibBroadcastInterval(Time interval);

    /**
     * @brief Get configured periodic SIB broadcast interval.
     * @return Configured broadcast interval.
     */
    Time GetSibBroadcastInterval() const;

    /**
     * @brief Get effective periodic SIB broadcast interval in subframes (1 ms TTI),
     *        clamped to at least max(10, SibBroadcastRepetitions) to prevent self-overlap.
     * @return Effective broadcast interval in subframes.
     */
    uint64_t GetEffectiveSibBroadcastIntervalSubframes() const;

    /**
     * @brief Get the next scheduled periodic SIB broadcast start subframe (inclusive).
     * @return Next periodic broadcast start subframe.
     */
    uint64_t GetNextPeriodicSibBroadcastSubframe() const;

    /**
     * @brief Get currently active DL_BROADCAST windows [startAbsSf, endAbsSf] on NB 0.
     * @return Const reference to active broadcast windows.
     */
    const std::vector<std::pair<uint64_t, uint64_t>>& GetActiveSibBroadcastWindows() const;

    /**
     * @brief Set SIB1-BR / Rel-17 SIB31-NTN repetition count per broadcast bundle.
     *
     * Quantized to the 3GPP TS 36.213 Sec. 7.1.7.2.7 valid SIB1-BR repetition set {4, 8, 16}
     * (default 16 for CE Mode B / 164 dB MCL coverage).
     *
     * @param repetitions Desired broadcast repetition count.
     */
    void SetSibBroadcastRepetitions(uint16_t repetitions);

    /**
     * @brief Get configured SIB1-BR / Rel-17 SIB31-NTN repetition count per broadcast bundle.
     * @return Broadcast repetition count in {4, 8, 16}.
     */
    uint16_t GetSibBroadcastRepetitions() const;

    /**
     * @brief Trigger an immediate SIB1-BR + SIB31 broadcast (useful on startup / ephemeris update).
     */
    void BroadcastSystemInfo();

    /**
     * @brief Transmit a downlink MPDCCH DCI repetition bundle.
     * @param dci MPDCCH DCI message carrying the EmtcSchedulingGrant.
     */
    void SendMpdcchDci(Ptr<EmtcMpdcchDciMessage> dci);

    /**
     * @brief Transmit a downlink PDSCH repetition bundle carrying user data and/or control (RAR/Msg4).
     * @param grant Scheduling grant defining narrowband, hopping, repetitions, MCS, HARQ ID.
     * @param burst Data packet burst (may be null for control-only PDSCH).
     * @param ctrlMsgs Optional control messages piggybacked on PDSCH (e.g., RAR, Msg4, TA, Paging).
     */
    void SendDlData(const EmtcSchedulingGrant& grant,
                    Ptr<PacketBurst> burst,
                    const std::list<Ptr<EmtcControlMessage>>& ctrlMsgs = {});

    /**
     * @brief Transmit a lightweight downlink control message (e.g., Paging or TA Command).
     * @param rnti Target UE RNTI (0 for paging broadcast).
     * @param msg Control message.
     * @param repetitions Control repetitions.
     */
    void SendDlControl(uint16_t rnti, Ptr<EmtcControlMessage> msg, uint16_t repetitions = 1);

    /**
     * @brief Register UL RX HARQ entity for a connected UE so PUSCH retransmissions soft-combine.
     * @param rnti UE C-RNTI.
     * @param harqEntity Shared or per-UE UL RX HARQ entity.
     */
    void RegisterUeUlHarq(uint16_t rnti, Ptr<EmtcHarqEntity> harqEntity);

    /**
     * @brief Remove UL RX HARQ state for a UE.
     * @param rnti UE C-RNTI.
     */
    void UnregisterUeUlHarq(uint16_t rnti);

    // Upper-layer callback setters
    void SetSubframeIndicationCallback(SubframeIndicationCallback cb);
    void SetUlDataRxCallback(UlDataRxCallback cb);
    /**
     * @brief Register UL data reception callback including the scheduled logical subframe.
     * @param cb Extended callback carrying logicalSubframe (grant.dataStartAbsSf).
     */
    void SetUlDataRxWithSubframeCallback(UlDataRxWithSubframeCallback cb);
    void SetUlCtrlRxCallback(UlCtrlRxCallback cb);
    /**
     * @brief Register callback notified whenever BroadcastSystemInfo() transmits on DL NB 0.
     * @param cb Callback receiving (startAbsSf, repetitions).
     */
    void SetSibBroadcastCallback(SibBroadcastCallback cb);

    /**
     * @brief Get total detected PRACH preamble collisions at this eNB.
     * @return Collision count.
     */
    uint64_t GetPrachCollisionCount() const;

  private:
    struct UlRepAccumulator
    {
        uint16_t rnti{0};
        uint8_t harqProcessId{0};
        bool ndi{true};
        uint8_t mcs{0};
        uint16_t tbsBytes{0};
        uint8_t numPrbs{0};
        uint16_t totalRepetitions{1};
        uint64_t logicalSubframe{0};
        EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A};
        EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1};
        std::vector<double> subframeSinrs;
        Ptr<PacketBurst> packetBurst;
        std::list<Ptr<EmtcControlMessage>> ctrlMsgs;
    };

    struct PrachOccasionEntry
    {
        uint64_t imsi{0};
        Ptr<EmtcRachPreambleMessage> msg;
        std::vector<double> subframeSinrs;
        bool collided{false};
    };

    void SubframeTick();
    void TransmitOnDlChannel(Ptr<EmtcSpectrumSignalParameters> params);
    /**
     * @brief Get one-way feeder link delay for transparent NTN payloads from attached EmtcNtnModel.
     * @return One-way feeder link delay (zero for terrestrial or regenerative payloads).
     */
    Time GetEffectiveFeederLinkDelay() const;
    void HandleUlSpectrumRxEnd(Ptr<const EmtcSpectrumSignalParameters> params,
                               double rawSinrLinear,
                               double rxPowerDbm);
    void ProcessUlRxAfterFeeder(Ptr<const EmtcSpectrumSignalParameters> params,
                                double rawSinrLinear,
                                double rxPowerDbm);
    void FinalizePrachOccasion(uint64_t startAbsSf, uint8_t preambleId);

    uint64_t m_currentAbsSf{0};              ///< Current 1 ms TTI counter
    bool m_running{false};                   ///< Clock active flag
    EventId m_subframeEvent;                 ///< Next 1 ms tick event
    Time m_sibBroadcastInterval{MilliSeconds(80)}; ///< SIB1-BR / SIB31 periodicity
    uint16_t m_sibBroadcastRepetitions{16};        ///< TS 36.213 Sec. 7.1.7.2.7 SIB repetitions ({4, 8, 16})
    uint64_t m_lastSibBroadcastSf{0};              ///< Last periodic SIB broadcast start subframe
    uint64_t m_lastSibBroadcastEndSf{0};           ///< Last periodic SIB broadcast end subframe
    bool m_hasPeriodicSibBroadcast{false};         ///< True after first periodic SIB broadcast
    std::vector<std::pair<uint64_t, uint64_t>>
        m_activeSibWindows;                        ///< Active DL_BROADCAST [startSf, endSf] windows on NB 0

    std::vector<EmtcRachCeLevelConfig> m_rachCeConfigs; ///< Cell RACH CE0..CE3 config
    EmtcNtnSib31Config m_sib31;                         ///< Active Rel-17 SIB31 NTN config

    /// Key: (rnti, signalType, harqProcId, logicalSubframe)
    using UlAccKey = std::tuple<uint16_t, uint8_t, uint8_t, uint64_t>;
    std::map<UlAccKey, UlRepAccumulator> m_ulAccumulators; ///< In-progress UL repetition bundles

    /// PRACH tracking keyed by (startAbsSf, preambleId) for collision detection + combining
    using PrachKey = std::pair<uint64_t, uint8_t>;
    std::map<PrachKey, std::vector<PrachOccasionEntry>> m_prachOccasions;
    std::map<PrachKey, EventId> m_prachFinalizeEvents;
    uint64_t m_prachCollisions{0};

    std::map<uint16_t, Ptr<EmtcHarqEntity>> m_ueUlHarqMap; ///< Per-UE UL soft buffers

    SubframeIndicationCallback m_subframeCb;
    UlDataRxCallback m_ulDataRxCb;
    UlDataRxWithSubframeCallback m_ulDataRxWithSfCb;
    UlCtrlRxCallback m_ulCtrlRxCb;
    SibBroadcastCallback m_sibBroadcastCb;

    /// Trace fired on every UL TB decode: (cellId, rnti, mcs, reps, combinedSinrDb, bler, ok)
    TracedCallback<uint16_t, uint16_t, uint8_t, uint16_t, double, double, bool> m_ulPhyRxTrace;
};

} // namespace ns3

#endif // EMTC_ENB_PHY_H
