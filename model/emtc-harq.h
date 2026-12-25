/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_HARQ_H
#define EMTC_HARQ_H

#include "emtc-common.h"

#include "ns3/object.h"
#include "ns3/packet-burst.h"

#include <cstdint>
#include <optional>
#include <vector>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief State of an individual eMTC HARQ transmitter process.
 */
enum class EmtcHarqTxState : uint8_t
{
    IDLE = 0,              ///< Process available for a new transport block
    TRANSMITTING = 1,      ///< Currently transmitting repetitions on air
    AWAITING_FEEDBACK = 2, ///< Waiting for HARQ ACK/NACK after RTT + K_offset
    RETX_REQUIRED = 3      ///< NACK received; waiting for scheduler retransmission grant
};

/**
 * @ingroup emtc
 * @brief Descriptor for one TX HARQ process (supports up to 10 LTE eMTC processes and Rel-17 feedback disabling).
 */
struct EmtcHarqTxProcess
{
    uint8_t processId{0};                         ///< HARQ process index (0..9)
    EmtcHarqTxState state{EmtcHarqTxState::IDLE}; ///< Current state
    bool feedbackEnabled{true};                   ///< Rel-17 HARQ feedback enabled/disabled flag
    bool ndi{true};                               ///< Current NDI toggle
    uint8_t retxCount{0};                         ///< Retransmission count for current TB
    uint8_t maxRetx{3};                           ///< Max retransmissions before TB discard
    uint64_t txEndAbsSf{0};                       ///< Last active TX sf (MPDCCH end for UL Mode B)
    uint64_t feedbackDueAbsSf{0};                 ///< Expected feedback subframe (eNB timeline)
    EmtcSchedulingGrant lastGrant;                ///< Grant used for last transmission
    Ptr<PacketBurst> payloadBurst;                ///< Buffered TB payload for retransmission
};

/**
 * @ingroup emtc
 * @brief Soft-combining buffer for one RX HARQ process.
 */
struct EmtcHarqRxProcess
{
    uint8_t processId{0};             ///< HARQ process index (0..9)
    double combinedSinrLinear{0.0};   ///< Accumulated linear SINR across retransmissions
    uint8_t retxCount{0};             ///< Retransmission attempts accumulated
    bool lastNdi{false};              ///< Last observed NDI
    bool hasPendingSoftBuffer{false}; ///< Whether a failed TB awaits soft combining
};

/**
 * @ingroup emtc
 * @brief Descriptor for an in-flight feedback-disabled (Mode B or downgraded Mode A->B)
 *        UL PUSCH occasion awaiting arrival over NTN K_offset RTT after early HARQ release.
 */
struct EmtcDisabledUlOccasion
{
    uint64_t dataStartAbsSf{0}; ///< Scheduled UL PUSCH start subframe (logicalSubframe)
    uint64_t dataEndAbsSf{0};   ///< Scheduled UL PUSCH end subframe (inclusive)
};

/**
 * @ingroup emtc
 * @brief Aggregate HARQ statistics for a UE/direction entity.
 */
struct EmtcHarqStats
{
    uint64_t newTxCount{0};              ///< Total initial TB transmissions
    uint64_t retxCount{0};               ///< Total HARQ retransmissions
    uint64_t ackCount{0};                ///< Total ACKs received
    uint64_t nackCount{0};               ///< Total NACKs received
    uint64_t maxRetxDrops{0};            ///< TBs dropped after exceeding maxRetx
    uint64_t feedbackDisabledTxCount{0}; ///< TBs transmitted with HARQ feedback disabled
    uint64_t stallSubframes{0};          ///< Subframes where all HARQ processes were busy
};

/**
 * @ingroup emtc
 * @brief Per-UE, per-direction HARQ manager supporting 1..10 LTE eMTC processes
 *        (CE Mode A: up to 10 DL HD-FDD / 8 DL FD-FDD and UL, CE Mode B: 2) and Rel-17 NTN
 *        per-process HARQ feedback disabling.
 */
class EmtcHarqEntity : public Object
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcHarqEntity();
    ~EmtcHarqEntity() override;

    /**
     * @brief Configure the number of HARQ processes (1..10) and max retransmissions.
     * @param numProcesses Number of processes (CE Mode A: up to 10 DL HD-FDD / 8 FD-FDD and UL, CE Mode B: 2).
     * @param maxRetx Max HARQ retransmissions per TB.
     * @param defaultFeedbackEnabled Default HARQ feedback enabled flag for all processes.
     */
    void Configure(uint8_t numProcesses, uint8_t maxRetx, bool defaultFeedbackEnabled);

    /**
     * @brief Enable or disable HARQ feedback for a specific process (Rel-17 IoT-NTN,
     *        3GPP TS 36.331 ul-HARQ-Mode-r17).
     *
     * Disabling feedback (Mode B) clears any pending RX soft buffer and releases any
     * awaiting-feedback or retransmission state on @p processId without waiting for RTT.
     *
     * @param processId Process index.
     * @param enabled True to enable HARQ-ACK/NACK (Mode A), false to disable (Mode B).
     */
    void SetProcessFeedbackEnabled(uint8_t processId, bool enabled);

    /**
     * @brief Enable or disable HARQ feedback for all processes.
     * @param enabled True to enable, false to disable.
     */
    void SetAllFeedbackEnabled(bool enabled);

    /**
     * @brief Get configured number of HARQ processes.
     * @return Process count (1..10).
     */
    uint8_t GetNumProcesses() const;

    /**
     * @brief Check if a process has HARQ feedback enabled.
     * @param processId Process index.
     * @return True if feedback is enabled.
     */
    bool IsProcessFeedbackEnabled(uint8_t processId) const;

    /**
     * @brief Advance timers and transition completed TRANSMITTING processes to
     *        IDLE (if feedback disabled; UL Mode B releases after MPDCCH grant dispatch
     *        without waiting for K_offset RTT) or AWAITING_FEEDBACK (if feedback enabled),
     *        and handle timed-out feedbacks.
     * @param currentAbsSf Current absolute subframe index.
     */
    void UpdateSubframe(uint64_t currentAbsSf);

    /**
     * @brief Find a process requiring retransmission (highest priority).
     * @return Process ID if one is in RETX_REQUIRED state.
     */
    std::optional<uint8_t> GetPendingRetxProcess() const;

    /**
     * @brief Inspect the next IDLE HARQ process without advancing the allocation cursor.
     * @return Process ID if available, std::nullopt if all processes are busy.
     */
    std::optional<uint8_t> PeekIdleProcess() const;

    /**
     * @brief Inspect the next IDLE feedback-disabled (Mode B) HARQ process without advancing
     *        the allocation cursor.
     * @return Process ID if an idle Mode B process is available, std::nullopt otherwise.
     */
    std::optional<uint8_t> PeekIdleProcessWithFeedbackDisabled() const;

    /**
     * @brief Commit allocation of a specific IDLE HARQ process and advance the cursor past it.
     * @param processId Process index to allocate.
     * @return True if @p processId was valid and IDLE, false otherwise.
     */
    bool AllocateSpecificIdleProcess(uint8_t processId);

    /**
     * @brief Find an IDLE HARQ process available for a new TB.
     * @return Process ID if available, std::nullopt if all processes are busy (HARQ stall).
     */
    std::optional<uint8_t> AllocateIdleProcess();

    /**
     * @brief Start transmitting a new TB on a previously allocated IDLE process.
     * @param processId Process ID.
     * @param grant Scheduling grant.
     * @param burst Payload burst.
     */
    void StartNewTransmission(uint8_t processId,
                              const EmtcSchedulingGrant& grant,
                              Ptr<PacketBurst> burst);

    /**
     * @brief Start a HARQ retransmission on a RETX_REQUIRED process.
     * @param processId Process ID.
     * @param grant Retransmission scheduling grant.
     * @return Buffered payload burst to retransmit.
     */
    Ptr<PacketBurst> StartRetransmission(uint8_t processId, const EmtcSchedulingGrant& grant);

    /**
     * @brief Process incoming HARQ ACK/NACK feedback at the transmitter.
     *
     * Feedback targeting an IDLE or feedback-disabled (Mode B) process is ignored.
     *
     * @param processId Process ID.
     * @param ack True for ACK, false for NACK.
     */
    void ReceiveFeedback(uint8_t processId, bool ack);

    /**
     * @brief Check if all TX HARQ processes are currently busy (stalled).
     * @return True if no IDLE and no RETX_REQUIRED process exists.
     */
    bool IsStalled() const;

    /**
     * @brief Record a HARQ stall subframe event for statistics.
     */
    void RecordStallSubframe();

    /**
     * @brief Inspect a TX HARQ process descriptor.
     * @param processId Process index.
     * @return Reference to EmtcHarqTxProcess.
     */
    const EmtcHarqTxProcess& GetTxProcess(uint8_t processId) const;

    /**
     * @brief Check whether an arriving UL PUSCH bundle at @p logicalSubframe corresponds to
     *        an in-flight Mode B or downgraded Mode A->B UL grant occasion.
     * @param processId Process index.
     * @param logicalSubframe Scheduled UL PUSCH start subframe (grant.dataStartAbsSf).
     * @return True if this UL PUSCH occasion was scheduled without HARQ feedback.
     */
    bool IsDisabledUlOccasion(uint8_t processId, uint64_t logicalSubframe) const;

    /**
     * @brief Check whether an arriving UL PUSCH bundle at @p logicalSubframe may read,
     *        update, or clear the RX soft-combining buffer for @p processId.
     *
     * Bypasses soft combining for in-flight Mode B/downgraded UL occasions, Mode B processes,
     * and stale UL arrivals that do not match an active Mode A UL grant's dataStartAbsSf,
     * while preserving direct PHY Mode A soft-combining probes when the process is IDLE.
     *
     * @param processId Process index.
     * @param logicalSubframe Scheduled UL PUSCH start subframe (grant.dataStartAbsSf).
     * @return True if the UL PUSCH arrival should use the RX soft buffer.
     */
    bool ShouldUseUlRxSoftBuffer(uint8_t processId, uint64_t logicalSubframe) const;

    /**
     * @brief Check whether an arriving UL PUSCH bundle at @p logicalSubframe should drive
     *        HARQ ACK/NACK feedback for @p processId.
     *
     * Returns true only when @p processId is actively tracking a Mode A UL grant whose
     * scheduled dataStartAbsSf matches @p logicalSubframe and the occasion is not a tracked
     * feedback-disabled/downgraded UL grant.
     *
     * @param processId Process index.
     * @param logicalSubframe Scheduled UL PUSCH start subframe (grant.dataStartAbsSf).
     * @return True if ReceiveFeedback() should be invoked for this UL PUSCH arrival.
     */
    bool IsUlRxFeedbackEligible(uint8_t processId, uint64_t logicalSubframe) const;

    /**
     * @brief Update RX soft-combining buffer upon receiving a TB repetition bundle.
     *
     * For feedback-disabled (Mode B) processes, soft combining is bypassed and the RX soft
     * buffer is kept cleared so wrapped 1-bit NDIs never combine independent TBs.
     *
     * @param processId Process index.
     * @param ndi New Data Indicator.
     * @param bundleSinrLinear Combined linear SINR of the current transmission's repetitions.
     * @return Pair of (total soft-combined SINR including prior retx, retxCount).
     */
    std::pair<double, uint8_t> UpdateRxSoftBuffer(uint8_t processId,
                                                  bool ndi,
                                                  double bundleSinrLinear);

    /**
     * @brief Clear RX soft buffer after successful decode or reset.
     * @param processId Process index.
     */
    void ClearRxSoftBuffer(uint8_t processId);

    /**
     * @brief Clear all RX soft-combining buffers across every configured HARQ process
     *        (3GPP TS 36.321 Sec. 5.9 / TS 36.331 Sec. 5.3.8.3).
     */
    void ClearAllRxSoftBuffers();

    /**
     * @brief Get accumulated HARQ statistics.
     * @return EmtcHarqStats copy.
     */
    EmtcHarqStats GetStats() const;

  private:
    /**
     * @brief Record an in-flight feedback-disabled/downgraded UL PUSCH occasion for @p processId.
     * @param processId Process index.
     * @param dataStartAbsSf Scheduled UL PUSCH start subframe.
     * @param dataEndAbsSf Scheduled UL PUSCH end subframe (inclusive).
     */
    void RecordDisabledUlOccasion(uint8_t processId,
                                  uint64_t dataStartAbsSf,
                                  uint64_t dataEndAbsSf);

    std::vector<EmtcHarqTxProcess> m_txProcesses; ///< TX HARQ processes
    std::vector<EmtcHarqRxProcess> m_rxProcesses; ///< RX soft-combining buffers
    std::vector<std::vector<EmtcDisabledUlOccasion>>
        m_disabledUlOccasions;                    ///< In-flight Mode B/downgraded UL PUSCH windows
    uint8_t m_numProcesses{8};                    ///< Active HARQ process count
    uint8_t m_maxRetx{3};                         ///< Max retransmissions
    uint8_t m_nextAllocCursor{0};                 ///< Round-robin allocation cursor
    EmtcHarqStats m_stats;                        ///< Statistics counters
};

} // namespace ns3

#endif // EMTC_HARQ_H
