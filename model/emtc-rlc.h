/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_RLC_H
#define EMTC_RLC_H

#include "ns3/callback.h"
#include "ns3/header.h"
#include "ns3/object.h"
#include "ns3/packet-burst.h"
#include "ns3/packet.h"

#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <vector>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Compact RLC segmentation/reassembly header carried inside eMTC MAC transport blocks.
 *
 * Enables arbitrary-size IP packets (e.g., 100..1500 bytes) to be segmented across
 * small Cat-M1/CE Mode B transport blocks (e.g., 19..125 bytes) and reassembled cleanly.
 */
class EmtcRlcHeader : public Header
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcRlcHeader() = default;
    ~EmtcRlcHeader() override = default;

    TypeId GetInstanceTypeId() const override;
    void Print(std::ostream& os) const override;
    uint32_t GetSerializedSize() const override;
    void Serialize(Buffer::Iterator start) const override;
    uint32_t Deserialize(Buffer::Iterator start) override;

    uint32_t sduId{0};       ///< Monotonic SDU sequence identifier
    uint16_t segOffset{0};   ///< Byte offset of this segment within the SDU
    uint16_t totalSduSize{0}; ///< Total original SDU byte length
    uint16_t payloadSize{0}; ///< Byte length of this segment payload
};

/**
 * @ingroup emtc
 * @brief Lightweight eMTC RLC entity supporting SDU queuing, segmentation into TB-sized
 *        PDUs, and out-of-order tolerant reassembly.
 */
class EmtcRlc : public Object
{
  public:
    /// Callback invoked whenever a complete SDU is reassembled: (packet)
    using RxSduCallback = Callback<void, Ptr<Packet>>;

    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    EmtcRlc();
    ~EmtcRlc() override;

    void DoDispose() override;

    /**
     * @brief Enqueue an upper-layer IP packet (SDU) for transmission.
     * @param sdu IP packet to queue.
     * @return True if queued, false if dropped due to buffer overflow.
     */
    bool EnqueueSdu(Ptr<Packet> sdu);

    /**
     * @brief Get total queued payload + framing bytes awaiting transmission.
     * @return Queued byte count (used for scheduling and BSR).
     */
    uint32_t GetBufferBytes() const;

    /**
     * @brief Build a transport block PacketBurst fitting within tbsBytes.
     * @param tbsBytes Maximum transport block capacity in bytes.
     * @return PacketBurst containing one or more RLC PDU segments (null if queue empty or TB too small).
     */
    Ptr<PacketBurst> BuildTransportBlock(uint16_t tbsBytes);

    /**
     * @brief Process a received MAC transport block PacketBurst and deliver complete SDUs.
     * @param burst Received PacketBurst.
     */
    void ReceiveTransportBlock(Ptr<PacketBurst> burst);

    /**
     * @brief Set callback invoked when a complete SDU is reassembled.
     * @param cb RxSduCallback.
     */
    void SetRxSduCallback(RxSduCallback cb);

    /**
     * @brief Reset RLC state upon RRC connection release or re-establishment per TS 36.331
     *        Sec. 5.3.8.3.
     *
     * Clears RX reassembly and duplicate-suppression state so newly admitted peer RLC entities
     * starting at sduId 1 are not dropped or corrupted. When preserveTxQueue is true (UE UL
     * RLC), queued MO SDUs are preserved, partially segmented head offsets are rewound to 0,
     * and queued SDU IDs are renumbered cleanly from 1.
     *
     * @param preserveTxQueue True to keep queued TX SDUs and rewind partial segmentation.
     */
    void ResetForRrcRelease(bool preserveTxQueue);

    /**
     * @brief Drain queued TX SDUs in FIFO order for bearer migration on RRC re-admission.
     *
     * Returns copies of the complete original SDU packets (rewinding any partial segmentation
     * offset to byte 0) and empties this entity's TX queue so a newly established bearer can
     * enqueue them with fresh SDU IDs starting at 1.
     *
     * @return Vector of complete queued SDU packets in FIFO order.
     */
    std::vector<Ptr<Packet>> DrainQueuedTxSdus();

    uint64_t GetTxSduCount() const;
    uint64_t GetRxSduCount() const;
    uint64_t GetDroppedTxSduCount() const;
    uint64_t GetDuplicateRxDropCount() const;

  private:
    bool IsDuplicateSdu(uint32_t sduId) const;
    void MarkSduDelivered(uint32_t sduId);

    struct PendingTxSdu
    {
        uint32_t sduId{0};
        Ptr<Packet> packet;
        uint16_t totalSize{0};
        uint16_t nextOffset{0};
    };

    struct ReassemblyBuffer
    {
        uint16_t totalSize{0};
        uint16_t receivedBytes{0};
        std::map<uint16_t, Ptr<Packet>> segments;
    };

    uint32_t m_maxQueueBytes{65536};           ///< Maximum RLC TX queue size in bytes
    uint32_t m_queuedBytes{0};                 ///< Current queued bytes
    uint32_t m_nextSduId{1};                   ///< Monotonic SDU ID
    std::deque<PendingTxSdu> m_txQueue;        ///< TX SDU queue
    std::map<uint32_t, ReassemblyBuffer> m_rxReassembly; ///< In-progress RX SDUs
    std::set<uint32_t> m_deliveredSduSet;      ///< Recently delivered SDU IDs for duplicate suppression
    std::deque<uint32_t> m_deliveredSduOrder;  ///< FIFO order for bounded duplicate cache
    RxSduCallback m_rxSduCb;                   ///< Upper-layer delivery callback

    uint64_t m_txSduCount{0};
    uint64_t m_rxSduCount{0};
    uint64_t m_droppedTxSduCount{0};
    uint64_t m_duplicateRxDropCount{0};
};

} // namespace ns3

#endif // EMTC_RLC_H
