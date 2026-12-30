/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "emtc-rlc.h"

#include "ns3/log.h"
#include "ns3/uinteger.h"

#include <algorithm>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("EmtcRlc");

NS_OBJECT_ENSURE_REGISTERED(EmtcRlcHeader);
NS_OBJECT_ENSURE_REGISTERED(EmtcRlc);

TypeId
EmtcRlcHeader::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcRlcHeader")
                            .SetParent<Header>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcRlcHeader>();
    return tid;
}

TypeId
EmtcRlcHeader::GetInstanceTypeId() const
{
    return GetTypeId();
}

void
EmtcRlcHeader::Print(std::ostream& os) const
{
    os << "sduId=" << sduId << " offset=" << segOffset << " total=" << totalSduSize
       << " len=" << payloadSize;
}

uint32_t
EmtcRlcHeader::GetSerializedSize() const
{
    return 10; // 4 + 2 + 2 + 2 bytes
}

void
EmtcRlcHeader::Serialize(Buffer::Iterator start) const
{
    start.WriteHtonU32(sduId);
    start.WriteHtonU16(segOffset);
    start.WriteHtonU16(totalSduSize);
    start.WriteHtonU16(payloadSize);
}

uint32_t
EmtcRlcHeader::Deserialize(Buffer::Iterator start)
{
    sduId = start.ReadNtohU32();
    segOffset = start.ReadNtohU16();
    totalSduSize = start.ReadNtohU16();
    payloadSize = start.ReadNtohU16();
    return GetSerializedSize();
}

TypeId
EmtcRlc::GetTypeId()
{
    static TypeId tid = TypeId("ns3::EmtcRlc")
                            .SetParent<Object>()
                            .SetGroupName("Emtc")
                            .AddConstructor<EmtcRlc>()
                            .AddAttribute("MaxQueueBytes",
                                          "Maximum RLC transmit buffer capacity in bytes",
                                          UintegerValue(65536),
                                          MakeUintegerAccessor(&EmtcRlc::m_maxQueueBytes),
                                          MakeUintegerChecker<uint32_t>(256));
    return tid;
}

EmtcRlc::EmtcRlc()
{
    NS_LOG_FUNCTION(this);
}

EmtcRlc::~EmtcRlc()
{
    NS_LOG_FUNCTION(this);
}

void
EmtcRlc::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_txQueue.clear();
    m_rxReassembly.clear();
    m_deliveredSduSet.clear();
    m_deliveredSduOrder.clear();
    m_rxSduCb.Nullify();
    Object::DoDispose();
}

bool
EmtcRlc::EnqueueSdu(Ptr<Packet> sdu)
{
    if (!sdu || sdu->GetSize() == 0)
    {
        return false;
    }

    uint32_t sz = sdu->GetSize();
    if (m_queuedBytes + sz > m_maxQueueBytes)
    {
        ++m_droppedTxSduCount;
        return false;
    }

    PendingTxSdu entry;
    entry.sduId = m_nextSduId++;
    entry.packet = sdu->Copy();
    entry.totalSize = static_cast<uint16_t>(sz);
    entry.nextOffset = 0;

    m_txQueue.push_back(std::move(entry));
    m_queuedBytes += sz;
    ++m_txSduCount;
    return true;
}

uint32_t
EmtcRlc::GetBufferBytes() const
{
    if (m_txQueue.empty())
    {
        return 0;
    }
    // Include framing header overhead estimate so scheduler allocates enough TB capacity.
    return m_queuedBytes + static_cast<uint32_t>(m_txQueue.size() * 10);
}

Ptr<PacketBurst>
EmtcRlc::BuildTransportBlock(uint16_t tbsBytes)
{
    constexpr uint16_t kHdrBytes = 10;
    if (m_txQueue.empty() || tbsBytes <= kHdrBytes)
    {
        return nullptr;
    }

    Ptr<PacketBurst> burst = CreateObject<PacketBurst>();
    uint16_t remaining = tbsBytes;

    while (!m_txQueue.empty() && remaining > kHdrBytes)
    {
        auto& front = m_txQueue.front();
        uint16_t sduRemaining = static_cast<uint16_t>(front.totalSize - front.nextOffset);
        uint16_t chunkLen = std::min<uint16_t>(sduRemaining, static_cast<uint16_t>(remaining - kHdrBytes));

        Ptr<Packet> seg = front.packet->CreateFragment(front.nextOffset, chunkLen);
        EmtcRlcHeader hdr;
        hdr.sduId = front.sduId;
        hdr.segOffset = front.nextOffset;
        hdr.totalSduSize = front.totalSize;
        hdr.payloadSize = chunkLen;
        seg->AddHeader(hdr);

        burst->AddPacket(seg);

        front.nextOffset = static_cast<uint16_t>(front.nextOffset + chunkLen);
        m_queuedBytes = (m_queuedBytes >= chunkLen) ? (m_queuedBytes - chunkLen) : 0;
        remaining = static_cast<uint16_t>(remaining - (chunkLen + kHdrBytes));

        if (front.nextOffset >= front.totalSize)
        {
            m_txQueue.pop_front();
        }
    }

    return (burst->GetNPackets() > 0) ? burst : nullptr;
}

void
EmtcRlc::ReceiveTransportBlock(Ptr<PacketBurst> burst)
{
    if (!burst)
    {
        return;
    }

    for (auto it = burst->Begin(); it != burst->End(); ++it)
    {
        Ptr<Packet> pdu = (*it)->Copy();
        if (pdu->GetSize() < 10)
        {
            continue;
        }
        EmtcRlcHeader hdr;
        pdu->RemoveHeader(hdr);

        if (hdr.payloadSize == 0 || hdr.totalSduSize == 0)
        {
            continue;
        }

        // Duplicate suppression for HARQ retransmissions following lost ACK feedback.
        if (IsDuplicateSdu(hdr.sduId))
        {
            ++m_duplicateRxDropCount;
            continue;
        }

        // Fast path: unsegmented complete SDU.
        if (hdr.segOffset == 0 && hdr.payloadSize == hdr.totalSduSize)
        {
            MarkSduDelivered(hdr.sduId);
            ++m_rxSduCount;
            if (!m_rxSduCb.IsNull())
            {
                m_rxSduCb(pdu);
            }
            continue;
        }

        // Multi-segment reassembly.
        auto& buf = m_rxReassembly[hdr.sduId];
        buf.totalSize = hdr.totalSduSize;
        if (buf.segments.find(hdr.segOffset) == buf.segments.end())
        {
            buf.segments.emplace(hdr.segOffset, pdu);
            buf.receivedBytes = static_cast<uint16_t>(buf.receivedBytes + hdr.payloadSize);
        }

        if (buf.receivedBytes >= buf.totalSize)
        {
            // Verify contiguous coverage from 0..totalSize and stitch segments in order.
            Ptr<Packet> reassembled = Create<Packet>();
            uint16_t expectedOffset = 0;
            bool contiguous = true;
            for (const auto& segKv : buf.segments)
            {
                if (segKv.first != expectedOffset)
                {
                    contiguous = false;
                    break;
                }
                reassembled->AddAtEnd(segKv.second->Copy());
                expectedOffset = static_cast<uint16_t>(expectedOffset + segKv.second->GetSize());
            }

            if (contiguous && expectedOffset == buf.totalSize)
            {
                m_rxReassembly.erase(hdr.sduId);
                MarkSduDelivered(hdr.sduId);
                ++m_rxSduCount;
                if (!m_rxSduCb.IsNull())
                {
                    m_rxSduCb(reassembled);
                }
            }
        }

        // Keep reassembly map bounded in case of unrecovered lost segments (e.g., HARQ disabled).
        if (m_rxReassembly.size() > 64)
        {
            m_rxReassembly.erase(m_rxReassembly.begin());
        }
    }
}

void
EmtcRlc::SetRxSduCallback(RxSduCallback cb)
{
    m_rxSduCb = cb;
}

void
EmtcRlc::ResetForRrcRelease(bool preserveTxQueue)
{
    NS_LOG_FUNCTION(this << preserveTxQueue);
    m_rxReassembly.clear();
    m_deliveredSduSet.clear();
    m_deliveredSduOrder.clear();

    if (!preserveTxQueue)
    {
        m_txQueue.clear();
        m_queuedBytes = 0;
        m_nextSduId = 1;
        return;
    }

    m_queuedBytes = 0;
    uint32_t nextId = 1;
    for (auto& entry : m_txQueue)
    {
        entry.sduId = nextId++;
        entry.nextOffset = 0;
        m_queuedBytes += entry.totalSize;
    }
    m_nextSduId = nextId;
}

std::vector<Ptr<Packet>>
EmtcRlc::DrainQueuedTxSdus()
{
    NS_LOG_FUNCTION(this);
    std::vector<Ptr<Packet>> sdus;
    sdus.reserve(m_txQueue.size());
    for (const auto& entry : m_txQueue)
    {
        if (entry.packet && entry.packet->GetSize() > 0)
        {
            sdus.push_back(entry.packet->Copy());
        }
    }
    m_txQueue.clear();
    m_queuedBytes = 0;
    return sdus;
}

uint64_t
EmtcRlc::GetTxSduCount() const
{
    return m_txSduCount;
}

uint64_t
EmtcRlc::GetRxSduCount() const
{
    return m_rxSduCount;
}

uint64_t
EmtcRlc::GetDroppedTxSduCount() const
{
    return m_droppedTxSduCount;
}

uint64_t
EmtcRlc::GetDuplicateRxDropCount() const
{
    return m_duplicateRxDropCount;
}

bool
EmtcRlc::IsDuplicateSdu(uint32_t sduId) const
{
    return m_deliveredSduSet.find(sduId) != m_deliveredSduSet.end();
}

void
EmtcRlc::MarkSduDelivered(uint32_t sduId)
{
    if (m_deliveredSduSet.insert(sduId).second)
    {
        m_deliveredSduOrder.push_back(sduId);
        constexpr std::size_t kMaxDeliveredCache = 512;
        if (m_deliveredSduOrder.size() > kMaxDeliveredCache)
        {
            m_deliveredSduSet.erase(m_deliveredSduOrder.front());
            m_deliveredSduOrder.pop_front();
        }
    }
}

} // namespace ns3
