/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_CONTROL_MESSAGES_H
#define EMTC_CONTROL_MESSAGES_H

#include "emtc-common.h"

#include "ns3/simple-ref-count.h"

#include <cstdint>
#include <vector>

namespace ns3
{

/**
 * @ingroup emtc
 * @brief Base class for eMTC physical/MAC/RRC control messages exchanged over the radio interface.
 */
class EmtcControlMessage : public SimpleRefCount<EmtcControlMessage>
{
  public:
    /**
     * @brief Enumeration of eMTC control message types.
     */
    enum class MessageType : uint8_t
    {
        SIB1_BR = 0,          ///< SIB1-BR cell & CE RACH configuration
        SIB31_NTN = 1,        ///< Rel-17 SIB31 NTN ephemeris, Common TA, K_offset, K_mac, T317
        MPDCCH_DL_DCI = 2,    ///< DCI Format 6-1A / 6-1B (DL assignment)
        MPDCCH_UL_DCI = 3,    ///< DCI Format 6-0A / 6-0B (UL grant)
        RACH_PREAMBLE = 4,    ///< Msg1 PRACH preamble with CE level
        RACH_RAR = 5,         ///< Msg2 Random Access Response
        RRC_CONN_REQUEST = 6, ///< Msg3 RRCConnectionRequest
        RRC_CONN_SETUP = 7,   ///< Msg4 RRCConnectionSetup + Contention Resolution
        HARQ_FEEDBACK = 8,    ///< PUCCH HARQ ACK/NACK
        BSR = 9,              ///< Buffer Status Report
        CQI_REPORT = 10,      ///< DL CQI / RSRP / SINR measurement report
        TA_COMMAND = 11,      ///< Timing Advance MAC CE (with K_mac activation in NTN)
        PAGING = 12           ///< Paging message (for IDLE / eDRX PTW wake-up)
    };

    EmtcControlMessage() = default;
    virtual ~EmtcControlMessage() = default;

    /**
     * @brief Get the message type.
     * @return MessageType enum value.
     */
    MessageType GetMessageType() const
    {
        return m_messageType;
    }

  protected:
    /**
     * @brief Set the message type in subclass constructors.
     * @param type MessageType enum value.
     */
    void SetMessageType(MessageType type)
    {
        m_messageType = type;
    }

  private:
    MessageType m_messageType{MessageType::SIB1_BR}; ///< Type discriminator
};

/**
 * @ingroup emtc
 * @brief SIB1-BR broadcast message carrying cell bandwidth, narrowbands, and RACH CE configs.
 */
class EmtcSib1BrMessage : public EmtcControlMessage
{
  public:
    EmtcSib1BrMessage();

    uint16_t cellId{0};                              ///< Serving cell ID
    uint16_t systemPrbs{25};                         ///< Carrier bandwidth in PRBs
    double carrierFreqHz{1.8e9};                     ///< DL carrier frequency (Hz)
    double enbTxPowerDbm{43.0};                      ///< eNB reference TX power (dBm)
    std::vector<EmtcRachCeLevelConfig> rachCeLevels; ///< RACH CE0..CE3 configuration
};

/**
 * @ingroup emtc
 * @brief Rel-17 SIB31 NTN broadcast message carrying ephemeris, Common TA, K_offset, K_mac, T317.
 */
class EmtcSib31NtnMessage : public EmtcControlMessage
{
  public:
    EmtcSib31NtnMessage();

    uint16_t cellId{0};         ///< Serving cell ID
    EmtcNtnSib31Config ntnInfo; ///< SIB31 NTN parameters
};

/**
 * @ingroup emtc
 * @brief MPDCCH DCI message (Format 6-1A/6-1B for DL, Format 6-0A/6-0B for UL).
 */
class EmtcMpdcchDciMessage : public EmtcControlMessage
{
  public:
    /**
     * @brief Constructor.
     * @param dir Downlink or Uplink grant direction.
     */
    explicit EmtcMpdcchDciMessage(EmtcDirection dir);

    EmtcSchedulingGrant grant; ///< Full cross-subframe scheduling grant
};

/**
 * @ingroup emtc
 * @brief Msg1 PRACH preamble control message.
 */
class EmtcRachPreambleMessage : public EmtcControlMessage
{
  public:
    EmtcRachPreambleMessage();

    uint64_t imsi{0};                                  ///< UE IMSI
    uint8_t preambleId{0};                             ///< Selected preamble ID (0..63)
    EmtcCeLevel ceLevel{EmtcCeLevel::CE_LEVEL_0};      ///< Selected CE level
    EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1}; ///< UE category
    EmtcDuplexMode duplexMode{EmtcDuplexMode::HD_FDD}; ///< UE duplex mode
    uint64_t startAbsSf{0};                            ///< Preamble start subframe
    uint16_t repetitions{1};                           ///< Preamble repetitions
};

/**
 * @ingroup emtc
 * @brief Msg2 Random Access Response (RAR) message.
 */
class EmtcRachRarMessage : public EmtcControlMessage
{
  public:
    EmtcRachRarMessage();

    uint8_t preambleId{0};                        ///< Acknowledged preamble ID
    uint64_t targetImsi{0};                       ///< Target IMSI for tracing
    uint16_t tempCRnti{0};                        ///< Assigned Temporary C-RNTI
    EmtcCeLevel ceLevel{EmtcCeLevel::CE_LEVEL_0}; ///< CE level
    double timingAdvanceUs{0.0};                  ///< Timing advance command (us)
    EmtcSchedulingGrant msg3Grant;                ///< UL grant for Msg3
};

/**
 * @ingroup emtc
 * @brief Msg3 RRCConnectionRequest message.
 */
class EmtcRrcConnRequestMessage : public EmtcControlMessage
{
  public:
    EmtcRrcConnRequestMessage();

    uint64_t imsi{0};                                  ///< UE IMSI (contention resolution ID)
    uint16_t tempCRnti{0};                             ///< Temporary C-RNTI from RAR
    EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1}; ///< UE category
    EmtcDuplexMode duplexMode{EmtcDuplexMode::HD_FDD}; ///< UE duplex mode
    EmtcCeLevel ceLevel{EmtcCeLevel::CE_LEVEL_0};      ///< UE CE level
    double measuredRsrpDbm{-100.0};                    ///< Measured DL RSRP (dBm)
    double measuredSinrDb{10.0};                       ///< Measured DL SINR (dB)
};

/**
 * @ingroup emtc
 * @brief Msg4 RRCConnectionSetup and Contention Resolution message.
 */
class EmtcRrcConnSetupMessage : public EmtcControlMessage
{
  public:
    EmtcRrcConnSetupMessage();

    uint64_t imsi{0};                        ///< Contention resolution UE identity
    uint16_t rnti{0};                        ///< Confirmed C-RNTI
    EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A}; ///< Assigned CE mode
    uint8_t numHarqProcesses{8};             ///< Configured HARQ process count (up to 10)
    bool harqFeedbackEnabled{true};          ///< HARQ feedback enabled/disabled
    uint16_t kUeOffsetMs{0};                 ///< UE-specific K_UE,offset subtraction (ms)
};

/**
 * @ingroup emtc
 * @brief PUCCH HARQ ACK/NACK feedback message.
 */
class EmtcHarqFeedbackMessage : public EmtcControlMessage
{
  public:
    EmtcHarqFeedbackMessage();

    uint16_t rnti{0};           ///< UE C-RNTI
    uint8_t harqProcessId{0};   ///< HARQ process ID (0..9)
    bool ack{true};             ///< True = ACK, false = NACK
    double measuredSinrDb{0.0}; ///< Combined SINR observed for TB (dB)
};

/**
 * @ingroup emtc
 * @brief Buffer Status Report (BSR) control message.
 */
class EmtcBsrMessage : public EmtcControlMessage
{
  public:
    EmtcBsrMessage();

    uint16_t rnti{0};       ///< UE C-RNTI
    uint32_t bufferBytes{0}; ///< Queued UL bytes at UE RLC
};

/**
 * @ingroup emtc
 * @brief Downlink channel quality / RSRP report message.
 */
class EmtcCqiReportMessage : public EmtcControlMessage
{
  public:
    EmtcCqiReportMessage();

    uint16_t rnti{0};              ///< UE C-RNTI
    double rsrpDbm{-100.0};        ///< Measured DL RSRP (dBm)
    double sinrDb{10.0};           ///< Measured per-subframe DL SINR (dB)
    uint8_t recommendedMcs{0};     ///< Recommended MCS
    uint16_t recommendedReps{1};   ///< Recommended repetitions
};

/**
 * @ingroup emtc
 * @brief Timing Advance Command MAC CE (supports Rel-17 K_mac activation offset).
 */
class EmtcTaCommandMessage : public EmtcControlMessage
{
  public:
    EmtcTaCommandMessage();

    uint16_t rnti{0};             ///< Target UE C-RNTI
    double taAdjustmentUs{0.0};   ///< Closed-loop TA adjustment (us)
    uint64_t activationAbsSf{0};  ///< Subframe when TA command takes effect (includes K_mac)
};

/**
 * @ingroup emtc
 * @brief Paging message transmitted during IDLE/eDRX Paging Time Window.
 */
class EmtcPagingMessage : public EmtcControlMessage
{
  public:
    EmtcPagingMessage();

    uint64_t imsi{0}; ///< Paged UE IMSI
    uint16_t rnti{0}; ///< Last known RNTI (if any)
};

} // namespace ns3

#endif // EMTC_CONTROL_MESSAGES_H
