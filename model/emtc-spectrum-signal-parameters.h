/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef EMTC_SPECTRUM_SIGNAL_PARAMETERS_H
#define EMTC_SPECTRUM_SIGNAL_PARAMETERS_H

#include "emtc-common.h"

#include "ns3/packet-burst.h"
#include "ns3/spectrum-signal-parameters.h"

#include <cstdint>
#include <list>
#include <vector>

namespace ns3
{

class EmtcControlMessage;

/**
 * @ingroup emtc
 * @brief Physical channel type carried by an eMTC SpectrumSignalParameters frame.
 */
enum class EmtcSignalType : uint8_t
{
    DL_BROADCAST = 0, ///< MIB / SIB1-BR / SIB31(NTN) broadcast
    DL_MPDCCH = 1,    ///< Downlink MPDCCH control transmission (single repetition subframe)
    DL_PDSCH = 2,     ///< Downlink PDSCH data transmission (single repetition subframe)
    UL_PRACH = 3,     ///< Uplink PRACH preamble (single repetition subframe)
    UL_PUSCH = 4,     ///< Uplink PUSCH data transmission (single repetition subframe)
    UL_PUCCH = 5,     ///< Uplink PUCCH HARQ-ACK/SR/CQI (single repetition subframe)
    DL_CONTROL = 6    ///< Standalone non-HARQ DL control (TA Command, Paging)
};

/**
 * @ingroup emtc
 * @brief Spectrum signal parameters for eMTC physical transmissions over SpectrumChannel.
 */
struct EmtcSpectrumSignalParameters : public SpectrumSignalParameters
{
    EmtcSpectrumSignalParameters();
    ~EmtcSpectrumSignalParameters() override;

    /**
     * @brief Copy constructor.
     * @param p Source parameters.
     */
    EmtcSpectrumSignalParameters(const EmtcSpectrumSignalParameters& p);

    Ptr<SpectrumSignalParameters> Copy() const override;

    EmtcSignalType signalType{EmtcSignalType::DL_PDSCH}; ///< Physical channel type
    uint16_t cellId{0};                                  ///< Serving cell ID
    uint16_t rnti{0};                                    ///< Target/source UE RNTI (0 for broadcast)
    uint64_t imsi{0};                                    ///< Optional UE IMSI (for PRACH tracing)
    uint8_t narrowbandIndex{0};                          ///< Active narrowband index in this subframe
    std::vector<uint16_t> activePrbs;                    ///< PRBs occupied in this subframe
    uint8_t harqProcessId{0};                            ///< HARQ process ID (0..31)
    bool ndi{true};                                      ///< New Data Indicator for HARQ combining
    uint8_t mcs{0};                                      ///< MCS index
    uint16_t tbsBytes{0};                                ///< Transport block size in bytes
    uint16_t repetitionIndex{0};                         ///< 0-based index of this repetition (0..R-1)
    uint16_t totalRepetitions{1};                        ///< Total repetition count R
    bool isHopSubframe{false};                           ///< True if UE retuned narrowband on this subframe
    bool isRar{false};                                   ///< True if DL signal carries non-HARQ Msg2 RAR (RA-RNTI)
    EmtcCeMode ceMode{EmtcCeMode::CE_MODE_A};            ///< CE mode
    EmtcUeCategory ueCategory{EmtcUeCategory::CAT_M1};   ///< UE category
    uint64_t logicalSubframe{0};                         ///< Scheduled eNB-reference subframe index
    double appliedPrecompFreqHz{0.0};                    ///< UE Doppler pre-compensation applied (Hz)
    double residualFreqOffsetHz{0.0};                    ///< Residual frequency offset (Hz)
    double residualTimingOffsetUs{0.0};                  ///< Residual timing offset (us)
    double extraPathlossDb{0.0};                         ///< Optional additional feeder/implementation loss (dB)
    Ptr<PacketBurst> packetBurst;                        ///< Data payload burst (carried on PDSCH/PUSCH)
    std::list<Ptr<EmtcControlMessage>> ctrlMsgList;      ///< Control messages carried by this signal
};

} // namespace ns3

#endif // EMTC_SPECTRUM_SIGNAL_PARAMETERS_H
